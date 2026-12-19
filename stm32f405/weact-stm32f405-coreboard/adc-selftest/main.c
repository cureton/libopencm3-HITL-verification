/*
 * ADC self-test for the libopencm3 STM32F4 ADC support on the STM32F405.
 *
 * Part 1 needs no wiring:
 *  - ADC clock, PCLK2 / 4, 6 and 8 (adc_set_clk_prescale()), from the rate
 *    of continuous conversions timed with the cycle counter.
 *  - The internal channels against the factory calibration: VDDA from
 *    VREFINT, temperature (TS_CAL1/TS_CAL2, channel 16 on the F405), and
 *    VBAT / 2 (channel 18; the F40x divides by 2, the F42x/F446 by 4).
 *    VBAT is on the board's 3.3 V.
 *  - 12/10/8/6-bit resolution, left alignment, a 3-channel scan sequence,
 *    injected conversions with offsets (signed results), the analog
 *    watchdog, and regular conversions triggered by TIM3 TRGO at 1 kHz.
 *
 * Part 2 uses whichever of the SPI self-test wires are present: PB13, PC2
 * and PB15 as GPIO outputs drive channels 5 (PA5), 6 (PA6) and 7 (PA7),
 * read at both levels.
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * run parts pass and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NCONV	64	/* conversions timed per clock case */

/* Factory calibration (DS8626). */
#define VREFINT_CAL	MMIO16(0x1FFF7A2AU)
#define TS_CAL1		MMIO16(0x1FFF7A2CU)	/* 30 degC, 3.3 V */
#define TS_CAL2		MMIO16(0x1FFF7A2EU)	/* 110 degC, 3.3 V */
#define CHANNEL_TEMP	16			/* F40x: its own channel */

static const struct clk_case {
	uint32_t presc;
	uint32_t div;
} clk_cases[] = {
	{ ADC_CCR_ADCPRE_BY4, 4 },
	{ ADC_CCR_ADCPRE_BY6, 6 },
	{ ADC_CCR_ADCPRE_BY8, 8 },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

/* Checks, one bit each in results.ok. */
enum {
	OK_VDDA, OK_TEMP, OK_VBAT, OK_RES, OK_ALIGN, OK_SEQ, OK_INJ, OK_AWD,
	OK_TRIG, NOK
};

struct results {
	uint32_t adc_hz[NCLK];		/* measured */
	uint32_t clk_ok;
	uint32_t vref_raw, vrefint_cal, ts_cal1, ts_cal2;
	uint32_t vdda_mv;
	int32_t temp_c10;		/* 0.1 degC */
	uint32_t vbat_mv;
	uint32_t res_raw[4];		/* VREFINT at 12, 10, 8, 6 bits */
	uint32_t left_raw;		/* VREFINT, 12-bit left aligned */
	uint32_t seq[3];		/* VREF, TEMP, VREF */
	int32_t inj[2];			/* VREF - 0, VREF - (VREF + 100) */
	uint32_t awd[2];		/* AWD flag: VREF outside, inside */
	uint32_t trig_count;		/* TIM3 1 kHz over 50 ms */
	uint32_t ok;			/* bit per check */
	uint32_t wired;			/* bit per wire: PB13-PA5, PC2-PA6, PB15-PA7 */
	uint32_t wired_raw[6];		/* ch5 L/H, ch6 L/H, ch7 L/H */
	uint32_t wired_ok;		/* bit per wire */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void delay_us(uint32_t us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < us * (rcc_ahb_frequency / 1000000U)) {
		continue;
	}
}

static bool within(uint32_t got, uint32_t want, uint32_t tol)
{
	return got + tol >= want && got <= want + tol;
}

static void adc_bringup(uint32_t presc)
{
	rcc_periph_reset_pulse(RST_ADC);
	adc_set_clk_prescale(presc);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_480CYC);
	adc_power_on(ADC1);
	delay_us(10);	/* tSTAB */
}

static bool wait_eoc(void)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!adc_eoc(ADC1)) {
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			return false;
		}
	}
	return true;
}

static uint32_t convert(uint8_t channel)
{
	uint8_t ch[1] = { channel };

	adc_set_regular_sequence(ADC1, 1, ch);
	adc_start_conversion_regular(ADC1);
	return wait_eoc() ? adc_read_regular(ADC1) : 0xFFFFFFFFU;
}

/* Conversions per second in continuous mode, as ADC clocks: 480 + 12 each. */
static uint32_t measure_adc_clock(void)
{
	uint8_t ch[1] = { ADC_CHANNEL_VREF };

	adc_set_regular_sequence(ADC1, 1, ch);
	adc_set_continuous_conversion_mode(ADC1);
	adc_start_conversion_regular(ADC1);
	(void)wait_eoc();
	(void)adc_read_regular(ADC1);

	const uint32_t start = dwt_read_cycle_counter();

	for (unsigned i = 0; i < NCONV; i++) {
		if (!wait_eoc()) {
			return 0;
		}
		(void)adc_read_regular(ADC1);
	}
	const uint32_t cycles = cycles_since(start);

	adc_set_single_conversion_mode(ADC1);
	return (uint32_t)((uint64_t)NCONV * (480U + 12U) * rcc_ahb_frequency / cycles);
}

static void test_clocks(void)
{
	for (unsigned i = 0; i < NCLK; i++) {
		adc_bringup(clk_cases[i].presc);
		results.adc_hz[i] = measure_adc_clock();
		const uint32_t want = rcc_apb2_frequency / clk_cases[i].div;

		if (within(results.adc_hz[i], want, want / 100)) {
			results.clk_ok |= 1U << i;
		}
	}
}

static void test_internal(void)
{
	adc_bringup(ADC_CCR_ADCPRE_BY4);
	adc_enable_temperature_sensor();
	delay_us(20);	/* tSTART of the sensor and VREFINT */

	/* VDDA = 3.3 V * VREFINT_CAL / VREFINT. */
	results.vrefint_cal = VREFINT_CAL;
	results.ts_cal1 = TS_CAL1;
	results.ts_cal2 = TS_CAL2;
	results.vref_raw = convert(ADC_CHANNEL_VREF);
	results.vdda_mv = 3300U * results.vrefint_cal / results.vref_raw;
	if (within(results.vdda_mv, 3300, 150)) {
		results.ok |= 1U << OK_VDDA;
	}

	/* Temperature, scaled to the 3.3 V of the calibration. */
	const int32_t ts = (int32_t)(convert(CHANNEL_TEMP) * results.vdda_mv / 3300U);

	results.temp_c10 = 300 + (ts - (int32_t)TS_CAL1) * 800 /
			   ((int32_t)TS_CAL2 - (int32_t)TS_CAL1);
	if (results.temp_c10 > 50 && results.temp_c10 < 600) {
		results.ok |= 1U << OK_TEMP;
	}

	/* VBAT / 2 on channel 18 while VBATE is set (F40x). */
	adc_enable_vbat_sensor();
	delay_us(20);
	results.vbat_mv = convert(ADC_CHANNEL_VBAT) * 2U * results.vdda_mv / 4095U;
	adc_disable_vbat_sensor();
	delay_us(20);
	if (results.vbat_mv > 2500 && results.vbat_mv < 3400) {
		results.ok |= 1U << OK_VBAT;
	}

	/* Resolution: VREFINT at 12, 10, 8 and 6 bits. */
	static const uint32_t res[4] = {
		ADC_CR1_RES_12BIT, ADC_CR1_RES_10BIT, ADC_CR1_RES_8BIT, ADC_CR1_RES_6BIT
	};
	bool ok = true;

	for (unsigned i = 0; i < 4; i++) {
		adc_set_resolution(ADC1, res[i]);
		results.res_raw[i] = convert(ADC_CHANNEL_VREF);
		const uint32_t want = results.vref_raw >> (2 * i);

		ok = ok && within(results.res_raw[i], want, 2 + (want >> 6));
	}
	adc_set_resolution(ADC1, ADC_CR1_RES_12BIT);
	if (ok) {
		results.ok |= 1U << OK_RES;
	}

	/* Left alignment: 12 bits in DR[15:4]. */
	adc_set_left_aligned(ADC1);
	results.left_raw = convert(ADC_CHANNEL_VREF);
	adc_set_right_aligned(ADC1);
	if (!(results.left_raw & 0xF) && within(results.left_raw >> 4, results.vref_raw, 8)) {
		results.ok |= 1U << OK_ALIGN;
	}

	/* Scan: VREF, TEMP, VREF, one EOC per conversion. */
	uint8_t seq[3] = { ADC_CHANNEL_VREF, CHANNEL_TEMP, ADC_CHANNEL_VREF };

	adc_enable_scan_mode(ADC1);
	adc_eoc_after_each(ADC1);
	adc_set_regular_sequence(ADC1, 3, seq);
	adc_start_conversion_regular(ADC1);
	ok = true;
	for (unsigned i = 0; i < 3; i++) {
		ok = ok && wait_eoc();
		results.seq[i] = adc_read_regular(ADC1);
	}
	adc_disable_scan_mode(ADC1);
	if (ok && within(results.seq[0], results.vref_raw, 8) &&
	    within(results.seq[2], results.vref_raw, 8) &&
	    !within(results.seq[1], results.vref_raw, 100)) {
		results.ok |= 1U << OK_SEQ;
	}

	/* Injected: VREF twice, the second with an offset of VREF + 100. */
	uint8_t inj[2] = { ADC_CHANNEL_VREF, ADC_CHANNEL_VREF };

	adc_enable_scan_mode(ADC1);
	adc_set_injected_sequence(ADC1, 2, inj);
	adc_set_injected_offset(ADC1, 1, 0);
	adc_set_injected_offset(ADC1, 2, results.vref_raw + 100);
	adc_start_conversion_injected(ADC1);
	const uint32_t start = dwt_read_cycle_counter();

	while (!adc_eoc_injected(ADC1) && cycles_since(start) < rcc_ahb_frequency / 100) {
		continue;
	}
	results.inj[0] = adc_read_injected(ADC1, 1);
	results.inj[1] = adc_read_injected(ADC1, 2);
	adc_disable_scan_mode(ADC1);
	if (within((uint32_t)results.inj[0], results.vref_raw, 8) &&
	    results.inj[1] > -110 && results.inj[1] < -90) {
		results.ok |= 1U << OK_INJ;
	}

	/* Analog watchdog on VREFINT: a window that excludes it, then one that holds it. */
	adc_enable_analog_watchdog_on_selected_channel(ADC1, ADC_CHANNEL_VREF);
	adc_enable_analog_watchdog_regular(ADC1);
	for (unsigned i = 0; i < 2; i++) {
		adc_set_watchdog_low_threshold(ADC1, i ? results.vref_raw - 50 : 0);
		adc_set_watchdog_high_threshold(ADC1, i ? results.vref_raw + 50 :
							  results.vref_raw - 50);
		adc_clear_flag(ADC1, ADC_SR_AWD);
		(void)convert(ADC_CHANNEL_VREF);
		results.awd[i] = adc_awd(ADC1);
	}
	adc_disable_analog_watchdog_regular(ADC1);
	if (results.awd[0] && !results.awd[1]) {
		results.ok |= 1U << OK_AWD;
	}
}

/* Regular conversions triggered by TIM3 TRGO (update) at 1 kHz for 50 ms. */
static void test_trigger(void)
{
	uint8_t ch[1] = { ADC_CHANNEL_VREF };

	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_15CYC);
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_TIM3_TRGO,
					    ADC_CR2_EXTEN_RISING_EDGE);

	rcc_periph_clock_enable(RCC_TIM3);
	rcc_periph_reset_pulse(RST_TIM3);
	timer_set_prescaler(TIM3, rcc_get_timer_clk_freq(TIM3) / 1000000 - 1);
	timer_set_period(TIM3, 999);
	timer_set_master_mode(TIM3, TIM_CR2_MMS_UPDATE);
	timer_generate_event(TIM3, TIM_EGR_UG);
	(void)adc_read_regular(ADC1);
	timer_enable_counter(TIM3);

	uint32_t n = 0;
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < rcc_ahb_frequency / 20) {
		if (adc_eoc(ADC1)) {
			(void)adc_read_regular(ADC1);
			n++;
		}
	}
	timer_disable_counter(TIM3);
	adc_disable_external_trigger_regular(ADC1);
	/*
	 * A conversion TIM3 started just before may still finish and set EOC:
	 * let it, and read it away, or the next convert() returns it at once.
	 */
	delay_us(10);
	(void)adc_read_regular(ADC1);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_480CYC);
	results.trig_count = n;
	if (n >= 49 && n <= 51) {
		results.ok |= 1U << OK_TRIG;
	}
}

/* Drive one pin and check another follows, both levels. */
static bool linked(uint32_t oport, uint16_t opin, uint32_t iport, uint16_t ipin)
{
	bool ok = true;

	gpio_mode_setup(oport, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, opin);
	for (int level = 0; level < 2; level++) {
		gpio_mode_setup(iport, GPIO_MODE_INPUT,
				level ? GPIO_PUPD_PULLDOWN : GPIO_PUPD_PULLUP, ipin);
		if (level) {
			gpio_set(oport, opin);
		} else {
			gpio_clear(oport, opin);
		}
		delay_us(100);
		ok &= (gpio_get(iport, ipin) != 0) == (level != 0);
	}
	gpio_mode_setup(oport, GPIO_MODE_INPUT, GPIO_PUPD_NONE, opin);
	gpio_mode_setup(iport, GPIO_MODE_INPUT, GPIO_PUPD_NONE, ipin);
	return ok;
}

static const struct wire {
	uint32_t oport;
	uint16_t out;
	uint16_t in;		/* on GPIOA */
	uint8_t channel;
} wires[3] = {
	{ GPIOB, GPIO13, GPIO5, 5 },
	{ GPIOC, GPIO2, GPIO6, 6 },
	{ GPIOB, GPIO15, GPIO7, 7 },
};

static void test_wired(void)
{
	for (unsigned i = 0; i < 3; i++) {
		if (linked(wires[i].oport, wires[i].out, GPIOA, wires[i].in)) {
			results.wired |= 1U << i;
		}
	}
	for (unsigned i = 0; i < 3; i++) {
		if (!(results.wired & (1U << i))) {
			continue;
		}
		gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, wires[i].in);
		gpio_mode_setup(wires[i].oport, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, wires[i].out);
		gpio_clear(wires[i].oport, wires[i].out);
		delay_us(100);
		results.wired_raw[2 * i] = convert(wires[i].channel);
		gpio_set(wires[i].oport, wires[i].out);
		delay_us(100);
		results.wired_raw[2 * i + 1] = convert(wires[i].channel);
		gpio_mode_setup(wires[i].oport, GPIO_MODE_INPUT, GPIO_PUPD_NONE, wires[i].out);
		gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_NONE, wires[i].in);
		if (results.wired_raw[2 * i] < 40 && results.wired_raw[2 * i + 1] > 4055) {
			results.wired_ok |= 1U << i;
		}
	}
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_ADC1);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_clocks();
	test_internal();
	test_trigger();
	test_wired();

	results.pass = results.clk_ok == (1U << NCLK) - 1 &&
		       results.ok == (1U << NOK) - 1 &&
		       results.wired_ok == results.wired;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (cycles_since(start) < rcc_ahb_frequency / 20) {
				continue;
			}
			led_toggle();
		}
	}
}
