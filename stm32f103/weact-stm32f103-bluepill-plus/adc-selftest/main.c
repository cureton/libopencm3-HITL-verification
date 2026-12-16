/*
 * ADC self-test for the libopencm3 STM32F1 ADC support on the STM32F103.
 *
 * Part 1 needs no wiring:
 *  - ADC clock: PCLK2 / 6 and / 8 (rcc_set_adcpre()), and PCLK2 / 4 with
 *    APB2 at HCLK / 4, from the rate of continuous conversions timed with
 *    the cycle counter (239.5 + 12.5 ADC clocks each).
 *  - Calibration (adc_reset_calibration(), adc_calibrate()).
 *  - The internal channels (TSVREFE): VDDA from VREFINT (1.20 V typical;
 *    the F103 has no factory calibration), and the temperature sensor from
 *    its typical V25 and slope, with wide limits.
 *  - Left alignment, a 3-channel scan sequence (read by DMA: the F1 sets
 *    EOC only at the end of a scan), injected conversions with an offset
 *    (signed results), the analog watchdog, and regular conversions
 *    triggered by TIM3 TRGO at 1 kHz.
 *  - SWSTART: on the F1 a software start only converts with the external
 *    trigger enabled and set to SWSTART (EXTSEL = 7). `swstart` records
 *    whether a conversion completes (EOC within 1 ms) without that set-up
 *    (bit 0) and with it (bit 1); only bit 1 is expected.
 *
 * Part 2 uses whichever of the SPI self-test wires are present: PB13, PB14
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
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NCONV	64	/* conversions timed per clock case */

static const struct clk_case {
	uint8_t ppre2;
	uint8_t adcpre;
	uint32_t div;	/* HCLK / ADC clock */
} clk_cases[] = {
	{ RCC_CFGR_PPRE_NODIV, RCC_CFGR_ADCPRE_DIV6, 6 },
	{ RCC_CFGR_PPRE_NODIV, RCC_CFGR_ADCPRE_DIV8, 8 },
	{ RCC_CFGR_PPRE_DIV4, RCC_CFGR_ADCPRE_DIV2, 8 },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

/* Checks, one bit each in results.ok. */
enum {
	OK_SWSTART, OK_VDDA, OK_TEMP, OK_ALIGN, OK_SEQ, OK_INJ, OK_AWD, OK_TRIG,
	NOK
};

struct results {
	uint32_t adc_hz[NCLK];		/* measured */
	uint32_t clk_ok;
	uint32_t swstart;		/* converted: bit 0 plain, bit 1 with EXTSEL */
	uint32_t vref_raw;
	uint32_t vdda_mv;		/* 1200 mV * 4095 / vref_raw */
	uint32_t temp_raw;
	int32_t temp_c10;		/* 0.1 degC, from typical figures */
	uint32_t left_raw;		/* VREFINT, left aligned */
	uint32_t seq[3];		/* VREF, TEMP, VREF */
	int32_t inj[2];			/* VREF - 0, VREF - (VREF + 100) */
	uint32_t awd[2];		/* AWD flag: VREF outside, inside */
	uint32_t trig_count;		/* TIM3 1 kHz over 50 ms */
	uint32_t ok;			/* bit per check */
	uint32_t wired;			/* bit per wire: PB13-PA5, PB14-PA6, PB15-PA7 */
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

static uint32_t ppre_div(uint8_t ppre)
{
	return ppre < RCC_CFGR_PPRE_DIV2 ? 1 : 2U << (ppre - RCC_CFGR_PPRE_DIV2);
}

static void set_apb2(uint8_t ppre2)
{
	rcc_set_ppre2(ppre2);
	rcc_apb2_frequency = rcc_ahb_frequency / ppre_div(ppre2);
}

/* Reset, power on, calibrate; software start through EXTSEL = SWSTART. */
static void adc_bringup(uint8_t adcpre)
{
	rcc_periph_reset_pulse(RST_ADC1);
	rcc_set_adcpre(adcpre);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_239DOT5CYC);
	adc_power_on(ADC1);
	delay_us(10);	/* tSTAB, and > 2 ADC clocks before calibration */
	adc_reset_calibration(ADC1);
	adc_calibrate(ADC1);
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_SWSTART);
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

/* Conversions per second in continuous mode, as ADC clocks: 252 each. */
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
	return (uint32_t)((uint64_t)NCONV * 252U * rcc_ahb_frequency / cycles);
}

static void test_clocks(void)
{
	for (unsigned i = 0; i < NCLK; i++) {
		set_apb2(clk_cases[i].ppre2);
		adc_bringup(clk_cases[i].adcpre);
		adc_enable_temperature_sensor();
		results.adc_hz[i] = measure_adc_clock();
		const uint32_t want = rcc_ahb_frequency / clk_cases[i].div;

		if (within(results.adc_hz[i], want, want / 100)) {
			results.clk_ok |= 1U << i;
		}
	}
	set_apb2(RCC_CFGR_PPRE_NODIV);
}

/* Does setting SWSTART give a conversion (EOC) within 1 ms? */
static bool swstart_converts(void)
{
	(void)adc_read_regular(ADC1);
	ADC_CR2(ADC1) |= ADC_CR2_SWSTART;
	const uint32_t start = dwt_read_cycle_counter();

	while (!adc_eoc(ADC1)) {
		if (cycles_since(start) > rcc_ahb_frequency / 1000) {
			ADC_CR2(ADC1) &= ~ADC_CR2_SWSTART;
			return false;
		}
	}
	(void)adc_read_regular(ADC1);
	return true;
}

static void test_swstart(void)
{
	uint8_t ch[1] = { ADC_CHANNEL_VREF };

	adc_bringup(RCC_CFGR_ADCPRE_DIV6);
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_disable_external_trigger_regular(ADC1);
	results.swstart = swstart_converts();
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_SWSTART);
	results.swstart |= (uint32_t)swstart_converts() << 1;
	if (results.swstart == 2) {
		results.ok |= 1U << OK_SWSTART;
	}
}

static uint16_t scan_buf[3];

static void test_internal(void)
{
	adc_bringup(RCC_CFGR_ADCPRE_DIV6);
	adc_enable_temperature_sensor();
	delay_us(20);	/* tSTART of the sensor and VREFINT */

	results.vref_raw = convert(ADC_CHANNEL_VREF);
	results.vdda_mv = 1200U * 4095U / results.vref_raw;
	if (within(results.vdda_mv, 3300, 200)) {
		results.ok |= 1U << OK_VDDA;
	}

	/* T = (V25 - V) / Avg_Slope + 25, typical 1.43 V and 4.3 mV/degC. */
	results.temp_raw = convert(ADC_CHANNEL_TEMP);
	const int32_t mv = (int32_t)(results.temp_raw * results.vdda_mv / 4095U);

	results.temp_c10 = 250 + (1430 - mv) * 100 / 43;
	if (results.temp_c10 > -100 && results.temp_c10 < 700) {
		results.ok |= 1U << OK_TEMP;
	}

	/* Left alignment: 12 bits in DR[15:4]. */
	adc_set_left_aligned(ADC1);
	results.left_raw = convert(ADC_CHANNEL_VREF);
	adc_set_right_aligned(ADC1);
	if (!(results.left_raw & 0xF) && within(results.left_raw >> 4, results.vref_raw, 8)) {
		results.ok |= 1U << OK_ALIGN;
	}

	/* Scan: VREF, TEMP, VREF, into memory by DMA1 channel 1. */
	uint8_t seq[3] = { ADC_CHANNEL_VREF, ADC_CHANNEL_TEMP, ADC_CHANNEL_VREF };

	dma_channel_reset(DMA1, DMA_CHANNEL1);
	dma_set_peripheral_address(DMA1, DMA_CHANNEL1, (uint32_t)&ADC_DR(ADC1));
	dma_set_memory_address(DMA1, DMA_CHANNEL1, (uint32_t)scan_buf);
	dma_set_number_of_data(DMA1, DMA_CHANNEL1, 3);
	dma_set_read_from_peripheral(DMA1, DMA_CHANNEL1);
	dma_enable_memory_increment_mode(DMA1, DMA_CHANNEL1);
	dma_set_peripheral_size(DMA1, DMA_CHANNEL1, DMA_CCR_PSIZE_16BIT);
	dma_set_memory_size(DMA1, DMA_CHANNEL1, DMA_CCR_MSIZE_16BIT);
	dma_enable_channel(DMA1, DMA_CHANNEL1);
	adc_enable_dma(ADC1);
	adc_enable_scan_mode(ADC1);
	adc_set_regular_sequence(ADC1, 3, seq);
	adc_start_conversion_regular(ADC1);
	const uint32_t t0 = dwt_read_cycle_counter();

	while (!dma_get_interrupt_flag(DMA1, DMA_CHANNEL1, DMA_TCIF) &&
	       cycles_since(t0) < rcc_ahb_frequency / 100) {
		continue;
	}
	const bool ok = dma_get_interrupt_flag(DMA1, DMA_CHANNEL1, DMA_TCIF);

	for (unsigned i = 0; i < 3; i++) {
		results.seq[i] = scan_buf[i];
	}
	adc_disable_dma(ADC1);
	adc_disable_scan_mode(ADC1);
	dma_channel_reset(DMA1, DMA_CHANNEL1);
	if (ok && within(results.seq[0], results.vref_raw, 8) &&
	    within(results.seq[2], results.vref_raw, 8) &&
	    within(results.seq[1], results.temp_raw, 20)) {
		results.ok |= 1U << OK_SEQ;
	}

	/* Injected: VREF twice, the second with an offset of VREF + 100. */
	uint8_t inj[2] = { ADC_CHANNEL_VREF, ADC_CHANNEL_VREF };

	adc_enable_scan_mode(ADC1);
	adc_set_injected_sequence(ADC1, 2, inj);
	adc_set_injected_offset(ADC1, 1, 0);
	adc_set_injected_offset(ADC1, 2, results.vref_raw + 100);
	adc_enable_external_trigger_injected(ADC1, ADC_CR2_JEXTSEL_JSWSTART);
	adc_start_conversion_injected(ADC1);
	const uint32_t start = dwt_read_cycle_counter();

	while (!adc_eoc_injected(ADC1) && cycles_since(start) < rcc_ahb_frequency / 100) {
		continue;
	}
	results.inj[0] = (int16_t)adc_read_injected(ADC1, 1);
	results.inj[1] = (int16_t)adc_read_injected(ADC1, 2);
	/*
	 * On the F1 an injected conversion also sets EOC. Clear it with
	 * JEOC/JSTRT: while a stale EOC is pending, the next regular
	 * conversion doesn't raise the analog watchdog flag (seen on this
	 * part).
	 */
	adc_clear_flag(ADC1, ADC_SR_EOC | ADC_SR_JEOC | ADC_SR_JSTRT);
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
		results.awd[i] = adc_get_flag(ADC1, ADC_SR_AWD);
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

	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_13DOT5CYC);
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_TIM3_TRGO);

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
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_SWSTART);
	/*
	 * A conversion TIM3 started just before may still finish and set EOC:
	 * let it, and read it away, or the next convert() returns it at once.
	 */
	delay_us(10);
	(void)adc_read_regular(ADC1);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_239DOT5CYC);
	results.trig_count = n;
	if (n >= 49 && n <= 51) {
		results.ok |= 1U << OK_TRIG;
	}
}

/* F1 input with pull-up (up) or pull-down, set through ODR. */
static void input_pull(uint32_t port, uint16_t pin, bool up)
{
	if (up) {
		gpio_set(port, pin);
	} else {
		gpio_clear(port, pin);
	}
	gpio_set_mode(port, GPIO_MODE_INPUT, GPIO_CNF_INPUT_PULL_UPDOWN, pin);
}

/* Drive one pin and check another follows, both levels. */
static bool linked(uint32_t oport, uint16_t opin, uint32_t iport, uint16_t ipin)
{
	bool ok = true;

	gpio_set_mode(oport, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_PUSHPULL, opin);
	for (int level = 0; level < 2; level++) {
		input_pull(iport, ipin, !level);
		if (level) {
			gpio_set(oport, opin);
		} else {
			gpio_clear(oport, opin);
		}
		delay_us(100);
		ok &= (gpio_get(iport, ipin) != 0) == (level != 0);
	}
	gpio_set_mode(oport, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, opin);
	gpio_set_mode(iport, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, ipin);
	return ok;
}

static const struct wire {
	uint16_t out;		/* on GPIOB */
	uint16_t in;		/* on GPIOA */
	uint8_t channel;
} wires[3] = {
	{ GPIO13, GPIO5, 5 },
	{ GPIO14, GPIO6, 6 },
	{ GPIO15, GPIO7, 7 },
};

static void test_wired(void)
{
	for (unsigned i = 0; i < 3; i++) {
		if (linked(GPIOB, wires[i].out, GPIOA, wires[i].in)) {
			results.wired |= 1U << i;
		}
	}
	for (unsigned i = 0; i < 3; i++) {
		if (!(results.wired & (1U << i))) {
			continue;
		}
		gpio_set_mode(GPIOA, GPIO_MODE_INPUT, GPIO_CNF_INPUT_ANALOG, wires[i].in);
		gpio_set_mode(GPIOB, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_PUSHPULL,
			      wires[i].out);
		gpio_clear(GPIOB, wires[i].out);
		delay_us(100);
		results.wired_raw[2 * i] = convert(wires[i].channel);
		gpio_set(GPIOB, wires[i].out);
		delay_us(100);
		results.wired_raw[2 * i + 1] = convert(wires[i].channel);
		gpio_set_mode(GPIOB, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, wires[i].out);
		gpio_set_mode(GPIOA, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, wires[i].in);
		if (results.wired_raw[2 * i] < 40 && results.wired_raw[2 * i + 1] > 4055) {
			results.wired_ok |= 1U << i;
		}
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_ADC1);
	rcc_periph_clock_enable(RCC_DMA1);
	led_off();
	led_setup();

	test_clocks();
	test_swstart();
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
