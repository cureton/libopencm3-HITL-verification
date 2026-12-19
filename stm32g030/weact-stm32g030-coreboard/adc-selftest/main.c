/*
 * ADC self-test for the libopencm3 STM32G0 ADC support on the STM32G030.
 * Needs no wiring.
 *
 *  - ADC clock from each source, from the rate of continuous conversions
 *    timed against the core's cycle count: async (kernel clock from
 *    ADCSEL: SYSCLK, PLL P, HSI16, through the ADC prescaler) and sync
 *    (PCLK / 2, PCLK / 4). libopencm3 has no rcc_get_adc_clk_freq() for the
 *    G0, so only the measured rate is checked.
 *  - Calibration, then the internal channels against the factory
 *    calibration (taken at VDDA = 3.0 V on the G0): VDDA from VREFINT, and
 *    the temperature from TS_CAL1 (30 degC) and TS_CAL2 (130 degC). The
 *    G030 has no VBAT channel.
 *  - 12/10/8/6-bit resolution and left alignment.
 *  - Sequences: the G0 converts the channels selected in CHSELR in channel
 *    order, upward or (SCANDIR) downward; adc_set_regular_sequence()
 *    picks the direction from the list. TEMP, VREF upward and VREF, TEMP
 *    downward, each with EOC per conversion and EOS after the last.
 *  - Oversampling 16x, shifted and unshifted, and conversions triggered by
 *    TIM3 TRGO at 1 kHz. libopencm3 has no G0 calls for either, so the test
 *    sets CFGR2 OVSE/OVSR/OVSS and CFGR1 EXTSEL/EXTEN itself.
 *
 * RES, OVS and CKMODE can only change with the ADC disabled (ADEN = 0).
 * Timing uses app-test-lib/cycles.h (the M0+ has no DWT cycle counter).
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"
#include "cycles.h"

#define NCONV	64	/* conversions timed per clock case */
#define CONV_CLOCKS_X10	1730U	/* 160.5 + 12.5 ADC clocks at 12 bits */

static const struct clk_case {
	uint32_t ckmode;
	uint8_t sel;		/* kernel clock, for async */
	uint8_t presc;
	uint32_t adc_hz;	/* expected ADC clock */
} clk_cases[] = {
	{ ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_SYSCLK, ADC_CCR_PRESC_DIV2, 32000000 },
	{ ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_SYSCLK, ADC_CCR_PRESC_DIV8, 8000000 },
	/* PLL P: 128 MHz VCO / 2 */
	{ ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_PLLPCLK, ADC_CCR_PRESC_DIV4, 16000000 },
	{ ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_HSI16, ADC_CCR_PRESC_NODIV, 16000000 },
	{ ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_HSI16, ADC_CCR_PRESC_DIV256, 62500 },
	{ ADC_CFGR2_CKMODE_PCLK_DIV2, RCC_CCIPR_ADCSEL_SYSCLK, ADC_CCR_PRESC_NODIV, 32000000 },
	{ ADC_CFGR2_CKMODE_PCLK_DIV4, RCC_CCIPR_ADCSEL_SYSCLK, ADC_CCR_PRESC_NODIV, 16000000 },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

/* Checks, one bit each in results.ok. */
enum {
	OK_CAL, OK_VDDA, OK_TEMP, OK_RES, OK_ALIGN, OK_SEQ_UP, OK_SEQ_DOWN,
	OK_OVS, OK_TRIG, NOK
};

struct results {
	uint32_t adc_hz[NCLK];		/* measured */
	uint32_t clk_ok;
	uint32_t calfact;
	uint32_t vref_raw, vrefint_cal;
	uint32_t vdda_mv;
	int32_t temp_c10;		/* 0.1 degC */
	uint32_t res_raw[4];		/* VREFINT at 12, 10, 8, 6 bits */
	uint32_t left_raw;		/* VREFINT, 12-bit left aligned */
	uint32_t seq_up[2];		/* TEMP, VREF */
	uint32_t seq_down[2];		/* VREF, TEMP */
	uint32_t ovs[2];		/* 16x >> 4, 16x >> 0 */
	uint32_t trig_count;		/* TIM3 1 kHz over 50 ms */
	uint32_t ok;			/* bit per check */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t cycles_since(uint32_t start)
{
	return cycles_now() - start;
}

static void delay_us(uint32_t us)
{
	const uint32_t start = cycles_now();

	while (cycles_since(start) < us * (rcc_ahb_frequency / 1000000U)) {
		continue;
	}
}

static bool within(uint32_t got, uint32_t want, uint32_t tol)
{
	return got + tol >= want && got <= want + tol;
}

/* Reset, clock, regulator, calibrate, enable. */
static void adc_bringup(uint32_t ckmode, uint8_t sel, uint8_t presc)
{
	rcc_periph_reset_pulse(RST_ADC);
	rcc_set_peripheral_clk_sel(ADC1, sel);
	adc_set_clk_source(ADC1, ckmode);
	adc_set_clk_prescale(ADC1, presc);
	adc_enable_regulator(ADC1);
	delay_us(20);				/* tADCVREG_STUP */
	adc_calibrate(ADC1);
	adc_enable_vrefint();
	adc_enable_temperature_sensor();
	adc_power_on(ADC1);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMPx_160DOT5CYC);
}

static void adc_stop(void)
{
	if (ADC_CR(ADC1) & ADC_CR_ADSTART) {
		ADC_CR(ADC1) |= ADC_CR_ADSTP;
		while (ADC_CR(ADC1) & ADC_CR_ADSTP) {
			continue;
		}
	}
}

static uint32_t convert(uint8_t channel)
{
	adc_set_regular_sequence(ADC1, 1, &channel);
	adc_start_conversion_regular(ADC1);
	while (!adc_eoc(ADC1)) {
		continue;
	}
	return adc_read_regular(ADC1);
}

/* Average of 16 conversions, for a steadier reading. */
static uint32_t convert16(uint8_t channel)
{
	uint32_t sum = 0;

	for (int i = 0; i < 16; i++) {
		sum += convert(channel);
	}
	return (sum + 8) / 16;
}

/* ADC clock from continuous conversions, first EOC to the NCONV+1th. */
static uint32_t measure_adc_clock(uint32_t adc_hz)
{
	uint8_t ch = ADC_CHANNEL_VREF;
	uint32_t start = 0;
	/* 64 conversions at 62.5 kHz take 177 ms; allow 4x a conversion */
	const uint32_t timeout = (uint32_t)((uint64_t)rcc_ahb_frequency * 4U *
					    CONV_CLOCKS_X10 / 10U / adc_hz);

	adc_set_regular_sequence(ADC1, 1, &ch);
	adc_set_continuous_conversion_mode(ADC1);
	adc_start_conversion_regular(ADC1);
	for (int i = 0; i <= NCONV; i++) {
		const uint32_t t0 = cycles_now();

		while (!adc_eoc(ADC1)) {
			if (cycles_since(t0) > timeout) {
				adc_stop();
				return 0;
			}
		}
		(void)adc_read_regular(ADC1);
		if (i == 0) {
			start = cycles_now();
		}
	}
	const uint32_t cycles = cycles_since(start);

	adc_stop();
	adc_set_single_conversion_mode(ADC1);
	adc_power_off(ADC1);
	return (uint32_t)((uint64_t)NCONV * CONV_CLOCKS_X10 * rcc_ahb_frequency /
			  cycles / 10U);
}

static void test_clocks(void)
{
	for (unsigned i = 0; i < NCLK; i++) {
		const struct clk_case *c = &clk_cases[i];

		adc_bringup(c->ckmode, c->sel, c->presc);
		results.adc_hz[i] = measure_adc_clock(c->adc_hz);
		if (within(results.adc_hz[i], c->adc_hz, c->adc_hz / 100)) {
			results.clk_ok |= 1U << i;
		}
	}
}

/* RES and OVS can only change with ADEN = 0. */
static void set_resolution(uint16_t res)
{
	adc_power_off(ADC1);
	adc_set_resolution(ADC1, res);
	adc_power_on(ADC1);
}

static void set_oversampling(bool on, uint32_t ratio, uint32_t shift)
{
	adc_power_off(ADC1);
	uint32_t r = ADC_CFGR2(ADC1) & ~(ADC_CFGR2_OVSE |
					 (ADC_CFGR2_OVSR_MASK << ADC_CFGR2_OVSR_SHIFT) |
					 (ADC_CFGR2_OVSS_MASK << ADC_CFGR2_OVSS_SHIFT));

	if (on) {
		r |= ADC_CFGR2_OVSE | (ratio << ADC_CFGR2_OVSR_SHIFT) |
		     (shift << ADC_CFGR2_OVSS_SHIFT);
	}
	ADC_CFGR2(ADC1) = r;
	adc_power_on(ADC1);
}

/* A 2-channel sequence: one EOC per conversion, EOS after the last. */
static bool sequence(const uint8_t seq[2], volatile uint32_t got[2])
{
	bool ok = true;

	ADC_ISR(ADC1) = ADC_ISR_EOS;
	adc_set_regular_sequence(ADC1, 2, seq);
	adc_start_conversion_regular(ADC1);
	for (int i = 0; i < 2; i++) {
		while (!adc_eoc(ADC1)) {
			continue;
		}
		ok &= i == 1 || !adc_eos(ADC1);
		got[i] = adc_read_regular(ADC1);
	}
	while (ADC_CR(ADC1) & ADC_CR_ADSTART) {
		continue;
	}
	return ok && adc_eos(ADC1);
}

static void test_internal(void)
{
	adc_bringup(ADC_CFGR2_CKMODE_ADCCLK, RCC_CCIPR_ADCSEL_HSI16, ADC_CCR_PRESC_NODIV);
	results.calfact = ADC_CALFACT(ADC1);
	if (results.calfact != 0) {
		results.ok |= 1U << OK_CAL;
	}
	delay_us(50);

	results.vrefint_cal = ST_VREFINT_CAL;
	results.vref_raw = convert16(ADC_CHANNEL_VREF);
	const uint32_t vdda = 3000U * results.vrefint_cal / results.vref_raw;

	results.vdda_mv = vdda;
	if (vdda > 3150 && vdda < 3450) {
		results.ok |= 1U << OK_VDDA;
	}

	/* Calibration points were taken with VDDA = 3.0 V. */
	const int32_t ts = (int32_t)(convert16(ADC_CHANNEL_TEMP) * vdda / 3000U);
	const int32_t cal1 = ST_TSENSE_CAL1_30C, cal2 = ST_TSENSE_CAL2_130C;

	results.temp_c10 = (ts - cal1) * 1000 / (cal2 - cal1) + 300;
	if (results.temp_c10 > 100 && results.temp_c10 < 700) {
		results.ok |= 1U << OK_TEMP;
	}

	/* Resolution: the same voltage at 12, 10, 8 and 6 bits. */
	static const uint16_t res[4] = {
		ADC_CFGR1_RES_12_BIT, ADC_CFGR1_RES_10_BIT, ADC_CFGR1_RES_8_BIT, ADC_CFGR1_RES_6_BIT,
	};
	bool res_ok = true;

	for (int i = 0; i < 4; i++) {
		set_resolution(res[i]);
		results.res_raw[i] = convert16(ADC_CHANNEL_VREF);
		const uint32_t want = results.vref_raw >> (2 * i);

		res_ok &= within(results.res_raw[i], want, 2 + (want >> 6));
	}
	if (res_ok) {
		results.ok |= 1U << OK_RES;
	}
	set_resolution(ADC_CFGR1_RES_12_BIT);

	adc_set_left_aligned(ADC1);
	results.left_raw = convert(ADC_CHANNEL_VREF);
	adc_set_right_aligned(ADC1);
	if (within(results.left_raw, results.vref_raw << 4, 128) && !(results.left_raw & 0xF)) {
		results.ok |= 1U << OK_ALIGN;
	}

	static const uint8_t up[2] = { ADC_CHANNEL_TEMP, ADC_CHANNEL_VREF };
	static const uint8_t down[2] = { ADC_CHANNEL_VREF, ADC_CHANNEL_TEMP };

	if (sequence(up, results.seq_up) &&
	    within(results.seq_up[1], results.vref_raw, 12) &&
	    !within(results.seq_up[0], results.vref_raw, 12)) {
		results.ok |= 1U << OK_SEQ_UP;
	}
	if (sequence(down, results.seq_down) &&
	    within(results.seq_down[0], results.vref_raw, 12) &&
	    !within(results.seq_down[1], results.vref_raw, 12) &&
	    (ADC_CFGR1(ADC1) & ADC_CFGR1_SCANDIR)) {
		results.ok |= 1U << OK_SEQ_DOWN;
	}

	/* Oversampling 16x: shifted back to 12 bits, and the raw 16-bit sum. */
	set_oversampling(true, ADC_CFGR2_OVSR_16x, 4);
	results.ovs[0] = convert(ADC_CHANNEL_VREF);
	set_oversampling(true, ADC_CFGR2_OVSR_16x, 0);
	results.ovs[1] = convert(ADC_CHANNEL_VREF);
	set_oversampling(false, 0, 0);
	if (within(results.ovs[0], results.vref_raw, 6) &&
	    within(results.ovs[1], results.vref_raw * 16, 96)) {
		results.ok |= 1U << OK_OVS;
	}
}

/* One conversion per TIM3 update at 1 kHz, counted over 50 ms. */
static void test_trigger(void)
{
	rcc_periph_clock_enable(RCC_TIM3);
	rcc_periph_reset_pulse(RST_TIM3);
	timer_set_prescaler(TIM3, rcc_get_timer_clk_freq(TIM3) / 1000000U - 1U);
	timer_set_period(TIM3, 999);
	timer_generate_event(TIM3, TIM_EGR_UG);
	timer_set_master_mode(TIM3, TIM_CR2_MMS_UPDATE);

	uint8_t ch = ADC_CHANNEL_VREF;

	adc_set_regular_sequence(ADC1, 1, &ch);
	ADC_CFGR1(ADC1) = (ADC_CFGR1(ADC1) & ~(ADC_CFGR1_EXTSEL | ADC_CFGR1_EXTEN_MASK)) |
			  ADC_CFGR1_EXTSEL_VAL(ADC_CFGR1_EXTSEL_TIM3_TRGO) |
			  ADC_CFGR1_EXTEN_RISING_EDGE;
	adc_start_conversion_regular(ADC1);	/* armed: waits for triggers */
	timer_enable_counter(TIM3);

	const uint32_t start = cycles_now();

	while (cycles_since(start) < rcc_ahb_frequency / 20) {
		if (adc_eoc(ADC1)) {
			(void)adc_read_regular(ADC1);
			results.trig_count++;
		}
	}
	timer_disable_counter(TIM3);
	adc_stop();
	ADC_CFGR1(ADC1) &= ~(ADC_CFGR1_EXTSEL | ADC_CFGR1_EXTEN_MASK);
	if (within(results.trig_count, 50, 1)) {
		results.ok |= 1U << OK_TRIG;
	}
}

int main(void)
{
	board_clock_setup();
	cycles_enable();
	/*
	 * The 64 MHz preset sets PLL P to /2 (64 MHz) but leaves its output
	 * off; without it the ADC has no clock and calibration never ends.
	 */
	rcc_enable_pllp(true);

	rcc_periph_clock_enable(RCC_ADC);
	led_setup();

	test_clocks();
	test_internal();
	test_trigger();

	results.pass = results.clk_ok == (1U << NCLK) - 1 && results.ok == (1U << NOK) - 1;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			delay_us(50000);
			led_toggle();
		}
	}
}
