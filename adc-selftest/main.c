/*
 * ADC self-test for the libopencm3 STM32H5 ADC support.
 *
 * Part 1 needs no wiring:
 *  - ADC clock from each source (async: HCLK, SYSCLK, PLL2 R, HSE, HSI, CSI
 *    through the ADC prescaler; sync: HCLK / 4), from the rate of
 *    continuous conversions timed with the cycle counter.
 *  - Calibration, then the internal channels against the factory
 *    calibration: VDDA from VREFINT, temperature, VBAT / 4 and VDDCORE.
 *  - 12/10/8/6-bit resolution, left alignment, a 3-channel sequence with
 *    EOS, oversampling, and conversions triggered by TIM6 at 1 kHz.
 *
 * Part 2 uses whichever of the SPI self-test wires are present: PB13, PB14
 * and PB15 as GPIO outputs drive channels 19 (PA5), 3 (PA6) and 7 (PA7),
 * read single-ended at both levels; with PB14-PA6 and PB15-PA7 both
 * present, channel 3 is also read differentially (PA6 - PA7) at full
 * negative and full positive scale. (The ADC only reads a pin in analog mode, so a pin
 * can't be checked against its own output.)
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
#include "board.h"

#define NCONV	64	/* conversions timed per clock case */

/* TIM6 by register, so the test doesn't need the timer driver. */
#define TIM6_CR1	MMIO32(TIM6_BASE + 0x00U)
#define TIM6_CR2	MMIO32(TIM6_BASE + 0x04U)
#define TIM6_EGR	MMIO32(TIM6_BASE + 0x14U)
#define TIM6_PSC	MMIO32(TIM6_BASE + 0x28U)
#define TIM6_ARR	MMIO32(TIM6_BASE + 0x2CU)
#define TIM_CR2_MMS_UPDATE_VAL	(0x2U << 4)

static const struct clk_case {
	uint32_t ckmode;
	uint8_t sel;		/* kernel clock, for async */
	uint8_t presc;
	uint32_t adc_hz;	/* expected ADC clock */
} clk_cases[] = {
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_HCLK, ADC_CCR_PRESC_DIV4, 62500000 },
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_SYSCLK, ADC_CCR_PRESC_DIV8, 31250000 },
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_PLL2R, ADC_CCR_PRESC_NODIV, 50000000 },
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_HSE, ADC_CCR_PRESC_NODIV, 8000000 },
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_HSI, ADC_CCR_PRESC_NODIV, 32000000 },
	{ ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_CSI, ADC_CCR_PRESC_NODIV, 4000000 },
	{ ADC_CCR_CKMODE_DIV4, RCC_CCIPR5_ADCDACSEL_HCLK, ADC_CCR_PRESC_NODIV, 62500000 },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

/* Checks, one bit each in results.ok. */
enum {
	OK_CAL, OK_VDDA, OK_TEMP, OK_VBAT, OK_VCORE, OK_RES, OK_ALIGN, OK_SEQ,
	OK_OVS, OK_TRIG, NOK
};

struct results {
	uint32_t kernel_hz[NCLK];	/* rcc_get_adc_clk_freq(), async cases */
	uint32_t adc_hz[NCLK];		/* measured */
	uint32_t clk_ok;
	uint32_t calfact;
	uint32_t vref_raw, vrefint_cal;
	uint32_t vdda_mv;
	int32_t temp_c10;		/* 0.1 degC */
	uint32_t vbat_mv, vcore_mv;
	uint32_t res_raw[4];		/* VREFINT at 12, 10, 8, 6 bits */
	uint32_t left_raw;		/* VREFINT, 12-bit left aligned */
	uint32_t seq[3];		/* VREF, TEMP, VREF */
	uint32_t ovs[2];		/* 16x >> 4, 16x >> 0 */
	uint32_t trig_count;		/* TIM6 1 kHz over 50 ms */
	uint32_t ok;			/* bit per check */
	uint32_t wired;			/* bit per wire: PB13-PA5, PB14-PA6, PB15-PA7 */
	uint32_t wired_raw[10];		/* ch19 L/H, ch3 L/H, ch7 L/H, diff LL LH HL HH */
	uint32_t wired_ok;		/* bit per wire, bit 3 differential */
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

/* Reset, clock, regulator, calibrate, enable. */
static void adc_bringup(uint32_t ckmode, uint8_t sel, uint8_t presc)
{
	rcc_periph_reset_pulse(RST_ADC);
	rcc_set_peripheral_clk_sel(ADC1, sel);
	adc_set_clk_source(ADC1, ckmode);
	adc_set_clk_prescale(ADC1, presc);
	adc_disable_deeppwd(ADC1);
	adc_enable_regulator(ADC1);
	delay_us(30);
	adc_calibrate(ADC1);
	delay_us(1);
	adc_power_on(ADC1);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_640DOT5CYC);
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

/*
 * ADC clock from continuous conversions: 640.5 + 12.5 ADC clocks each at
 * 12 bits. Timed from the first EOC to the NCONV+1th.
 */
static uint32_t measure_adc_clock(void)
{
	uint8_t ch = ADC_CHANNEL_VREF;
	uint32_t start = 0;

	adc_set_regular_sequence(ADC1, 1, &ch);
	adc_set_continuous_conversion_mode(ADC1);
	adc_start_conversion_regular(ADC1);
	for (int i = 0; i <= NCONV; i++) {
		const uint32_t t0 = dwt_read_cycle_counter();

		while (!adc_eoc(ADC1)) {
			if (cycles_since(t0) > rcc_ahb_frequency / 100) {
				return 0;
			}
		}
		(void)adc_read_regular(ADC1);
		if (i == 0) {
			start = dwt_read_cycle_counter();
		}
	}
	const uint32_t cycles = cycles_since(start);

	adc_power_off(ADC1);
	adc_set_single_conversion_mode(ADC1);
	return (uint32_t)((uint64_t)NCONV * 6530U * rcc_ahb_frequency / cycles / 10U);
}

static void test_clocks(void)
{
	for (unsigned i = 0; i < NCLK; i++) {
		const struct clk_case *c = &clk_cases[i];

		adc_bringup(c->ckmode, c->sel, c->presc);
		if (c->ckmode == ADC_CCR_CKMODE_CKX) {
			results.kernel_hz[i] = rcc_get_adc_clk_freq(ADC1);
		}
		results.adc_hz[i] = measure_adc_clock();
		const bool kernel_ok = c->ckmode != ADC_CCR_CKMODE_CKX ||
				       results.kernel_hz[i] / (c->presc ? 2U * c->presc : 1U) ==
				       c->adc_hz || c->presc > ADC_CCR_PRESC_DIV12;

		if (kernel_ok && within(results.adc_hz[i], c->adc_hz, c->adc_hz / 100)) {
			results.clk_ok |= 1U << i;
		}
	}
}

static void test_internal(void)
{
	adc_bringup(ADC_CCR_CKMODE_CKX, RCC_CCIPR5_ADCDACSEL_HCLK, ADC_CCR_PRESC_DIV4);
	results.calfact = ADC_CALFACT(ADC1);
	if (results.calfact != 0) {
		results.ok |= 1U << OK_CAL;
	}

	adc_enable_vrefint();
	adc_enable_temperature_sensor();
	adc_enable_vbat_sensor();
	ADC_OR(ADC1) |= ADC_OR_OP1;
	delay_us(50);

	results.vrefint_cal = ST_VREFINT_CAL;
	results.vref_raw = convert16(ADC_CHANNEL_VREF);
	const uint32_t vdda = 3300U * results.vrefint_cal / results.vref_raw;

	results.vdda_mv = vdda;
	if (vdda > 3150 && vdda < 3450) {
		results.ok |= 1U << OK_VDDA;
	}

	/* Calibration points were taken with VDDA = 3.3 V. */
	const int32_t ts = (int32_t)(convert16(ADC_CHANNEL_TEMP) * vdda / 3300U);
	const int32_t cal1 = ST_TSENSE_CAL1_30C, cal2 = ST_TSENSE_CAL2_130C;

	results.temp_c10 = (ts - cal1) * 1000 / (cal2 - cal1) + 300;
	if (results.temp_c10 > 100 && results.temp_c10 < 700) {
		results.ok |= 1U << OK_TEMP;
	}

	results.vbat_mv = 4U * convert16(ADC_CHANNEL_VBAT_H503) * vdda / 4095U;
	if (results.vbat_mv > 2000 && results.vbat_mv < 3600) {
		results.ok |= 1U << OK_VBAT;
	}
	results.vcore_mv = convert16(ADC_CHANNEL_VDDCORE_H503) * vdda / 4095U;
	if (results.vcore_mv > 1000 && results.vcore_mv < 1500) {
		results.ok |= 1U << OK_VCORE;
	}
	adc_disable_vbat_sensor();
	ADC_OR(ADC1) &= ~ADC_OR_OP1;

	/* Resolution: the same voltage at 12, 10, 8 and 6 bits. */
	static const uint16_t res[4] = {
		ADC_CFGR1_RES_12_BIT, ADC_CFGR1_RES_10_BIT, ADC_CFGR1_RES_8_BIT, ADC_CFGR1_RES_6_BIT,
	};
	bool res_ok = true;

	for (int i = 0; i < 4; i++) {
		adc_set_resolution(ADC1, res[i]);
		results.res_raw[i] = convert16(ADC_CHANNEL_VREF);
		const uint32_t want = results.vref_raw >> (2 * i);

		res_ok &= within(results.res_raw[i], want, 2 + (want >> 6));
	}
	if (res_ok) {
		results.ok |= 1U << OK_RES;
	}
	adc_set_resolution(ADC1, ADC_CFGR1_RES_12_BIT);

	adc_set_left_aligned(ADC1);
	results.left_raw = convert(ADC_CHANNEL_VREF);	/* single: averages fill bits 3:0 */
	adc_set_right_aligned(ADC1);
	if (within(results.left_raw, results.vref_raw << 4, 64) && !(results.left_raw & 0xF)) {
		results.ok |= 1U << OK_ALIGN;
	}

	/* A 3-channel sequence: one EOC per conversion, EOS after the last. */
	static const uint8_t seq[3] = { ADC_CHANNEL_VREF, ADC_CHANNEL_TEMP, ADC_CHANNEL_VREF };
	bool seq_ok = true;

	ADC_ISR(ADC1) = ADC_ISR_EOS;
	adc_set_regular_sequence(ADC1, 3, seq);
	adc_start_conversion_regular(ADC1);
	for (int i = 0; i < 3; i++) {
		while (!adc_eoc(ADC1)) {
			continue;
		}
		seq_ok &= (i == 2) == adc_eos(ADC1) || i == 2;
		results.seq[i] = adc_read_regular(ADC1);
	}
	seq_ok &= adc_eos(ADC1);
	seq_ok &= within(results.seq[0], results.vref_raw, 8) &&
		  within(results.seq[2], results.vref_raw, 8) &&
		  !within(results.seq[1], results.vref_raw, 8);
	if (seq_ok) {
		results.ok |= 1U << OK_SEQ;
	}

	/* Oversampling 16x: shifted back to 12 bits, and the raw 16-bit sum. */
	adc_enable_oversampling(ADC1, 4, 4);
	results.ovs[0] = convert(ADC_CHANNEL_VREF);
	adc_enable_oversampling(ADC1, 4, 0);
	results.ovs[1] = convert(ADC_CHANNEL_VREF);
	adc_disable_oversampling(ADC1);
	if (within(results.ovs[0], results.vref_raw, 4) &&
	    within(results.ovs[1], results.vref_raw * 16, 64)) {
		results.ok |= 1U << OK_OVS;
	}
}

/* One conversion per TIM6 update at 1 kHz, counted over 50 ms. */
static void test_trigger(void)
{
	rcc_periph_clock_enable(RCC_TIM6);
	rcc_periph_reset_pulse(RST_TIM6);
	/* APB1 undivided: TIM6 runs at HCLK. */
	TIM6_PSC = rcc_ahb_frequency / 1000000U - 1U;
	TIM6_ARR = 999;
	TIM6_EGR = 1;		/* load PSC */
	TIM6_CR2 = TIM_CR2_MMS_UPDATE_VAL;

	uint8_t ch = ADC_CHANNEL_VREF;

	adc_set_regular_sequence(ADC1, 1, &ch);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_47DOT5CYC);
	adc_enable_external_trigger_regular(ADC1, ADC_CFGR1_EXTSEL_TIM6_TRGO,
					    ADC_CFGR1_EXTEN_RISING_EDGE);
	adc_start_conversion_regular(ADC1);
	TIM6_CR1 = 1;

	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < rcc_ahb_frequency / 20) {
		if (adc_eoc(ADC1)) {
			(void)adc_read_regular(ADC1);
			results.trig_count++;
		}
	}
	TIM6_CR1 = 0;
	adc_power_off(ADC1);
	adc_disable_external_trigger_regular(ADC1);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_640DOT5CYC);
	if (within(results.trig_count, 50, 1)) {
		results.ok |= 1U << OK_TRIG;
	}
	adc_power_on(ADC1);
}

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
		delay_us(20);
		ok &= (gpio_get(iport, ipin) != 0) == (level != 0);
	}
	gpio_mode_setup(iport, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, ipin);
	return ok;
}

static const struct wire {
	uint32_t oport;
	uint16_t opin;
	uint32_t iport;
	uint16_t ipin;
	uint8_t channel;
} wires[3] = {
	{ GPIOB, GPIO13, GPIOA, GPIO5, 19 },
	{ GPIOB, GPIO14, GPIOA, GPIO6, 3 },
	{ GPIOB, GPIO15, GPIOA, GPIO7, 7 },
};

static void drive(const struct wire *w, bool high)
{
	if (high) {
		gpio_set(w->oport, w->opin);
	} else {
		gpio_clear(w->oport, w->opin);
	}
	delay_us(20);
}

static void test_wired(void)
{
	volatile uint32_t *r = results.wired_raw;

	for (int i = 0; i < 3; i++) {
		const struct wire *w = &wires[i];

		if (!linked(w->oport, w->opin, w->iport, w->ipin)) {
			continue;
		}
		results.wired |= 1U << i;
		drive(w, false);
		r[2 * i] = convert16(w->channel);
		drive(w, true);
		r[2 * i + 1] = convert16(w->channel);
		if (r[2 * i] < 64 && r[2 * i + 1] > 4030) {
			results.wired_ok |= 1U << i;
		}
	}
	if ((results.wired & 6) != 6) {
		return;
	}

	/* Differential channel 3: PA6 - PA7, mid-scale 2048 at 0 V. */
	adc_power_off(ADC1);
	ADC_DIFSEL(ADC1) |= 1U << 3;
	ADC_CR(ADC1) |= ADC_CR_ADCALDIF;
	adc_calibrate(ADC1);
	ADC_CR(ADC1) &= ~ADC_CR_ADCALDIF;
	delay_us(1);
	adc_power_on(ADC1);
	for (int i = 0; i < 4; i++) {
		drive(&wires[1], i & 2);
		drive(&wires[2], i & 1);
		r[6 + i] = convert16(3);
	}
	adc_power_off(ADC1);
	ADC_DIFSEL(ADC1) &= ~(1U << 3);
	adc_power_on(ADC1);

	/*
	 * LL, LH (PA7 high: full negative), HL (full positive), HH. Only LH and
	 * HL keep the common mode, (PA6 + PA7) / 2, near VREF+ / 2 as
	 * differential mode needs; LL and HH (0 V and VDD) are outside it and
	 * are recorded for information only.
	 */
	if (r[7] < 64 && r[8] > 4030) {
		results.wired_ok |= 1U << 3;
	}
}

int main(void)
{
	struct rcc_clock_config config = rcc_hse_8mhz_250mhz;

	/* PLL2 R 50 MHz from HSE (8 / 2 * 50 = 200 MHz VCO). */
	config.pll2 = (struct rcc_pll) {
		.pll_source = RCC_PLLCFGR_PLLSRC_HSE,
		.divm = 2, .divn = 50, .divr = 4,
	};
	rcc_clock_setup_pll(&config);
	dwt_enable_cycle_counter();
	rcc_osc_on(RCC_CSI);
	rcc_wait_for_osc_ready(RCC_CSI);

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_ADC);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO5 | GPIO6 | GPIO7);

	test_clocks();
	test_internal();
	test_trigger();
	test_wired();

	results.pass = results.clk_ok == (1U << NCLK) - 1 && results.ok == (1U << NOK) - 1 &&
		       results.wired_ok == (results.wired | ((results.wired & 6) == 6 ? 8 : 0));
	results.done = 1;

	gpio_set(LED_PORT, LED_PIN);
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (dwt_read_cycle_counter() - start < rcc_ahb_frequency / 20) {
				continue;
			}
			gpio_toggle(LED_PORT, LED_PIN);
		}
	}
}
