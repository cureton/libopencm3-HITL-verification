/*
 * Low-power timer (LPTIM1, LPTIM2) self-test for the libopencm3 STM32H5
 * LPTIM support. Needs no wiring.
 *
 * 1. Clock: count rate against the DWT cycle counter for each kernel clock
 *    source (PCLK, LSE, LSI, per_ck), against rcc_get_lptimer_clk_freq().
 * 2. Interrupts: ARR match at ~200 Hz on LSE, and the update event every
 *    5 periods with the repetition counter.
 * 3. PWM: LPTIM2 channel 1 drives 10 kHz, 30% PWM on PA4 and, internally,
 *    LPTIM1 input 1, which counts its rising edges against LPTIM2's ARR
 *    matches. The duty cycle (both polarities) is sampled on PA4.
 * 4. Input capture: periods of the internal capture sources (LSE, LSI,
 *    HSE/8 on LPTIM1) with prescaler, and both edges of MCO1 (LSE) on
 *    LPTIM1 channel 1. LPTIM2's HSI/1024, CSI/128 and HSI/8 are only
 *    recorded: they give no edges on this part (nor to TIM2/TIM3).
 * 5. Trigger: LPTIM2 in single mode started by a GPDMA1 channel 0
 *    transfer complete (external trigger 4).
 * 6. COUNTRST resets the counter.
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/lptimer.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

enum {
	OK_RATE, OK_IRQ, OK_EDGES, OK_DUTY, OK_CAPTURE, OK_MCO, OK_TRIGGER,
	OK_COUNTRST, NOK
};

#define NRATE 6
#define NCAP 6

struct results {
	uint32_t expect_hz[NRATE];	/* L1 PCLK/128, LSE, LSI, PER/32; L2 PCLK/128, LSE */
	uint32_t rate_hz[NRATE];
	uint32_t dier_disabled;		/* DIER read back after a write while disabled */
	uint32_t arrm_irqs, ue_irqs;	/* in 500 ms */
	uint32_t edges, periods;
	uint32_t duty_high_x1000, duty_low_x1000;
	uint32_t cap[NCAP];		/* L1 LSE, LSI, HSE/8; L2 HSI/1024, CSI/128, HSI/8 */
	uint32_t mco_a, mco_b;
	uint32_t trig_before, trig_after;
	uint32_t countrst_before, countrst_after;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static volatile uint32_t arrm_count, ue_count, l2_periods;

static uint32_t cycles_per_us(void)
{
	return rcc_ahb_frequency / 1000000U;
}

static void delay_us(uint32_t us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < us * cycles_per_us()) {
		continue;
	}
}

static bool wait_flag(uint32_t lptim, uint32_t flag, uint32_t timeout_us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!lptimer_get_flag(lptim, flag)) {
		if (dwt_read_cycle_counter() - start > timeout_us * cycles_per_us()) {
			return false;
		}
	}
	return true;
}

void lptim1_isr(void)
{
	const uint32_t isr = LPTIM_ISR(LPTIM1);

	if (isr & LPTIM_ISR_ARRM) {
		lptimer_clear_flag(LPTIM1, LPTIM_ICR_ARRMCF);
		arrm_count++;
	}
	if (isr & LPTIM_ISR_UE) {
		lptimer_clear_flag(LPTIM1, LPTIM_ICR_UECF);
		ue_count++;
	}
}

void lptim2_isr(void)
{
	if (LPTIM_ISR(LPTIM2) & LPTIM_ISR_ARRM) {
		lptimer_clear_flag(LPTIM2, LPTIM_ICR_ARRMCF);
		l2_periods++;
	}
}

static void lptim_reset(uint32_t lptim)
{
	rcc_periph_reset_pulse(lptim == LPTIM1 ? RST_LPTIM1 : RST_LPTIM2);
}

/* Reset, select the kernel clock and prescaler, enable with this period. */
static void lptim_setup(uint32_t lptim, uint32_t clksel, uint32_t presc,
			uint16_t arr)
{
	lptim_reset(lptim);
	rcc_set_peripheral_clk_sel(lptim, clksel);
	lptimer_set_internal_clock_source(lptim);
	lptimer_set_prescaler(lptim, presc);
	lptimer_enable(lptim);
	lptimer_set_period(lptim, arr);
	lptimer_wait_write_done(lptim, LPTIM_ISR_ARROK);
}

/*
 * Count rate of a running LPTIM (ARR 0xFFFF) over `ms`, counting the
 * wraps from the ARR match flag.
 */
static uint32_t measure_rate(uint32_t lptim, uint32_t ms)
{
	uint32_t wraps = 0;

	lptimer_clear_flag(lptim, LPTIM_ICR_ARRMCF);
	const uint32_t t0 = dwt_read_cycle_counter();
	const uint16_t c0 = lptimer_read_counter(lptim);

	if (lptimer_get_flag(lptim, LPTIM_ISR_ARRM) && c0 < 0x8000) {
		lptimer_clear_flag(lptim, LPTIM_ICR_ARRMCF);	/* wrapped before c0 */
	}
	while (dwt_read_cycle_counter() - t0 < ms * 1000U * cycles_per_us()) {
		if (lptimer_get_flag(lptim, LPTIM_ISR_ARRM)) {
			lptimer_clear_flag(lptim, LPTIM_ICR_ARRMCF);
			wraps++;
		}
	}
	const uint16_t c1 = lptimer_read_counter(lptim);
	const uint32_t t1 = dwt_read_cycle_counter();

	if (lptimer_get_flag(lptim, LPTIM_ISR_ARRM) && c1 < 0x8000) {
		wraps++;					/* wrapped before c1 */
	}
	const uint64_t counts = (uint64_t)wraps * 65536U + c1 - c0;

	return (uint32_t)((counts * rcc_ahb_frequency + (t1 - t0) / 2) / (t1 - t0));
}

static bool within(uint32_t v, uint32_t want, uint32_t ppm)
{
	const uint64_t d = v > want ? v - want : want - v;

	return d * 1000000U <= (uint64_t)want * ppm;
}

static void test_rates(void)
{
	static const struct {
		uint32_t lptim, clksel, presc, div, ms;
	} c[NRATE] = {
		{ LPTIM1, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_128, 128, 200 },
		{ LPTIM1, RCC_CCIPR2_LPTIMSEL_LSE, LPTIM_CFGR_PRESC_1, 1, 1000 },
		{ LPTIM1, RCC_CCIPR2_LPTIMSEL_LSI, LPTIM_CFGR_PRESC_1, 1, 1000 },
		{ LPTIM1, RCC_CCIPR2_LPTIMSEL_PER, LPTIM_CFGR_PRESC_32, 32, 200 },
		{ LPTIM2, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_128, 128, 200 },
		{ LPTIM2, RCC_CCIPR2_LPTIMSEL_LSE, LPTIM_CFGR_PRESC_1, 1, 1000 },
	};
	bool ok = true;

	for (unsigned i = 0; i < NRATE; i++) {
		lptim_setup(c[i].lptim, c[i].clksel, c[i].presc, 0xFFFF);
		lptimer_start_counter(c[i].lptim, LPTIM_CR_CNTSTRT);
		results.expect_hz[i] = rcc_get_lptimer_clk_freq(c[i].lptim) / c[i].div;
		results.rate_hz[i] = measure_rate(c[i].lptim, c[i].ms);
		if (c[i].clksel == RCC_CCIPR2_LPTIMSEL_LSI) {
			/* The datasheet range over temperature. */
			ok &= results.rate_hz[i] >= 29400 && results.rate_hz[i] <= 33600;
		} else if (c[i].clksel == RCC_CCIPR2_LPTIMSEL_PER) {
			/* per_ck = HSI: 64 MHz +-0.3 MHz at 30 C, +-1% drift. */
			ok &= within(results.rate_hz[i], results.expect_hz[i], 15000);
		} else {
			ok &= within(results.rate_hz[i], results.expect_hz[i], 1000);
		}
		lptimer_disable(c[i].lptim);
	}
	if (ok) {
		results.ok |= 1U << OK_RATE;
	}
}

static void test_irq(void)
{
	lptim_reset(LPTIM1);
	LPTIM_DIER(LPTIM1) = LPTIM_DIER_ARRMIE;
	delay_us(100);
	results.dier_disabled = LPTIM_DIER(LPTIM1);

	lptim_setup(LPTIM1, RCC_CCIPR2_LPTIMSEL_LSE, LPTIM_CFGR_PRESC_1, 163);
	lptimer_set_repetition(LPTIM1, 4);
	lptimer_enable_irq(LPTIM1, LPTIM_DIER_ARRMIE | LPTIM_DIER_UEIE);
	lptimer_wait_write_done(LPTIM1, LPTIM_ISR_DIEROK);
	nvic_enable_irq(NVIC_LPTIM1_IRQ);

	arrm_count = 0;
	ue_count = 0;
	lptimer_start_counter(LPTIM1, LPTIM_CR_CNTSTRT);
	delay_us(500000);
	results.arrm_irqs = arrm_count;
	results.ue_irqs = ue_count;
	nvic_disable_irq(NVIC_LPTIM1_IRQ);
	lptimer_disable(LPTIM1);

	/* 32768 / 164 = 199.8 Hz, and an update event every 5 periods. */
	const int32_t ue = (int32_t)results.ue_irqs - (int32_t)results.arrm_irqs / 5;

	if (results.arrm_irqs >= 98 && results.arrm_irqs <= 102 && ue >= -1 && ue <= 1) {
		results.ok |= 1U << OK_IRQ;
	}
}

/* Fraction of time, x1000, PA4 reads high over ~5 ms. */
static uint32_t sample_pa4(void)
{
	uint32_t high = 0;
	const uint32_t n = 100000;

	for (uint32_t i = 0; i < n; i++) {
		if (gpio_get(GPIOA, GPIO4)) {
			high++;
		}
	}
	return (high * 1000U + n / 2) / n;
}

/* LPTIM2 PWM: PCLK1 / 128 = 1.953 MHz, ARR 194 (10.0 kHz), CCR1 136. */
static void l2_pwm_start(bool active_low)
{
	lptim_setup(LPTIM2, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_128, 194);
	lptimer_set_channel_compare(LPTIM2, LPTIM_CHANNEL1, 136);
	lptimer_wait_write_done(LPTIM2, LPTIM_ISR_CMP1OK);
	lptimer_oc_configure(LPTIM2, LPTIM_CHANNEL1, active_low);
	delay_us(5);		/* 3 x 128 kernel clocks between CCMR1 writes */
	lptimer_enable_channel(LPTIM2, LPTIM_CHANNEL1);
	lptimer_start_counter(LPTIM2, LPTIM_CR_CNTSTRT);
}

static void test_pwm(void)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO4);
	gpio_set_af(GPIOA, GPIO_AF3, GPIO4);

	/* LPTIM1 counts rising edges on input 1 = LPTIM2 channel 1. */
	lptim_reset(LPTIM1);
	rcc_set_peripheral_clk_sel(LPTIM1, RCC_CCIPR2_LPTIMSEL_PCLK);
	LPTIM_CFGR(LPTIM1) |= LPTIM_CFGR_COUNTMODE | LPTIM_CFGR_CKPOL_RISING;
	lptimer_set_input1_source(LPTIM1, LPTIM_CFGR2_IN1SEL_LPTIM);
	lptimer_enable(LPTIM1);
	lptimer_set_period(LPTIM1, 0xFFFF);
	lptimer_wait_write_done(LPTIM1, LPTIM_ISR_ARROK);
	lptimer_start_counter(LPTIM1, LPTIM_CR_CNTSTRT);

	l2_periods = 0;
	lptim_setup(LPTIM2, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_128, 194);
	lptimer_enable_irq(LPTIM2, LPTIM_DIER_ARRMIE);
	lptimer_wait_write_done(LPTIM2, LPTIM_ISR_DIEROK);
	nvic_enable_irq(NVIC_LPTIM2_IRQ);
	lptimer_set_channel_compare(LPTIM2, LPTIM_CHANNEL1, 136);
	lptimer_wait_write_done(LPTIM2, LPTIM_ISR_CMP1OK);
	lptimer_oc_configure(LPTIM2, LPTIM_CHANNEL1, false);
	delay_us(5);
	lptimer_enable_channel(LPTIM2, LPTIM_CHANNEL1);
	lptimer_start_counter(LPTIM2, LPTIM_CR_CNTSTRT);

	delay_us(20000);
	results.duty_high_x1000 = sample_pa4();
	delay_us(75000);
	lptimer_disable(LPTIM2);
	nvic_disable_irq(NVIC_LPTIM2_IRQ);
	delay_us(10);
	results.periods = l2_periods;
	results.edges = lptimer_read_counter(LPTIM1);
	lptimer_disable(LPTIM1);

	const uint32_t extra = results.edges - results.periods;

	if (results.periods > 900 && extra <= 1) {
		results.ok |= 1U << OK_EDGES;
	}

	l2_pwm_start(true);
	delay_us(1000);
	results.duty_low_x1000 = sample_pa4();
	lptimer_disable(LPTIM2);

	/* High from CCR1 to ARR: (194 - 136) / 195 = 29.7%, or 70.3% inverted. */
	if (results.duty_high_x1000 >= 287 && results.duty_high_x1000 <= 307 &&
	    results.duty_low_x1000 >= 693 && results.duty_low_x1000 <= 713) {
		results.ok |= 1U << OK_DUTY;
	}
}

/*
 * Period, in kernel clocks x prescaler, of a capture source: the difference
 * of two consecutive captures. 0 on timeout.
 */
static uint32_t capture_period(uint32_t lptim, enum lptimer_channel ch,
			       uint32_t source, uint32_t edge, uint32_t psc)
{
	const uint32_t flag = ch == LPTIM_CHANNEL2 ? LPTIM_ISR_CC2IF : LPTIM_ISR_CC1IF;
	uint16_t c[2];

	lptim_setup(lptim, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_1, 0xFFFF);
	lptimer_set_ic_source(lptim, ch, source);
	lptimer_ic_configure(lptim, ch, edge, psc, LPTIM_CCMR1_ICXF_NONE);
	delay_us(1);
	lptimer_enable_channel(lptim, ch);
	lptimer_start_counter(lptim, LPTIM_CR_CNTSTRT);

	/* Skip the first capture, which may be stale. */
	for (int i = -1; i < 2; i++) {
		if (!wait_flag(lptim, flag, 10000)) {
			lptimer_disable(lptim);
			return 0;
		}
		const uint16_t v = lptimer_get_capture(lptim, ch);

		if (i >= 0) {
			c[i] = v;
		}
	}
	lptimer_disable(lptim);
	return (uint16_t)(c[1] - c[0]);
}

static void test_capture(void)
{
	/* LPTIM1 channel 2: LSE, LSI, HSE / RTCPRE (8 -> 1 MHz), all / 8. */
	rcc_set_rtc_hse_divider(8);
	results.cap[0] = capture_period(LPTIM1, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM1_LSE,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV8);
	results.cap[1] = capture_period(LPTIM1, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM1_LSI,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV8);
	results.cap[2] = capture_period(LPTIM1, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM1_HSE_1MHZ,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV8);
	/* LPTIM2 channel 2: HSI / 1024 and HSI / 8 by 8, CSI / 128 by 4. */
	results.cap[3] = capture_period(LPTIM2, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM2_HSI_DIV1024,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV8);
	results.cap[4] = capture_period(LPTIM2, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM2_CSI_DIV128,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV4);
	results.cap[5] = capture_period(LPTIM2, LPTIM_CHANNEL2, LPTIM_CFGR2_IC2SEL_LPTIM2_HSI_DIV8,
					LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV8);

	/* Kernel clock 250 MHz. */
	const uint32_t lsi_cap = 8U * 250000000U / (results.rate_hz[2] ? results.rate_hz[2] : 1);
	bool ok = within(results.cap[0], 61035, 500);	/* 8 x 250 MHz / 32768 */
	ok &= within(results.cap[1], lsi_cap, 5000);	/* the LSI rate measured above */
	ok &= within(results.cap[2], 2000, 1000);	/* 8 x 250 MHz / 1 MHz */
	/*
	 * cap[3..5] are recorded only: HSI/1024, CSI/128 and HSI/8 give no
	 * edges on this STM32H503, to LPTIM2 or to TIM2/TIM3 (TISEL), with
	 * HSI and CSI on. Expected 32000, 32000 and 250.
	 */
	if (ok) {
		results.ok |= 1U << OK_CAPTURE;
	}

	/* LPTIM1 channel 1, both edges of MCO1 = LSE (on PA8 as well). */
	RCC_CFGR1 = (RCC_CFGR1 & ~((RCC_CFGR1_MCO1SEL_MASK << RCC_CFGR1_MCO1SEL_SHIFT) |
				   (RCC_CFGR1_MCO1PRE_MASK << RCC_CFGR1_MCO1PRE_SHIFT))) |
		    (RCC_CFGR1_MCO1SEL_LSE << RCC_CFGR1_MCO1SEL_SHIFT) |
		    (1U << RCC_CFGR1_MCO1PRE_SHIFT);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO8);
	gpio_set_af(GPIOA, GPIO_AF0, GPIO8);
	results.mco_a = capture_period(LPTIM1, LPTIM_CHANNEL1, LPTIM_CFGR2_IC1SEL_MCO,
				       LPTIM_CCMR1_CCXP_BOTH, LPTIM_CCMR1_ICXPSC_DIV1);
	results.mco_b = capture_period(LPTIM1, LPTIM_CHANNEL1, LPTIM_CFGR2_IC1SEL_MCO,
				       LPTIM_CCMR1_CCXP_RISING, LPTIM_CCMR1_ICXPSC_DIV1);
	gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO8);

	/* A half period (30-70% of 7629), and a full period. */
	if (results.mco_a > 2289 && results.mco_a < 5341 && within(results.mco_b, 7629, 1000)) {
		results.ok |= 1U << OK_MCO;
	}
}

static void test_trigger(void)
{
	static uint32_t src[4] = { 1, 2, 3, 4 }, dst[4];

	lptim_reset(LPTIM2);
	rcc_set_peripheral_clk_sel(LPTIM2, RCC_CCIPR2_LPTIMSEL_PCLK);
	lptimer_select_trigger_source(LPTIM2, LPTIM_CFGR_TRIGSEL_EXT_TRIG4);
	lptimer_enable_trigger(LPTIM2, LPTIM_CFGR_TRIGEN_RISING);
	lptimer_enable(LPTIM2);
	lptimer_set_period(LPTIM2, 999);
	lptimer_wait_write_done(LPTIM2, LPTIM_ISR_ARROK);
	lptimer_start_counter(LPTIM2, LPTIM_CR_SNGSTRT);
	delay_us(1000);
	results.trig_before = lptimer_read_counter(LPTIM2) |
			      (lptimer_get_flag(LPTIM2, LPTIM_ISR_ARRM) ? 0x10000U : 0);

	rcc_periph_clock_enable(RCC_GPDMA1);
	dma_channel_reset(GPDMA1, 0);
	dma_set_source_width(GPDMA1, 0, DMA_CxTR1_DW_WORD);
	dma_set_destination_width(GPDMA1, 0, DMA_CxTR1_DW_WORD);
	dma_enable_source_increment_mode(GPDMA1, 0);
	dma_enable_destination_increment_mode(GPDMA1, 0);
	dma_set_software_request(GPDMA1, 0);
	dma_set_source_address(GPDMA1, 0, (uintptr_t)src);
	dma_set_destination_address(GPDMA1, 0, (uintptr_t)dst);
	dma_set_number_of_data(GPDMA1, 0, sizeof(src));
	dma_enable_channel(GPDMA1, 0);

	/* 1000 counts at 250 MHz: 4 us. */
	results.trig_after = (wait_flag(LPTIM2, LPTIM_ISR_ARRM, 1000) ? 0x10000U : 0) |
			     (dst[3] == 4 ? 0x20000U : 0) |
			     (dma_get_interrupt_flag(GPDMA1, 0, DMA_TCIF) ? 0x40000U : 0);
	lptimer_disable(LPTIM2);

	if (results.trig_before == 0 && results.trig_after == 0x70000U) {
		results.ok |= 1U << OK_TRIGGER;
	}
}

static void test_countrst(void)
{
	lptim_setup(LPTIM1, RCC_CCIPR2_LPTIMSEL_PCLK, LPTIM_CFGR_PRESC_1, 0xFFFF);
	lptimer_start_counter(LPTIM1, LPTIM_CR_CNTSTRT);
	while (lptimer_read_counter(LPTIM1) < 30000) {
		continue;
	}
	results.countrst_before = lptimer_read_counter(LPTIM1);
	if (!(LPTIM_CR(LPTIM1) & LPTIM_CR_COUNTRST)) {
		LPTIM_CR(LPTIM1) |= LPTIM_CR_COUNTRST;
		while (LPTIM_CR(LPTIM1) & LPTIM_CR_COUNTRST) {
			continue;
		}
	}
	results.countrst_after = lptimer_read_counter(LPTIM1);
	lptimer_disable(LPTIM1);
	if (results.countrst_before >= 30000 && results.countrst_after < 1000) {
		results.ok |= 1U << OK_COUNTRST;
	}
}

static bool osc_start(enum rcc_osc osc)
{
	const uint32_t start = dwt_read_cycle_counter();

	if (osc == RCC_LSE && !rcc_is_osc_ready(RCC_LSE)) {
		/* This board's LSE crystal doesn't start at the reset (low) drive. */
		rcc_set_lse_drive(RCC_BDCR_LSEDRV_MEDHIGH);
	}
	rcc_osc_on(osc);
	while (!rcc_is_osc_ready(osc)) {
		if (dwt_read_cycle_counter() - start > 4000000U * cycles_per_us()) {
			return false;
		}
	}
	return true;
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_LPTIM1);
	rcc_periph_clock_enable(RCC_LPTIM2);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	pwr_disable_backup_domain_write_protect();
	osc_start(RCC_LSE);
	osc_start(RCC_LSI);
	osc_start(RCC_HSI);
	osc_start(RCC_CSI);

	test_rates();
	test_irq();
	test_pwm();
	test_capture();
	test_trigger();
	test_countrst();

	results.pass = results.ok == (1U << NOK) - 1;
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
