/*
 * Timer self-test for the libopencm3 STM32F1 timer support on the
 * STM32F103. Needs no wiring.
 *
 * 1. Clock: each timer's count rate, timed with the DWT cycle counter, for
 *    several APB prescaler settings, against rcc_get_timer_clk_freq() (the
 *    timer clock is PCLK, or 2x PCLK when the APB prescaler isn't 1); plus
 *    the prescaler. rcc_set_ppre1/2() don't update rcc_apb1/2_frequency, so
 *    the test sets them, as an application has to.
 * 2. Interrupts: update interrupts at 1 kHz for 100 ms on TIM1-4.
 * 3. PWM and capture: channel 1 drives 8 kHz, 30% PWM on its pin while
 *    channel 2 captures the same pin (TI1), measuring the high and low
 *    times. The F1 can't capture both edges at once (no CCxNP), so the
 *    polarity flips after each capture. TIM2 uses channel 3 (PA2) captured on channel 4
 *    (TI3) instead, as its channel 1 pin, PA0, is KEY. Pins, left
 *    unconnected: TIM1 PA8, TIM2 PA2, TIM3 PA6, TIM4 PB6 (PA6 and PB6 carry
 *    the SPI/I2C jumpers, whose other ends stay inputs here).
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NTIM 4

static const uint32_t tims[NTIM] = { TIM1, TIM2, TIM3, TIM4 };
static const enum rcc_periph_clken tim_clk[NTIM] = {
	RCC_TIM1, RCC_TIM2, RCC_TIM3, RCC_TIM4
};
static const uint8_t tim_irq[NTIM] = {
	NVIC_TIM1_UP_IRQ, NVIC_TIM2_IRQ, NVIC_TIM3_IRQ, NVIC_TIM4_IRQ
};

/* APB1 and APB2 prescalers. At 72 MHz APB1 must be divided (36 MHz max). */
static const struct {
	uint8_t ppre1, ppre2;
} clock_cases[] = {
	{ RCC_CFGR_PPRE_DIV2, RCC_CFGR_PPRE_NODIV },
	{ RCC_CFGR_PPRE_DIV2, RCC_CFGR_PPRE_DIV2 },
	{ RCC_CFGR_PPRE_DIV4, RCC_CFGR_PPRE_DIV8 },
	{ RCC_CFGR_PPRE_DIV16, RCC_CFGR_PPRE_DIV4 },
};
#define NCLK (sizeof(clock_cases) / sizeof(clock_cases[0]))

static const struct {
	uint32_t tim;
	uint32_t port;
	uint16_t pin;
	bool ch3;	/* PWM on channel 3, captured on channel 4 */
} pwm_cases[] = {
	{ TIM1, GPIOA, GPIO8, false },
	{ TIM2, GPIOA, GPIO2, true },
	{ TIM3, GPIOA, GPIO6, false },
	{ TIM4, GPIOB, GPIO6, false },
};
#define NPWM (sizeof(pwm_cases) / sizeof(pwm_cases[0]))

#define PWM_PERIOD	1000U	/* counts at 8 MHz: 8 kHz */
#define PWM_HIGH	300U

struct results {
	uint32_t expected_hz[NCLK][NTIM];	/* rcc_get_timer_clk_freq() */
	uint32_t measured_hz[NCLK][NTIM];
	uint32_t clock_ok;			/* bit per clock case */
	uint32_t psc_hz;			/* TIM2 with PSC: 1 MHz */
	uint32_t irq_count[NTIM];		/* in 100 ms at 1 kHz */
	uint32_t high[NPWM], low[NPWM];		/* captured, in counts */
	uint32_t pwm_ok;			/* bit per PWM case */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;
static volatile uint32_t irq_counts[NTIM];

static void count_update(unsigned i)
{
	if (TIM_SR(tims[i]) & TIM_SR_UIF) {
		timer_clear_flag(tims[i], TIM_SR_UIF);
		irq_counts[i]++;
	}
}

void tim1_up_isr(void) { count_update(0); }
void tim2_isr(void) { count_update(1); }
void tim3_isr(void) { count_update(2); }
void tim4_isr(void) { count_update(3); }

static void delay_cycles(uint32_t cycles)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < cycles) {
		continue;
	}
}

/* Free-run a timer and time it against the CPU. */
/* window: CPU cycles, short enough to stay under 16 bits of counts. */
static uint32_t measure_rate(uint32_t tim, uint32_t psc, uint32_t window)
{
	timer_set_prescaler(tim, psc);
	timer_set_period(tim, 0xFFFF);
	timer_generate_event(tim, TIM_EGR_UG);	/* load PSC */
	timer_enable_counter(tim);

	const uint32_t c0 = TIM_CNT(tim);
	const uint32_t t0 = dwt_read_cycle_counter();
	delay_cycles(window);
	const uint32_t c1 = TIM_CNT(tim);
	const uint32_t t1 = dwt_read_cycle_counter();

	timer_disable_counter(tim);
	return (uint32_t)((uint64_t)((c1 - c0) & 0xFFFF) * rcc_ahb_frequency /
			  (t1 - t0));
}

static bool close(uint32_t a, uint32_t b, uint32_t tol_ppm)
{
	const uint32_t d = a > b ? a - b : b - a;

	return (uint64_t)d * 1000000U <= (uint64_t)b * tol_ppm;
}

static uint32_t ppre_div(uint8_t ppre)
{
	return ppre < RCC_CFGR_PPRE_DIV2 ? 1 : 2U << (ppre - RCC_CFGR_PPRE_DIV2);
}

static void set_apb(uint8_t ppre1, uint8_t ppre2)
{
	rcc_set_ppre1(ppre1);
	rcc_set_ppre2(ppre2);
	rcc_apb1_frequency = rcc_ahb_frequency / ppre_div(ppre1);
	rcc_apb2_frequency = rcc_ahb_frequency / ppre_div(ppre2);
}

static void test_clocks(void)
{
	const uint32_t ppre1 = (RCC_CFGR >> RCC_CFGR_PPRE1_SHIFT) & RCC_CFGR_PPRE1_MASK;
	const uint32_t ppre2 = (RCC_CFGR >> RCC_CFGR_PPRE2_SHIFT) & RCC_CFGR_PPRE2_MASK;

	for (unsigned c = 0; c < NCLK; c++) {
		bool ok = true;

		set_apb(clock_cases[c].ppre1, clock_cases[c].ppre2);
		for (unsigned i = 0; i < NTIM; i++) {
			const uint32_t want = rcc_get_timer_clk_freq(tims[i]);
			const uint32_t got = measure_rate(tims[i], 0, 50000);

			results.expected_hz[c][i] = want;
			results.measured_hz[c][i] = got;
			ok = ok && close(got, want, 2000);
		}
		if (ok) {
			results.clock_ok |= 1U << c;
		}
	}
	set_apb(ppre1, ppre2);

	results.psc_hz = measure_rate(TIM2, rcc_get_timer_clk_freq(TIM2) / 1000000 - 1,
				      rcc_ahb_frequency / 50);	/* 20 ms */
}

static void test_irqs(void)
{
	for (unsigned i = 0; i < NTIM; i++) {
		const uint32_t f = rcc_get_timer_clk_freq(tims[i]);

		timer_set_prescaler(tims[i], f / 1000000 - 1);	/* 1 MHz */
		timer_set_period(tims[i], 999);			/* 1 kHz */
		timer_generate_event(tims[i], TIM_EGR_UG);
		timer_clear_flag(tims[i], TIM_SR_UIF);
		timer_enable_irq(tims[i], TIM_DIER_UIE);
		nvic_enable_irq(tim_irq[i]);
	}
	for (unsigned i = 0; i < NTIM; i++) {
		timer_enable_counter(tims[i]);
	}
	delay_cycles(rcc_ahb_frequency / 10);	/* 100 ms */
	for (unsigned i = 0; i < NTIM; i++) {
		timer_disable_counter(tims[i]);
		timer_disable_irq(tims[i], TIM_DIER_UIE);
		nvic_disable_irq(tim_irq[i]);
	}
	for (unsigned i = 0; i < NTIM; i++) {
		results.irq_count[i] = irq_counts[i];
	}
}

static bool wait_capture(uint32_t tim, bool ch4, uint32_t *value)
{
	const uint32_t start = dwt_read_cycle_counter();
	const uint32_t flag = ch4 ? TIM_SR_CC4IF : TIM_SR_CC2IF;

	while (!(TIM_SR(tim) & flag)) {
		if (dwt_read_cycle_counter() - start > rcc_ahb_frequency / 1000) {
			return false;
		}
	}
	*value = ch4 ? TIM_CCR4(tim) : TIM_CCR2(tim);	/* reading clears the flag */
	return true;
}

static void test_pwm(void)
{
	for (unsigned k = 0; k < NPWM; k++) {
		const uint32_t tim = pwm_cases[k].tim;
		const uint32_t f = rcc_get_timer_clk_freq(tim);
		const bool ch3 = pwm_cases[k].ch3;
		const enum tim_oc_id oc = ch3 ? TIM_OC3 : TIM_OC1;
		const enum tim_ic_id ic = ch3 ? TIM_IC4 : TIM_IC2;

		/* F1: the timer input sees the pin in any mode. */
		gpio_set_mode(pwm_cases[k].port, GPIO_MODE_OUTPUT_10_MHZ,
			      GPIO_CNF_OUTPUT_ALTFN_PUSHPULL, pwm_cases[k].pin);

		timer_set_prescaler(tim, f / 8000000 - 1);	/* 8 MHz */
		timer_set_period(tim, PWM_PERIOD - 1);
		timer_set_oc_mode(tim, oc, TIM_OCM_PWM1);
		timer_set_oc_value(tim, oc, PWM_HIGH);
		timer_enable_oc_output(tim, oc);
		if (tim == TIM1) {
			timer_enable_break_main_output(tim);
		}

		/* Channel 2 (4) captures channel 1's (3's) pin. */
		timer_ic_set_input(tim, ic, ch3 ? TIM_IC_IN_TI3 : TIM_IC_IN_TI1);
		timer_ic_set_polarity(tim, ic, TIM_IC_RISING);
		timer_ic_enable(tim, ic);

		timer_generate_event(tim, TIM_EGR_UG);
		timer_enable_counter(tim);

		/*
		 * Skip the first rising edge, then capture 9 edges starting
		 * with a rising one, flipping the polarity after each.
		 */
		uint32_t cap[9];
		bool ok = wait_capture(tim, ch3, &cap[0]);

		for (unsigned i = 0; i < 9 && ok; i++) {
			if (i) {
				timer_ic_set_polarity(tim, ic, (i & 1) ? TIM_IC_FALLING
								       : TIM_IC_RISING);
			}
			ok = wait_capture(tim, ch3, &cap[i]);
		}
		uint32_t hi = 0, lo = 0;

		for (unsigned i = 0; i < 8 && ok; i++) {
			uint32_t d = (cap[i + 1] + PWM_PERIOD - cap[i]) % PWM_PERIOD;

			if ((i & 1) == 0) {	/* rising to falling */
				hi = d;
				ok = ok && d >= PWM_HIGH - 2 && d <= PWM_HIGH + 2;
			} else {
				lo = d;
				ok = ok && d >= PWM_PERIOD - PWM_HIGH - 2 &&
				     d <= PWM_PERIOD - PWM_HIGH + 2;
			}
		}
		results.high[k] = hi;
		results.low[k] = lo;
		if (ok) {
			results.pwm_ok |= 1U << k;
		}

		timer_disable_counter(tim);
		timer_disable_oc_output(tim, oc);
		timer_ic_disable(tim, ic);
		gpio_set_mode(pwm_cases[k].port, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT,
			      pwm_cases[k].pin);
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_AFIO);
	led_off();
	led_setup();
	for (unsigned i = 0; i < NTIM; i++) {
		rcc_periph_clock_enable(tim_clk[i]);
	}

	test_clocks();
	test_irqs();
	test_pwm();

	bool irq_ok = true;

	for (unsigned i = 0; i < NTIM; i++) {
		irq_ok = irq_ok && results.irq_count[i] >= 99 &&
			 results.irq_count[i] <= 101;
	}
	results.pass = results.clock_ok == (1U << NCLK) - 1 &&
		       close(results.psc_hz, 1000000, 2000) &&
		       irq_ok && results.pwm_ok == (1U << NPWM) - 1;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			delay_cycles(rcc_ahb_frequency / 20);
			led_toggle();
		}
	}
}
