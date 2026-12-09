/*
 * Timer self-test for the libopencm3 STM32H5 timer support. Needs no wiring.
 *
 * 1. Clock: each timer's count rate, timed with the DWT cycle counter, for
 *    several APB prescaler and TIMPRE settings, against
 *    rcc_get_timer_clk_freq(); plus the prescaler and TIM2's 32 bits.
 * 2. Interrupts: update interrupts at 1 kHz for 100 ms on every timer,
 *    which also checks the vector table entries.
 * 3. PWM and capture: channel 1 drives 10 kHz, 30% PWM on its pin while
 *    channel 2 captures both edges of the same pin (TI1), measuring the
 *    high and low times. Pins, left unconnected: TIM1 PA8, TIM2 PA5,
 *    TIM3 PA6.
 * 4. Registers at the H5-specific offsets (CCR5, DCR) read back.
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

#define NTIM 5

static const uint32_t tims[NTIM] = { TIM1, TIM2, TIM3, TIM6, TIM7 };
static const enum rcc_periph_clken tim_clk[NTIM] = {
	RCC_TIM1, RCC_TIM2, RCC_TIM3, RCC_TIM6, RCC_TIM7
};
static const uint8_t tim_irq[NTIM] = {
	NVIC_TIM1_UP_IRQ, NVIC_TIM2_IRQ, NVIC_TIM3_IRQ, NVIC_TIM6_IRQ,
	NVIC_TIM7_IRQ
};

/* APB1 prescaler, APB2 prescaler, TIMPRE. */
static const struct {
	uint8_t ppre1, ppre2;
	bool timpre;
} clock_cases[] = {
	{ RCC_CFGR2_PPRE_NODIV, RCC_CFGR2_PPRE_NODIV, false },
	{ RCC_CFGR2_PPRE_DIV2, RCC_CFGR2_PPRE_DIV2, false },
	{ RCC_CFGR2_PPRE_DIV4, RCC_CFGR2_PPRE_DIV8, false },
	{ RCC_CFGR2_PPRE_DIV4, RCC_CFGR2_PPRE_DIV2, true },
	{ RCC_CFGR2_PPRE_DIV8, RCC_CFGR2_PPRE_DIV16, true },
};
#define NCLK (sizeof(clock_cases) / sizeof(clock_cases[0]))

static const struct {
	uint32_t tim;
	uint32_t port;
	uint16_t pin;
	uint8_t af;
} pwm_cases[] = {
	{ TIM1, GPIOA, GPIO8, GPIO_AF1 },
	{ TIM2, GPIOA, GPIO5, GPIO_AF1 },
	{ TIM3, GPIOA, GPIO6, GPIO_AF2 },
};
#define NPWM (sizeof(pwm_cases) / sizeof(pwm_cases[0]))

#define PWM_PERIOD	1000U	/* counts at 10 MHz: 10 kHz */
#define PWM_HIGH	300U

struct results {
	uint32_t expected_hz[NCLK][NTIM];	/* rcc_get_timer_clk_freq() */
	uint32_t measured_hz[NCLK][NTIM];
	uint32_t clock_ok;			/* bit per clock case */
	uint32_t psc_hz;			/* TIM2 with PSC 249: 1 MHz */
	uint32_t tim2_cnt;			/* past 16 bits */
	uint32_t irq_count[NTIM];		/* in 100 ms at 1 kHz */
	uint32_t high[NPWM], low[NPWM];		/* captured, in counts */
	uint32_t pwm_ok;			/* bit per PWM case */
	uint32_t regs_ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;
static volatile uint32_t irq_counts[NTIM];

static void count_update(unsigned i)
{
	timer_clear_flag(tims[i], TIM_SR_UIF);
	irq_counts[i]++;
}

void tim1_up_isr(void) { count_update(0); }
void tim2_isr(void) { count_update(1); }
void tim3_isr(void) { count_update(2); }
void tim6_isr(void) { count_update(3); }
void tim7_isr(void) { count_update(4); }

static void delay_cycles(uint32_t cycles)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < cycles) {
		continue;
	}
}

/* Free-run a timer at its kernel clock and time it against the CPU. */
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

static void test_clocks(void)
{
	for (unsigned c = 0; c < NCLK; c++) {
		bool ok = true;

		rcc_set_ppre1(clock_cases[c].ppre1);
		rcc_set_ppre2(clock_cases[c].ppre2);
		if (clock_cases[c].timpre) {
			RCC_CFGR1 |= RCC_CFGR1_TIMPRE;
		} else {
			RCC_CFGR1 &= ~RCC_CFGR1_TIMPRE;
		}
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
	rcc_set_ppre1(RCC_CFGR2_PPRE_NODIV);
	rcc_set_ppre2(RCC_CFGR2_PPRE_NODIV);
	RCC_CFGR1 &= ~RCC_CFGR1_TIMPRE;

	results.psc_hz = measure_rate(TIM2, 249, 5000000);	/* 20 ms */

	/* TIM2 is 32 bits: start just below 2^16 and let it carry. */
	timer_set_prescaler(TIM2, 0);
	timer_set_period(TIM2, 0xFFFFFFFF);
	timer_generate_event(TIM2, TIM_EGR_UG);
	timer_set_counter(TIM2, 0xFFF0);
	timer_enable_counter(TIM2);
	delay_cycles(1000);
	timer_disable_counter(TIM2);
	results.tim2_cnt = TIM_CNT(TIM2);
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
		results.irq_count[i] = irq_counts[i];
	}
}

static bool wait_capture(uint32_t tim, uint32_t *value)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(TIM_SR(tim) & TIM_SR_CC2IF)) {
		if (dwt_read_cycle_counter() - start > rcc_ahb_frequency / 1000) {
			return false;
		}
	}
	*value = TIM_CCR2(tim);	/* reading clears CC2IF */
	return true;
}

static void test_pwm(void)
{
	for (unsigned k = 0; k < NPWM; k++) {
		const uint32_t tim = pwm_cases[k].tim;
		const uint32_t f = rcc_get_timer_clk_freq(tim);

		gpio_mode_setup(pwm_cases[k].port, GPIO_MODE_AF, GPIO_PUPD_NONE,
				pwm_cases[k].pin);
		gpio_set_output_options(pwm_cases[k].port, GPIO_OTYPE_PP,
					GPIO_OSPEED_25MHZ, pwm_cases[k].pin);
		gpio_set_af(pwm_cases[k].port, pwm_cases[k].af, pwm_cases[k].pin);

		timer_set_prescaler(tim, f / 10000000 - 1);	/* 10 MHz */
		timer_set_period(tim, PWM_PERIOD - 1);
		timer_set_oc_mode(tim, TIM_OC1, TIM_OCM_PWM1);
		timer_set_oc_value(tim, TIM_OC1, PWM_HIGH);
		timer_enable_oc_output(tim, TIM_OC1);
		if (tim == TIM1) {
			timer_enable_break_main_output(tim);
		}

		/* Channel 2 captures both edges of channel 1's pin. */
		timer_ic_input_selection(tim, TIM_IC1, TIM_IC_SEL_IN0);
		timer_ic_set_input(tim, TIM_IC2, TIM_IC_IN_TI1);
		timer_ic_set_polarity(tim, TIM_IC2, TIM_IC_BOTH);
		timer_ic_enable(tim, TIM_IC2);

		timer_generate_event(tim, TIM_EGR_UG);
		timer_enable_counter(tim);

		/* Skip the first edges, then time 8 more. */
		uint32_t cap[9];
		bool ok = true;

		for (unsigned i = 0; i < 2 && ok; i++) {
			ok = wait_capture(tim, &cap[0]);
		}
		for (unsigned i = 0; i < 9 && ok; i++) {
			ok = wait_capture(tim, &cap[i]);
		}
		/* Which edge came first: the pin is high after a rising one. */
		bool high_first = ok;
		uint32_t hi = 0, lo = 0;

		for (unsigned i = 0; i < 8 && ok; i++) {
			uint32_t d = (cap[i + 1] + PWM_PERIOD - cap[i]) % PWM_PERIOD;

			if (i == 0) {
				high_first = d < PWM_PERIOD / 2;
			}
			if (((i & 1) == 0) == high_first) {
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
		timer_disable_oc_output(tim, TIM_OC1);
		timer_ic_disable(tim, TIM_IC2);
		gpio_mode_setup(pwm_cases[k].port, GPIO_MODE_INPUT, GPIO_PUPD_NONE,
				pwm_cases[k].pin);
	}
}

/* Registers at offsets that differ from the older timers. */
static void test_regs(void)
{
	TIM_CCR5(TIM1) = 0x1234;
	TIM_DCR(TIM1) = 0x0305;		/* DBL 3, DBA 5 */
	TIM_TISEL(TIM2) = 0;
	results.regs_ok = (TIM_CCR5(TIM1) & 0xFFFF) == 0x1234 &&
			  TIM_DCR(TIM1) == 0x0305;
	TIM_CCR5(TIM1) = 0;
	TIM_DCR(TIM1) = 0;
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOC);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	for (unsigned i = 0; i < NTIM; i++) {
		rcc_periph_clock_enable(tim_clk[i]);
	}

	test_clocks();
	test_irqs();
	test_pwm();
	test_regs();

	bool irq_ok = true;

	for (unsigned i = 0; i < NTIM; i++) {
		irq_ok = irq_ok && results.irq_count[i] >= 99 &&
			 results.irq_count[i] <= 101;
	}
	results.pass = results.clock_ok == (1U << NCLK) - 1 &&
		       close(results.psc_hz, 1000000, 2000) &&
		       results.tim2_cnt > 0xFFFF &&
		       irq_ok && results.pwm_ok == (1U << NPWM) - 1 &&
		       results.regs_ok;
	results.done = 1;

	gpio_set(LED_PORT, LED_PIN);
	for (;;) {
		if (!results.pass) {
			delay_cycles(rcc_ahb_frequency / 20);
			gpio_toggle(LED_PORT, LED_PIN);
		}
	}
}
