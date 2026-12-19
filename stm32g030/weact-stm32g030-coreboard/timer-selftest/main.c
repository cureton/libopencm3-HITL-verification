/*
 * Timer self-test for the libopencm3 STM32G0 timer support on the
 * STM32G030: TIM1 (advanced), TIM3 (general purpose, 4 channels), TIM14
 * (1 channel), TIM16 and TIM17 (1 channel, with complementary output and
 * break). Needs no wiring. The F103 test's checks, on the G0's timers:
 *
 * 1. Clock: each timer's count rate, timed against the core's cycle count,
 *    for several APB prescaler settings, against rcc_get_timer_clk_freq()
 *    (the timer clock is PCLK, or 2x PCLK when the APB prescaler isn't 1);
 *    plus the prescaler. rcc_set_ppre() doesn't update rcc_apb1_frequency,
 *    so the test sets it, as an application has to.
 *    TIM16 and TIM17 are checked against SYSCLK instead: silicon erratum
 *    "TIM16 and TIM17 are unduly clocked by SYSCLK" (ES0486 2.6.5), seen
 *    here with APB /4 and /16 (TIM16/17 at 64 MHz, TIM3/14 at 32 and
 *    8 MHz). rcc_get_timer_clk_freq() doesn't know of it, so expected_hz
 *    shows its (wrong) 2x PCLK for them and erratum_seen marks the cases.
 * 2. Interrupts: update interrupts at 1 kHz for 100 ms on all 5 timers
 *    (TIM1's on its shared BRK_UP_TRG_COM vector, TIM3's on TIM34).
 * 3. PWM: 8 kHz, 30% on each timer's channel 1 pin.
 *    - TIM1 (PA8) and TIM3 (PA6): channel 2 captures the same pin (TI1),
 *      measuring high and low times in counts, polarity flipped after
 *      each capture as in the F1 test.
 *    - TIM14 (PA7), TIM16 (PA6) and TIM17 (PA7) have one channel, so the
 *      CPU samples the counter and the pin (GPIO IDR, which still reads
 *      the pin in alternate function mode) together instead: high exactly
 *      while CNT < CCR1. (Timing the edges with a polling loop wasn't
 *      precise enough: on the M0+ it wandered by 200 cycles.)
 *    The pins are left unconnected. PA8 shares its TSSOP20 pad with
 *    PB0-PB2 and PA9, which stay in their reset (analog) mode.
 *
 * Timing uses app-test-lib/cycles.h (the M0+ has no DWT cycle counter).
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"
#include "cycles.h"

#define NTIM 5

static const uint32_t tims[NTIM] = { TIM1, TIM3, TIM14, TIM16, TIM17 };
static const enum rcc_periph_clken tim_clk[NTIM] = {
	RCC_TIM1, RCC_TIM3, RCC_TIM14, RCC_TIM16, RCC_TIM17
};
static const uint8_t tim_irq[NTIM] = {
	NVIC_TIM1_BRK_UP_TRG_COM_IRQ, NVIC_TIM34_IRQ, NVIC_TIM14_IRQ,
	NVIC_TIM16_FDCAN_IT0_IRQ, NVIC_TIM17_FDCAN_IT1_IRQ
};

/* APB prescalers (one APB on the G0). */
static const uint8_t clock_cases[] = {
	RCC_CFGR_PPRE_NODIV, RCC_CFGR_PPRE_DIV2, RCC_CFGR_PPRE_DIV4,
	RCC_CFGR_PPRE_DIV16,
};
#define NCLK (sizeof(clock_cases) / sizeof(clock_cases[0]))

static const struct {
	uint32_t tim;
	uint16_t pin;		/* on GPIOA */
	uint8_t af;
	bool capture;		/* channel 2 captures; else the CPU times it */
} pwm_cases[] = {
	{ TIM1, GPIO8, GPIO_AF2, true },
	{ TIM3, GPIO6, GPIO_AF1, true },
	{ TIM14, GPIO7, GPIO_AF4, false },
	{ TIM16, GPIO6, GPIO_AF5, false },
	{ TIM17, GPIO7, GPIO_AF5, false },
};
#define NPWM (sizeof(pwm_cases) / sizeof(pwm_cases[0]))

#define PWM_PERIOD	1000U	/* counts at 8 MHz: 8 kHz */
#define PWM_HIGH	300U

struct results {
	uint32_t expected_hz[NCLK][NTIM];	/* rcc_get_timer_clk_freq() */
	uint32_t measured_hz[NCLK][NTIM];
	uint32_t clock_ok;			/* bit per clock case */
	uint32_t erratum_seen;			/* bit per clock case: TIM16/17
						 * on SYSCLK, not libopencm3's
						 * 2x PCLK */
	uint32_t psc_hz;			/* TIM3 with PSC: 1 MHz */
	uint32_t irq_count[NTIM];		/* in 100 ms at 1 kHz */
	uint32_t high[NPWM], low[NPWM];		/* captured, in counts at 8 MHz;
						 * sampled: last CNT high, first low */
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

void tim1_brk_up_trg_com_isr(void) { count_update(0); }
void tim34_isr(void) { count_update(1); }
void tim14_isr(void) { count_update(2); }
void tim16_fdcan_it0_isr(void) { count_update(3); }
void tim17_fdcan_it1_isr(void) { count_update(4); }

static void delay_cycles(uint32_t cycles)
{
	const uint32_t start = cycles_now();

	while (cycles_now() - start < cycles) {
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
	const uint32_t t0 = cycles_now();
	delay_cycles(window);
	const uint32_t c1 = TIM_CNT(tim);
	const uint32_t t1 = cycles_now();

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

static void set_apb(uint8_t ppre)
{
	rcc_set_ppre(ppre);
	rcc_apb1_frequency = rcc_ahb_frequency / ppre_div(ppre);
}

static void test_clocks(void)
{
	const uint8_t ppre = (RCC_CFGR >> RCC_CFGR_PPRE_SHIFT) & RCC_CFGR_PPRE_MASK;

	for (unsigned c = 0; c < NCLK; c++) {
		bool ok = true;

		set_apb(clock_cases[c]);
		for (unsigned i = 0; i < NTIM; i++) {
			const uint32_t lib = rcc_get_timer_clk_freq(tims[i]);
			/* Erratum: TIM16/17 run from SYSCLK (= HCLK here) */
			const uint32_t want = tims[i] == TIM16 || tims[i] == TIM17
					      ? rcc_ahb_frequency : lib;
			const uint32_t got = measure_rate(tims[i], 0, 50000);

			results.expected_hz[c][i] = lib;
			results.measured_hz[c][i] = got;
			ok = ok && close(got, want, 2000);
			if (lib != want && close(got, want, 2000)) {
				results.erratum_seen |= 1U << c;
			}
		}
		if (ok) {
			results.clock_ok |= 1U << c;
		}
	}
	set_apb(ppre);

	results.psc_hz = measure_rate(TIM3, rcc_get_timer_clk_freq(TIM3) / 1000000 - 1,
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

static bool wait_capture(uint32_t tim, uint32_t *value)
{
	const uint32_t start = cycles_now();

	while (!(TIM_SR(tim) & TIM_SR_CC2IF)) {
		if (cycles_now() - start > rcc_ahb_frequency / 1000) {
			return false;
		}
	}
	*value = TIM_CCR2(tim);	/* reading clears the flag */
	return true;
}

/* Channel 2 captures channel 1's pin: 8 edges' worth of high and low. */
static bool capture_pwm(uint32_t tim, uint32_t *hi, uint32_t *lo)
{
	timer_ic_set_input(tim, TIM_IC2, TIM_IC_IN_TI1);
	timer_ic_set_polarity(tim, TIM_IC2, TIM_IC_RISING);
	timer_ic_enable(tim, TIM_IC2);

	/*
	 * Skip the first rising edge, then capture 9 edges starting with a
	 * rising one, flipping the polarity after each.
	 */
	uint32_t cap[9];
	bool ok = wait_capture(tim, &cap[0]);

	for (unsigned i = 0; i < 9 && ok; i++) {
		if (i) {
			timer_ic_set_polarity(tim, TIM_IC2, (i & 1) ? TIM_IC_FALLING
								    : TIM_IC_RISING);
		}
		ok = wait_capture(tim, &cap[i]);
	}
	for (unsigned i = 0; i < 8 && ok; i++) {
		const uint32_t d = (cap[i + 1] + PWM_PERIOD - cap[i]) % PWM_PERIOD;

		if ((i & 1) == 0) {	/* rising to falling */
			*hi = d;
			ok = ok && d >= PWM_HIGH - 2 && d <= PWM_HIGH + 2;
		} else {
			*lo = d;
			ok = ok && d >= PWM_PERIOD - PWM_HIGH - 2 &&
			     d <= PWM_PERIOD - PWM_HIGH + 2;
		}
	}
	timer_ic_disable(tim, TIM_IC2);
	return ok;
}

/*
 * Sample the counter and the pin together: the pin must be high exactly
 * while CNT < CCR1. Reading CNT, IDR and CNT again takes a few CPU cycles,
 * under one count at 8 MHz; a sample whose two CNT reads differ, or that
 * falls within 2 counts of an edge, isn't checked. *hi and *lo are the
 * highest CNT seen high and the lowest seen low: 299 and 300 for 30%.
 */
static bool sample_pwm(uint32_t tim, uint16_t pin, uint32_t *hi, uint32_t *lo)
{
	uint32_t n_high = 0, n_low = 0, bad = 0, max_high = 0, min_low = 0xFFFF;

	for (unsigned i = 0; i < 20000; i++) {
		const uint32_t c0 = TIM_CNT(tim);
		const bool level = GPIOA_IDR & pin;
		const uint32_t c1 = TIM_CNT(tim);

		if (c0 != c1) {
			continue;
		}
		if (level) {
			n_high++;
			max_high = c0 > max_high ? c0 : max_high;
		} else {
			n_low++;
			min_low = c0 < min_low ? c0 : min_low;
		}
		const bool near = (c0 >= PWM_HIGH - 2 && c0 <= PWM_HIGH + 2) ||
				  c0 <= 2 || c0 >= PWM_PERIOD - 3;

		if (!near && level != (c0 < PWM_HIGH)) {
			bad++;
		}
	}
	*hi = max_high;
	*lo = min_low;
	/* About 30% of the samples high */
	return bad == 0 && n_high * 10 > (n_high + n_low) * 2 &&
	       n_high * 10 < (n_high + n_low) * 4 &&
	       max_high >= PWM_HIGH - 3 && max_high < PWM_HIGH &&
	       min_low >= PWM_HIGH && min_low <= PWM_HIGH + 3;
}

static void test_pwm(void)
{
	for (unsigned k = 0; k < NPWM; k++) {
		const uint32_t tim = pwm_cases[k].tim;
		const uint16_t pin = pwm_cases[k].pin;
		const uint32_t f = rcc_get_timer_clk_freq(tim);

		rcc_periph_reset_pulse(tim == TIM1 ? RST_TIM1 : tim == TIM3 ? RST_TIM3 :
				       tim == TIM14 ? RST_TIM14 : tim == TIM16 ? RST_TIM16 :
				       RST_TIM17);
		gpio_set_af(GPIOA, pwm_cases[k].af, pin);
		gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, pin);

		timer_set_prescaler(tim, f / 8000000 - 1);	/* 8 MHz */
		timer_set_period(tim, PWM_PERIOD - 1);
		timer_set_oc_mode(tim, TIM_OC1, TIM_OCM_PWM1);
		timer_set_oc_value(tim, TIM_OC1, PWM_HIGH);
		timer_enable_oc_output(tim, TIM_OC1);
		if (tim == TIM1 || tim == TIM16 || tim == TIM17) {
			timer_enable_break_main_output(tim);
		}
		timer_generate_event(tim, TIM_EGR_UG);
		timer_enable_counter(tim);

		uint32_t hi = 0, lo = 0;
		const bool ok = pwm_cases[k].capture ? capture_pwm(tim, &hi, &lo)
						     : sample_pwm(tim, pin, &hi, &lo);

		results.high[k] = hi;
		results.low[k] = lo;
		if (ok) {
			results.pwm_ok |= 1U << k;
		}

		timer_disable_counter(tim);
		timer_disable_oc_output(tim, TIM_OC1);
		gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, pin);
	}
}

int main(void)
{
	board_clock_setup();
	cycles_enable();

	rcc_periph_clock_enable(RCC_GPIOA);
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
