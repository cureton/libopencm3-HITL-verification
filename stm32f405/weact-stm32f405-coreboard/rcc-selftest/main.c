/*
 * RCC self-test for the libopencm3 STM32F4 clock setup on the STM32F405.
 * Needs no wiring.
 *
 * Runs the entries of rcc_hse_8mhz_3v3[] (this board's 8 MHz HSE crystal,
 * started by rcc_clock_setup_pll() itself) and rcc_hsi_configs[] up to the
 * F405's 168 MHz through rcc_clock_setup_pll(): 84, 96 and 168 MHz. The
 * 180 MHz entries are skipped: out of spec for the F405, and
 * rcc_clock_setup_pll() would hang in pwr_enable_overdrive() waiting for
 * an ODRDY bit this chip doesn't have. For each:
 *  - The core clock, measured against the 32.768 kHz LSE crystal: TIM5
 *    channel 4 captures LSE edges (TIM5_OR TI4_RMP = LSE) and the DWT cycle
 *    counter is read at the first and the 1025th edge (31.25 ms). Within
 *    300 ppm from the HSE; within 4% from the HSI, an RC oscillator (this
 *    part's runs about 2% fast).
 *  - The 48 MHz clock the PLL gives (VCO / PLLQ, from RCC_PLLCFGR): 48 MHz
 *    for USB.
 *  - Over-drive: the F405 has none; PWR_CSR ODRDY/ODSWRDY (reserved here)
 *    must read 0 after every setup.
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NCFG	(2 * RCC_CLOCK_3V3_END)

struct results {
	uint32_t want_hz[NCFG];		/* ahb_frequency of the entry */
	uint32_t hclk_hz[NCFG];		/* measured */
	uint32_t usb_hz[NCFG];		/* from PLLCFGR */
	uint32_t overdrive[NCFG];	/* ODRDY | ODSWRDY << 1 */
	uint32_t clk_ok;		/* bit per entry: HSE 300 ppm, HSI 4% */
	uint32_t usb_ok;		/* bit per entry: 48 MHz (<= 48 above 168 MHz) */
	uint32_t od_ok;			/* bit per entry: over-drive on iff > 168 MHz */
	uint32_t lse_ok;
	uint32_t skipped;		/* bit per entry: above 168 MHz, not run */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static bool lse_start(void)
{
	rcc_periph_clock_enable(RCC_PWR);
	pwr_disable_backup_domain_write_protect();
	rcc_osc_on(RCC_LSE);
	const uint32_t start = dwt_read_cycle_counter();

	while (!rcc_is_osc_ready(RCC_LSE)) {
		if (dwt_read_cycle_counter() - start > 16000000U * 4) {	/* ~4 s at 16 MHz */
			return false;
		}
	}
	return true;
}

/* Wait for the next LSE rising edge captured on TIM5 CH4; false on timeout. */
static bool lse_edge(void)
{
	const uint32_t start = dwt_read_cycle_counter();

	(void)TIM_CCR4(TIM5);		/* clear CC4IF */
	while (!(TIM_SR(TIM5) & TIM_SR_CC4IF)) {
		if (dwt_read_cycle_counter() - start > rcc_ahb_frequency / 1000) {
			return false;
		}
	}
	return true;
}

/* Core clock in Hz over 1024 LSE periods; 0 on failure. */
static uint32_t measure_hclk(void)
{
	rcc_periph_reset_pulse(RST_TIM5);
	TIM5_OR = TIM5_OR_TI4_RMP_LSE;
	timer_ic_set_input(TIM5, TIM_IC4, TIM_IC_IN_TI4);
	timer_ic_enable(TIM5, TIM_IC4);
	timer_set_period(TIM5, 0xFFFFFFFF);
	timer_enable_counter(TIM5);

	if (!lse_edge()) {
		return 0;
	}
	const uint32_t t0 = dwt_read_cycle_counter();

	for (unsigned i = 0; i < 1024; i++) {
		if (!lse_edge()) {
			return 0;
		}
	}
	const uint32_t t1 = dwt_read_cycle_counter();

	timer_disable_counter(TIM5);
	return (uint32_t)((uint64_t)(t1 - t0) * 32768U / 1024U);
}

static uint32_t usb_clock(void)
{
	const uint32_t cfg = RCC_PLLCFGR;
	const uint32_t m = cfg & 0x3F;
	const uint32_t n = (cfg >> 6) & 0x1FF;
	const uint32_t q = (cfg >> 24) & 0xF;
	const uint32_t src = (cfg & RCC_PLLCFGR_PLLSRC) ? 8000000U : 16000000U;

	return m && q ? (uint32_t)((uint64_t)src / m * n / q) : 0;
}

int main(void)
{
	dwt_enable_cycle_counter();
	rcc_periph_clock_enable(RCC_GPIOB);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	results.lse_ok = lse_start();
	rcc_periph_clock_enable(RCC_TIM5);

	for (unsigned i = 0; i < NCFG; i++) {
		const struct rcc_clock_scale *c = i < RCC_CLOCK_3V3_END ?
			&rcc_hse_8mhz_3v3[i] : &rcc_hsi_configs[i - RCC_CLOCK_3V3_END];

		if (c->ahb_frequency > 168000000U) {
			/* Out of spec for the F405 (see above): counted as passed */
			results.skipped |= 1U << i;
			results.clk_ok |= 1U << i;
			results.usb_ok |= 1U << i;
			results.od_ok |= 1U << i;
			continue;
		}
		rcc_clock_setup_pll(c);
		results.want_hz[i] = c->ahb_frequency;
		results.hclk_hz[i] = measure_hclk();
		results.usb_hz[i] = usb_clock();
		results.overdrive[i] = (PWR_CSR & PWR_CSR_ODRDY ? 1U : 0U) |
				       (PWR_CSR & PWR_CSR_ODSWRDY ? 2U : 0U);

		const uint32_t d = results.hclk_hz[i] > c->ahb_frequency ?
				   results.hclk_hz[i] - c->ahb_frequency :
				   c->ahb_frequency - results.hclk_hz[i];

		const uint32_t tol_ppm = i < RCC_CLOCK_3V3_END ? 300U : 40000U;

		if ((uint64_t)d * 1000000U <= (uint64_t)c->ahb_frequency * tol_ppm) {
			results.clk_ok |= 1U << i;
		}
		if (c->ahb_frequency <= 168000000U ?
		    results.usb_hz[i] == 48000000U : results.usb_hz[i] <= 48000000U) {
			results.usb_ok |= 1U << i;
		}
		if (results.overdrive[i] == (c->ahb_frequency > 168000000U ? 3U : 0U)) {
			results.od_ok |= 1U << i;
		}
	}
	board_clock_setup();

	const uint32_t all = (1U << NCFG) - 1;

	results.pass = results.lse_ok && results.clk_ok == all &&
		       results.usb_ok == all && results.od_ok == all;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (dwt_read_cycle_counter() - start < rcc_ahb_frequency / 20) {
				continue;
			}
			led_toggle();
		}
	}
}
