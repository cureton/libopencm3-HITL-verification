/*
 * USART self-test for the libopencm3 STM32H5 USART support.
 *
 * Needs no wiring: each U(S)ART runs in single-wire half-duplex mode, where
 * the receiver listens to the TX pin, so every byte sent comes straight back.
 * For each case it checks the echoed bytes and receive error flags, and
 * times a burst of back-to-back frames with the DWT cycle counter to
 * measure the real baud rate.
 *
 * Pins (TX only, left unconnected): USART1 PA9, USART2 PA2, USART3 PB10,
 * LPUART1 PA3.
 *
 * Results are left in `results[]` for the debugger; the LED stays on when
 * every case passes and flashes quickly when any fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/usart.h>
#include "board.h"

struct test_case {
	uint32_t usart;
	enum rcc_periph_clken clken;
	uint32_t port;
	uint16_t pin;
	uint8_t af;
	uint8_t clksel;
	uint32_t baud;
	uint32_t parity;
	uint32_t stopbits;
	bool fifo;
};

struct result {
	uint32_t kernel_hz;	/* rcc_get_usart_clk_freq() */
	uint32_t get_baud;	/* usart_get_baudrate() */
	uint32_t measured_baud;	/* from the DWT burst timing */
	uint32_t echo_ok;	/* bytes echoed correctly */
	uint32_t echo_bad;	/* wrong byte, timeout or error flag */
	uint32_t pass;
	uint32_t fail_info;	/* first bad byte: isr[31:16] got[15:8] want[7:0] */
};

#define ECHO_BYTES	256U
#define BURST_BYTES	16U
#define FIFO_BYTES	8U

static const struct test_case cases[] = {
	{ USART1, RCC_USART1, GPIOA, GPIO9, GPIO_AF7, RCC_CCIPR_USARTSEL_PCLK,
	  115200, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ USART1, RCC_USART1, GPIOA, GPIO9, GPIO_AF7, RCC_CCIPR_USARTSEL_PCLK,
	  3000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ USART1, RCC_USART1, GPIOA, GPIO9, GPIO_AF7, RCC_CCIPR_USARTSEL_PCLK,
	  115200, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ USART2, RCC_USART2, GPIOA, GPIO2, GPIO_AF7, RCC_CCIPR_USARTSEL_PCLK,
	  115200, USART_PARITY_EVEN, USART_STOPBITS_1, false },
	{ USART2, RCC_USART2, GPIOA, GPIO2, GPIO_AF7, RCC_CCIPR_USARTSEL_PLL2Q,
	  1000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ USART3, RCC_USART3, GPIOB, GPIO10, GPIO_AF7, RCC_CCIPR_USARTSEL_HSI,
	  921600, USART_PARITY_NONE, USART_STOPBITS_2, false },
	{ USART3, RCC_USART3, GPIOB, GPIO10, GPIO_AF7, RCC_CCIPR_USARTSEL_CSI,
	  9600, USART_PARITY_ODD, USART_STOPBITS_1, false },
	{ LPUART1, RCC_LPUART1, GPIOA, GPIO3, GPIO_AF3, RCC_CCIPR_USARTSEL_PCLK,
	  115200, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ LPUART1, RCC_LPUART1, GPIOA, GPIO3, GPIO_AF3, RCC_CCIPR_USARTSEL_LSE,
	  9600, USART_PARITY_NONE, USART_STOPBITS_1, false },
};

#define NCASES (sizeof(cases) / sizeof(cases[0]))

volatile struct result results[NCASES];
volatile uint32_t cases_passed;
volatile uint32_t tests_done;

/* The 250 MHz setup plus PLL2 Q at 50 MHz as a U(S)ART kernel clock. */
static struct rcc_clock_config clock_config(void)
{
	struct rcc_clock_config c = rcc_hse_8mhz_250mhz;

	c.pll2 = (struct rcc_pll) {
		.pll_source = RCC_PLLCFGR_PLLSRC_HSE,
		.divm = 2, .divn = 50, .divq = 4,	/* 8/2*50/4 = 50 MHz */
	};
	return c;
}

static uint32_t cycles_per_bit(uint32_t baud)
{
	return rcc_ahb_frequency / baud + 1U;
}

static bool wait_flag(uint32_t usart, uint32_t flag, uint32_t timeout)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(USART_ISR(usart) & flag)) {
		if (dwt_read_cycle_counter() - start > timeout) {
			return false;
		}
	}
	return true;
}

static void drain_rx(uint32_t usart)
{
	while (USART_ISR(usart) & USART_ISR_RXNE) {
		(void)USART_RDR(usart);
	}
	USART_ICR(usart) = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_PECF |
			   USART_ICR_NCF;
}

static void run_case(const struct test_case *t, volatile struct result *r)
{
	const uint32_t bits = 1U + 8U + (t->parity != USART_PARITY_NONE) +
			      (t->stopbits == USART_STOPBITS_2 ? 2U : 1U);
	const uint32_t frame = cycles_per_bit(t->baud) * bits;

	rcc_periph_clock_enable(t->clken);
	rcc_periph_reset_pulse(t->clken == RCC_USART1 ? RST_USART1 :
			       t->clken == RCC_USART2 ? RST_USART2 :
			       t->clken == RCC_USART3 ? RST_USART3 :
			       RST_LPUART1);
	rcc_set_peripheral_clk_sel(t->usart, t->clksel);

	/* Released between frames in half-duplex mode, so pull it up. */
	gpio_mode_setup(t->port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, t->pin);
	gpio_set_output_options(t->port, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, t->pin);
	gpio_set_af(t->port, t->af, t->pin);

	/* 8 data bits; with parity the frame is 9 bits including parity. */
	usart_set_databits(t->usart, t->parity == USART_PARITY_NONE ? 8 : 9);
	usart_set_parity(t->usart, t->parity);
	usart_set_stopbits(t->usart, t->stopbits);
	usart_set_flow_control(t->usart, USART_FLOWCONTROL_NONE);
	usart_set_mode(t->usart, USART_MODE_TX_RX);
	usart_set_baudrate(t->usart, t->baud);
	usart_enable_halfduplex(t->usart);
	if (t->fifo) {
		usart_enable_fifos(t->usart);
	}
	usart_enable(t->usart);

	r->kernel_hz = rcc_get_usart_clk_freq(t->usart);
	r->get_baud = usart_get_baudrate(t->usart);

	/*
	 * Enabling the transmitter sends an idle frame first, and TC is
	 * already set from reset, so just wait out two frame times.
	 */
	wait_flag(t->usart, 0x80000000U, 2 * frame);
	drain_rx(t->usart);

	/* Burst timing: back-to-back frames, first write to TC. */
	const uint32_t t0 = dwt_read_cycle_counter();
	for (uint32_t i = 0; i < BURST_BYTES; i++) {
		wait_flag(t->usart, USART_ISR_TXE, 4 * frame);
		USART_TDR(t->usart) = 0x55;
	}
	wait_flag(t->usart, USART_ISR_TC, (BURST_BYTES + 2U) * frame);
	const uint32_t cycles = dwt_read_cycle_counter() - t0;
	r->measured_baud = (uint32_t)((uint64_t)rcc_ahb_frequency *
				      BURST_BYTES * bits / cycles);
	/* With a slow kernel clock the last echo can land just after TC. */
	wait_flag(t->usart, 0x80000000U, 2 * frame);
	drain_rx(t->usart);

	/* Echo: every byte value, one at a time (or FIFO-sized bursts). */
	const uint32_t chunk = t->fifo ? FIFO_BYTES : 1U;
	for (uint32_t i = 0; i < ECHO_BYTES; i += chunk) {
		for (uint32_t j = 0; j < chunk; j++) {
			wait_flag(t->usart, USART_ISR_TXE, 4 * frame);
			USART_TDR(t->usart) = (uint8_t)(i + j);
		}
		for (uint32_t j = 0; j < chunk; j++) {
			bool ok = wait_flag(t->usart, USART_ISR_RXNE,
					    (chunk + 2U) * frame);
			const uint32_t isr = USART_ISR(t->usart);
			const uint8_t got = ok ? (uint8_t)USART_RDR(t->usart) : 0;

			if (ok && got == (uint8_t)(i + j) &&
			    !(isr & (USART_ISR_FE | USART_ISR_PE | USART_ISR_NF |
				     USART_ISR_ORE))) {
				r->echo_ok++;
			} else {
				if (!r->echo_bad) {
					r->fail_info = (isr << 16) | (ok ? 0 : 0x8000U) |
						       ((uint32_t)got << 8) |
						       (uint8_t)(i + j);
				}
				r->echo_bad++;
				drain_rx(t->usart);
			}
		}
	}

	const uint32_t err = r->measured_baud > t->baud ?
			     r->measured_baud - t->baud : t->baud - r->measured_baud;
	const uint32_t gerr = r->get_baud > t->baud ?
			      r->get_baud - t->baud : t->baud - r->get_baud;
	/*
	 * The divider must be within 1%. The burst timing includes the
	 * software gap between frames (about 1.5% at 3 Mbaud), so allow 2%.
	 */
	r->pass = r->echo_ok == ECHO_BYTES && !r->echo_bad &&
		  err * 50U <= t->baud && gerr * 100U <= t->baud;

	usart_disable(t->usart);
	if (t->fifo) {
		usart_disable_fifos(t->usart);
	}
	gpio_mode_setup(t->port, GPIO_MODE_INPUT, GPIO_PUPD_NONE, t->pin);
}

int main(void)
{
	const struct rcc_clock_config config = clock_config();

	rcc_clock_setup_pll(&config);
	dwt_enable_cycle_counter();

	/* CSI and LSE kernel clocks; the LSE needs backup domain access. */
	rcc_osc_on(RCC_CSI);
	rcc_wait_for_osc_ready(RCC_CSI);
	pwr_disable_backup_domain_write_protect();
	/* This board's LSE crystal doesn't start at the reset (low) drive. */
	rcc_set_lse_drive(RCC_BDCR_LSEDRV_MEDHIGH);
	rcc_osc_on(RCC_LSE);
	rcc_wait_for_osc_ready(RCC_LSE);

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	for (unsigned i = 0; i < NCASES; i++) {
		run_case(&cases[i], &results[i]);
		cases_passed += results[i].pass;
	}
	tests_done = 1;

	const uint32_t period = cases_passed == NCASES ? 0 : rcc_ahb_frequency / 20;
	gpio_set(LED_PORT, LED_PIN);
	for (;;) {
		if (period) {
			const uint32_t start = dwt_read_cycle_counter();

			while (dwt_read_cycle_counter() - start < period) {
				continue;
			}
			gpio_toggle(LED_PORT, LED_PIN);
		}
	}
}
