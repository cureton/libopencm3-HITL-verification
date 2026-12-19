/*
 * USART self-test for the libopencm3 STM32G0 USART support (usart_common_v2)
 * on the STM32G030: USART1 and USART2 (the G030 has no LPUART). Needs no
 * wiring: each USART runs single-wire half-duplex, where the receiver
 * listens to the TX pin, so every byte sent comes straight back.
 *
 * For each case: 256 bytes (every value) echo back with no framing, noise,
 * parity or overrun error; the baud rate is timed against the core's cycle
 * count over a burst of back-to-back frames, and usart_get_baudrate() is
 * read back. Cases cover USART1's four kernel clocks
 * (rcc_set_peripheral_clk_sel(): PCLK, SYSCLK, HSI16 and the 32.768 kHz
 * LSE crystal), 8x oversampling up to 8 Mbaud, parity and 2 stop bits,
 * and USART2 (PCLK only on the G030).
 *
 * With 8x oversampling the USART drops USARTDIV bit 0 (BRR[2:0] =
 * USARTDIV[3:0] >> 1), so the divider is always even: 8x allows a divider
 * down to 8 (higher rates), not finer steps. usart_set_baudrate() rounds
 * 2 * f / baud to the nearest integer and then loses that bit, so it can be
 * a whole step off rather than half: 115200 from 64 MHz gets 1110 (115315,
 * +0.10%) where 1112 (115108, -0.08%) is nearer. usart_get_baudrate()
 * reports the rate actually set.
 *
 * Pins (TX only, left unconnected): USART1 PB6 (AF0; PA9 isn't bonded on
 * the TSSOP20 without the PA11 remap), USART2 PA2 (AF1). PB6 shares its pad
 * with PB3-PB5, which stay in their reset (analog) mode.
 *
 * Timing uses app-test-lib/cycles.h (the M0+ has no DWT cycle counter).
 * Results are left in `results[]` for the debugger; the LED stays on when
 * every case passes and flashes quickly when any fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/usart.h>
#include "board.h"
#include "cycles.h"

struct test_case {
	uint32_t usart;
	uint32_t port;
	uint16_t pin;
	uint8_t af;
	uint8_t clksel;		/* USART1 only */
	uint32_t baud;
	uint32_t parity;
	uint32_t stopbits;
	bool over8;
};

struct result {
	uint32_t kernel_hz;	/* rcc_get_usart_clk_freq() */
	uint32_t get_baud;	/* usart_get_baudrate() */
	uint32_t measured_baud;	/* from the burst timing */
	uint32_t echo_ok;	/* bytes echoed correctly */
	uint32_t echo_bad;	/* wrong byte, timeout or error flag */
	uint32_t pass;
	uint32_t fail_info;	/* first bad byte: isr[31:16] got[15:8] want[7:0] */
};

#define ECHO_BYTES	256U
#define BURST_BYTES	16U

#define U1	USART1, GPIOB, GPIO6, GPIO_AF0
#define U2	USART2, GPIOA, GPIO2, GPIO_AF1
#define PCLK	RCC_CCIPR_USARTxSEL_PCLK

static const struct test_case cases[] = {
	{ U1, PCLK, 115200, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U1, PCLK, 4000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U1, PCLK, 8000000, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ U1, PCLK, 115200, USART_PARITY_EVEN, USART_STOPBITS_1, true },
	{ U1, RCC_CCIPR_USARTxSEL_SYSCLK, 1000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	/* 16 MHz / 2 Mbaud = 8: below 16x's minimum divider of 16, so 8x */
	{ U1, RCC_CCIPR_USARTxSEL_HSI16, 2000000, USART_PARITY_NONE, USART_STOPBITS_2, true },
	/* 32768 / 16 = 2048 baud exactly; 9600 would need BRR < 16 */
	{ U1, RCC_CCIPR_USARTxSEL_LSE, 2048, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U2, PCLK, 115200, USART_PARITY_EVEN, USART_STOPBITS_1, false },
	{ U2, PCLK, 1000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U2, PCLK, 9600, USART_PARITY_ODD, USART_STOPBITS_1, false },
};

#define NCASES (sizeof(cases) / sizeof(cases[0]))

volatile struct result results[NCASES];
volatile uint32_t lse_ready;
volatile uint32_t cases_passed;
volatile uint32_t tests_done;

static uint32_t cycles_per_bit(uint32_t baud)
{
	return rcc_ahb_frequency / baud + 1U;
}

static bool wait_flag(uint32_t usart, uint32_t flag, uint32_t timeout)
{
	const uint32_t start = cycles_now();

	while (!(USART_ISR(usart) & flag)) {
		if (cycles_now() - start > timeout) {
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

	rcc_periph_reset_pulse(t->usart == USART1 ? RST_USART1 : RST_USART2);
	if (t->usart == USART1) {
		rcc_set_peripheral_clk_sel(t->usart, t->clksel);
	}

	/* Released between frames in half-duplex mode, so pull it up. */
	gpio_mode_setup(t->port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, t->pin);
	gpio_set_output_options(t->port, GPIO_OTYPE_PP, GPIO_OSPEED_HIGH, t->pin);
	gpio_set_af(t->port, t->af, t->pin);

	/* 8 data bits; with parity the frame is 9 bits including parity. */
	usart_set_databits(t->usart, t->parity == USART_PARITY_NONE ? 8 : 9);
	usart_set_parity(t->usart, t->parity);
	usart_set_stopbits(t->usart, t->stopbits);
	usart_set_flow_control(t->usart, USART_FLOWCONTROL_NONE);
	usart_set_mode(t->usart, USART_MODE_TX_RX);
	usart_set_oversampling(t->usart, t->over8 ? USART_OVERSAMPLING_8
						  : USART_OVERSAMPLING_16);
	usart_set_baudrate(t->usart, t->baud);
	usart_enable_halfduplex(t->usart);
	usart_enable(t->usart);

	r->kernel_hz = rcc_get_usart_clk_freq(t->usart);
	r->get_baud = usart_get_baudrate(t->usart);

	/* Enabling the transmitter sends an idle frame first. */
	wait_flag(t->usart, 0x80000000U, 2 * frame);
	drain_rx(t->usart);

	/*
	 * Burst timing: back-to-back frames. TXE sets as each frame starts
	 * shifting, so from the TXE before write 2 (frame 1 starting) to the
	 * one before the last write (frame BURST_BYTES - 2 starting) is
	 * BURST_BYTES - 3 frame times, with the same polling latency at both
	 * ends. The loop is tight (no timeout) so that the M0+ keeps up at
	 * 8 Mbaud (80 cycles a frame); TXE always comes while the USART runs.
	 */
	uint32_t t_first = 0, t_last = 0;

	for (uint32_t i = 0; i < BURST_BYTES; i++) {
		while (!(USART_ISR(t->usart) & USART_ISR_TXE)) {
			continue;
		}
		const uint32_t now = cycles_now();

		USART_TDR(t->usart) = 0x55;
		if (i == 2) {
			t_first = now;
		}
		t_last = now;
	}
	wait_flag(t->usart, USART_ISR_TC, 4 * frame);
	r->measured_baud = (uint32_t)((uint64_t)rcc_ahb_frequency *
				      (BURST_BYTES - 3U) * bits / (t_last - t_first));
	/* With a slow kernel clock the last echo can land just after TC. */
	wait_flag(t->usart, 0x80000000U, 2 * frame);
	drain_rx(t->usart);

	/* Echo: every byte value, one at a time. */
	for (uint32_t i = 0; i < ECHO_BYTES; i++) {
		wait_flag(t->usart, USART_ISR_TXE, 4 * frame);
		USART_TDR(t->usart) = (uint8_t)i;

		bool ok = wait_flag(t->usart, USART_ISR_RXNE, 3 * frame);
		const uint32_t isr = USART_ISR(t->usart);
		const uint8_t got = ok ? (uint8_t)USART_RDR(t->usart) : 0;

		if (ok && got == (uint8_t)i &&
		    !(isr & (USART_ISR_FE | USART_ISR_PE | USART_ISR_NF |
			     USART_ISR_ORE))) {
			r->echo_ok++;
		} else {
			if (!r->echo_bad) {
				r->fail_info = (isr << 16) | (ok ? 0 : 0x8000U) |
					       ((uint32_t)got << 8) | (uint8_t)i;
			}
			r->echo_bad++;
			drain_rx(t->usart);
		}
	}

	const uint32_t err = r->measured_baud > t->baud ?
			     r->measured_baud - t->baud : t->baud - r->measured_baud;
	const uint32_t gerr = r->get_baud > t->baud ?
			      r->get_baud - t->baud : t->baud - r->get_baud;
	/* The divider and the measured rate must both be within 1%. */
	r->pass = r->echo_ok == ECHO_BYTES && !r->echo_bad &&
		  err * 100U <= t->baud && gerr * 100U <= t->baud;

	usart_disable(t->usart);
	usart_set_oversampling(t->usart, USART_OVERSAMPLING_16);
	gpio_mode_setup(t->port, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, t->pin);
}

int main(void)
{
	board_clock_setup();
	cycles_enable();

	/* The LSE kernel clock: the crystal is in the backup domain. */
	rcc_periph_clock_enable(RCC_PWR);
	pwr_disable_backup_domain_write_protect();
	rcc_osc_on(RCC_LSE);
	const uint32_t start = cycles_now();

	while (!rcc_is_osc_ready(RCC_LSE) && cycles_now() - start < 2 * rcc_ahb_frequency) {
		continue;
	}
	lse_ready = rcc_is_osc_ready(RCC_LSE);

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_USART1);
	rcc_periph_clock_enable(RCC_USART2);
	led_setup();

	for (unsigned i = 0; i < NCASES; i++) {
		run_case(&cases[i], &results[i]);
		cases_passed += results[i].pass;
	}
	tests_done = 1;

	const uint32_t period = cases_passed == NCASES ? 0 : rcc_ahb_frequency / 20;

	led_on();
	for (;;) {
		if (period) {
			const uint32_t t0 = cycles_now();

			while (cycles_now() - t0 < period) {
				continue;
			}
			led_toggle();
		}
	}
}
