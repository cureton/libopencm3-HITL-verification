/*
 * USART self-test for the libopencm3 STM32F1 USART support on the
 * STM32F103. Needs no wiring: each USART runs single-wire half-duplex
 * (CR3 HDSEL; libopencm3 has no call for it), where the transmitter's pin
 * is also the receiver's, so every byte sent comes straight back.
 *
 * For each case: 256 bytes (every value) echo back with no framing, noise,
 * parity or overrun error; the baud rate is timed with the DWT cycle
 * counter over a burst of back-to-back frames, and usart_get_baudrate() is
 * read back; both must be within 1%. Cases cover USART1 on APB2 (72 MHz,
 * up to its 4.5 Mbaud maximum) and USART2/3 on APB1 (36 MHz), parity and
 * 2 stop bits. The F1's USART has no 8x oversampling.
 *
 * Pins (TX only, left unconnected): USART1 PA9, USART2 PA2, USART3 PB10.
 * PB10 carries the I2C jumper to PB6, which stays an input here.
 *
 * Results are left in `results[]` for the debugger; the LED stays on when
 * every case passes and flashes quickly when any fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/usart.h>
#include "board.h"

struct test_case {
	uint32_t usart;
	enum rcc_periph_clken clken;
	enum rcc_periph_rst rst;
	uint32_t port;
	uint16_t pin;
	uint32_t baud;
	uint32_t parity;
	uint32_t stopbits;
};

struct result {
	uint32_t kernel_hz;	/* rcc_get_usart_clk_freq() */
	uint32_t get_baud;	/* usart_get_baudrate() */
	uint32_t measured_baud;	/* from the DWT burst timing */
	uint32_t echo_ok;	/* bytes echoed correctly */
	uint32_t echo_bad;	/* wrong byte, timeout or error flag */
	uint32_t pass;
	uint32_t fail_info;	/* first bad byte: sr[31:16] got[15:8] want[7:0] */
};

#define ECHO_BYTES	256U
#define BURST_BYTES	64U

#define U1 USART1, RCC_USART1, RST_USART1, GPIOA, GPIO9
#define U2 USART2, RCC_USART2, RST_USART2, GPIOA, GPIO2
#define U3 USART3, RCC_USART3, RST_USART3, GPIOB, GPIO10

static const struct test_case cases[] = {
	{ U1, 115200, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U1, 1000000, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U1, 2250000, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U1, 4500000, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U2, 115200, USART_PARITY_EVEN, USART_STOPBITS_1 },
	{ U2, 1000000, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U2, 2250000, USART_PARITY_NONE, USART_STOPBITS_1 },
	{ U3, 921600, USART_PARITY_NONE, USART_STOPBITS_2 },
	{ U3, 9600, USART_PARITY_ODD, USART_STOPBITS_1 },
};

#define NCASES (sizeof(cases) / sizeof(cases[0]))

volatile struct result results[NCASES];
volatile uint32_t cases_passed;
volatile uint32_t tests_done;

static uint32_t cycles_per_bit(uint32_t baud)
{
	return rcc_ahb_frequency / baud + 1U;
}

static bool wait_flag(uint32_t usart, uint32_t flag, uint32_t timeout)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(USART_SR(usart) & flag)) {
		if (dwt_read_cycle_counter() - start > timeout) {
			return false;
		}
	}
	return true;
}

static void wait_cycles(uint32_t cycles)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < cycles) {
		continue;
	}
}

/* Reading SR then DR clears RXNE and the error flags. */
static void drain_rx(uint32_t usart)
{
	while (USART_SR(usart) & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE |
				  USART_SR_NE | USART_SR_PE)) {
		(void)USART_DR(usart);
	}
}

static void run_case(const struct test_case *t, volatile struct result *r)
{
	const uint32_t bits = 1U + 8U + (t->parity != USART_PARITY_NONE) +
			      (t->stopbits == USART_STOPBITS_2 ? 2U : 1U);
	const uint32_t frame = cycles_per_bit(t->baud) * bits;

	rcc_periph_clock_enable(t->clken);
	rcc_periph_reset_pulse(t->rst);

	/* F1: the USART output drives the pin; its receiver reads it back. */
	gpio_set_mode(t->port, GPIO_MODE_OUTPUT_50_MHZ,
		      GPIO_CNF_OUTPUT_ALTFN_PUSHPULL, t->pin);

	/* 8 data bits; with parity the frame is 9 bits including parity. */
	usart_set_databits(t->usart, t->parity == USART_PARITY_NONE ? 8 : 9);
	usart_set_parity(t->usart, t->parity);
	usart_set_stopbits(t->usart, t->stopbits);
	usart_set_flow_control(t->usart, USART_FLOWCONTROL_NONE);
	usart_set_mode(t->usart, USART_MODE_TX_RX);
	usart_set_baudrate(t->usart, t->baud);
	USART_CR3(t->usart) |= USART_CR3_HDSEL;
	usart_enable(t->usart);

	r->kernel_hz = rcc_get_usart_clk_freq(t->usart);
	r->get_baud = usart_get_baudrate(t->usart);

	/* Enabling the transmitter sends an idle frame first. */
	wait_cycles(2 * frame);
	drain_rx(t->usart);

	/*
	 * Burst timing: back-to-back frames. TXE sets as each frame starts
	 * shifting, so from the TXE before write 2 (frame 1 starting) to the
	 * one before the last write (frame BURST_BYTES - 2 starting) is
	 * BURST_BYTES - 3 frame times, with the same polling latency at both
	 * ends.
	 */
	uint32_t t_first = 0, t_last = 0;

	for (uint32_t i = 0; i < BURST_BYTES; i++) {
		wait_flag(t->usart, USART_SR_TXE, 4 * frame);
		const uint32_t now = dwt_read_cycle_counter();

		USART_DR(t->usart) = 0x55;
		if (i == 2) {
			t_first = now;
		}
		t_last = now;
	}
	wait_flag(t->usart, USART_SR_TC, 4 * frame);
	r->measured_baud = (uint32_t)((uint64_t)rcc_ahb_frequency *
				      (BURST_BYTES - 3U) * bits / (t_last - t_first));
	wait_cycles(2 * frame);
	drain_rx(t->usart);

	/* Echo: every byte value, one at a time. */
	for (uint32_t i = 0; i < ECHO_BYTES; i++) {
		wait_flag(t->usart, USART_SR_TXE, 4 * frame);
		USART_DR(t->usart) = (uint8_t)i;

		bool ok = wait_flag(t->usart, USART_SR_RXNE, 3 * frame);
		const uint32_t sr = USART_SR(t->usart);
		const uint8_t got = ok ? (uint8_t)USART_DR(t->usart) : 0;

		if (ok && got == (uint8_t)i &&
		    !(sr & (USART_SR_FE | USART_SR_PE | USART_SR_NE | USART_SR_ORE))) {
			r->echo_ok++;
		} else {
			if (!r->echo_bad) {
				r->fail_info = (sr << 16) | (ok ? 0 : 0x8000U) |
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
	gpio_set_mode(t->port, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, t->pin);
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	led_off();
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
			wait_cycles(period);
			led_toggle();
		}
	}
}
