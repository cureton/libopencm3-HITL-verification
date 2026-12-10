/*
 * USART self-test for the libopencm3 STM32F4 USART support on the STM32F446.
 *
 * Needs no wiring: each USART runs in single-wire half-duplex mode (CR3
 * HDSEL; the F4 library has no call for it), where the receiver listens to
 * the TX pin, so every byte sent comes straight back. For each case it
 * checks the echoed bytes and receive error flags, and times a burst of
 * back-to-back frames with the DWT cycle counter to measure the real baud
 * rate. Covers 16x and 8x oversampling (usart_set_oversampling()), parity,
 * 2 stop bits, and both APB clocks, on all six: USART1/2/3/6 and
 * UART4/5. USART1/6 are on APB2 (84 MHz: up to 5.25 Mbaud at 16x, 10.5 at
 * 8x), the others on APB1 (42 MHz).
 *
 * Pins (TX only, left unconnected): USART1 PB6 (not PA9: that is USB
 * VBUS on this board; the F446 has no USART1 on PA15), USART2 PA2,
 * USART3 PC10 (not PD8: that is the ST-LINK virtual COM port), UART4 PA0,
 * UART5 PC12, USART6 PG14.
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
	uint8_t af;
	uint32_t baud;
	uint32_t parity;
	uint32_t stopbits;
	bool over8;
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

#define U1 USART1, RCC_USART1, RST_USART1, GPIOB, GPIO6, GPIO_AF7
#define U2 USART2, RCC_USART2, RST_USART2, GPIOA, GPIO2, GPIO_AF7
#define U3 USART3, RCC_USART3, RST_USART3, GPIOC, GPIO10, GPIO_AF7
#define U4 UART4, RCC_UART4, RST_UART4, GPIOA, GPIO0, GPIO_AF8
#define U5 UART5, RCC_UART5, RST_UART5, GPIOC, GPIO12, GPIO_AF8
#define U6 USART6, RCC_USART6, RST_USART6, GPIOG, GPIO14, GPIO_AF8

static const struct test_case cases[] = {
	{ U1, 115200, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U1, 3000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U1, 6000000, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ U1, 10500000, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ U2, 115200, USART_PARITY_EVEN, USART_STOPBITS_1, false },
	{ U2, 1000000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U2, 460800, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ U6, 921600, USART_PARITY_NONE, USART_STOPBITS_2, false },
	{ U6, 9600, USART_PARITY_ODD, USART_STOPBITS_1, false },
	{ U6, 5250000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U3, 2625000, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U3, 38400, USART_PARITY_EVEN, USART_STOPBITS_2, true },
	{ U4, 230400, USART_PARITY_NONE, USART_STOPBITS_1, false },
	{ U4, 5250000, USART_PARITY_NONE, USART_STOPBITS_1, true },
	{ U5, 57600, USART_PARITY_ODD, USART_STOPBITS_1, false },
	{ U5, 1500000, USART_PARITY_NONE, USART_STOPBITS_2, true },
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

	/* Released between frames in half-duplex mode, so pull it up. */
	gpio_mode_setup(t->port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, t->pin);
	gpio_set_output_options(t->port, GPIO_OTYPE_PP, GPIO_OSPEED_100MHZ, t->pin);
	gpio_set_af(t->port, t->af, t->pin);

	/* 8 data bits; with parity the frame is 9 bits including parity. */
	usart_set_databits(t->usart, t->parity == USART_PARITY_NONE ? 8 : 9);
	usart_set_parity(t->usart, t->parity);
	usart_set_stopbits(t->usart, t->stopbits);
	usart_set_flow_control(t->usart, USART_FLOWCONTROL_NONE);
	usart_set_mode(t->usart, USART_MODE_TX_RX);
	usart_set_oversampling(t->usart, t->over8 ? USART_OVERSAMPLING_8 :
			       USART_OVERSAMPLING_16);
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
	gpio_mode_setup(t->port, GPIO_MODE_INPUT, GPIO_PUPD_NONE, t->pin);
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_GPIOG);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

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
