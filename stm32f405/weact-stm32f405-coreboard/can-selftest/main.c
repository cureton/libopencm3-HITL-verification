/*
 * CAN self-test for the libopencm3 bxCAN support on the STM32F405 (CAN1
 * and CAN2). Needs no wiring or transceiver: both run in silent loopback
 * mode, which keeps the controller off its TX pin.
 *
 * The RX pins are still needed: to leave initialization mode the
 * controller waits for 11 recessive bits on the CAN_RX pin itself, even in
 * silent loopback. With no pin mapped to CAN_RX it reads dominant, so
 * can_init() times out (returns 1) and the controller stays in init. So
 * CAN1_RX on PB8 (the 64-pin F405 has no PD0) and CAN2_RX on PB12 are
 * mapped (AF9) with pull-ups. PB12 is left unconnected; PB8 carries the
 * I2C SCL wire to PB10, which stays an input here.
 *
 *  - can_init() at 1 Mbit/s, 500 kbit/s and 125 kbit/s on CAN1 (APB1
 *    42 MHz, 14 time quanta per bit, sample point 79%). The bit rate is
 *    measured from the frame time: a frame with 8 data bytes of 0x55 (no
 *    stuff bits) takes 64 bit times longer than the same frame with none
 *    (within 5%: the CRC can add a stuff bit).
 *  - Filters (can_filter_*_init()): a 32-bit ID/mask filter for standard ID
 *    0x123 to FIFO 0, a 32-bit filter for extended ID 0x1ABCDEF to FIFO 1,
 *    and a 16-bit ID list (0x300, 0x301) to FIFO 0; frames with other IDs
 *    must be dropped. Checks the ID, IDE, RTR, DLC 0-8, the data and the
 *    filter match index (FMI) from can_receive().
 *  - FIFO 0 message-pending interrupt (CAN1_RX0 vector).
 *  - FIFO overrun: a 4th frame into the 3-deep FIFO 0 sets FOVR0.
 *  - can_transmit() returns -1 with all three mailboxes busy.
 *  - CAN2 with its own filter bank (CAN2SB = 14, the reset split).
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/can.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

#define NRATE	3

enum {
	OK_INIT, OK_RATE, OK_STD, OK_EXT, OK_RTR, OK_DLC, OK_DROP, OK_LIST,
	OK_IRQ, OK_OVERRUN, OK_MAILBOX, OK_CAN2, NOK
};

static const struct {
	uint32_t brp;
	uint32_t bps;
} rates[NRATE] = {
	{ 3, 1000000 },
	{ 6, 500000 },
	{ 24, 125000 },
};

struct results {
	uint32_t init_ret;		/* bit per failed can_init() */
	uint32_t bps[NRATE];		/* measured */
	uint32_t std_id, std_fmi, std_len;
	uint8_t std_data[8];
	uint32_t ext_id, ext_fmi, ext_is_ext;
	uint32_t rtr_seen, rtr_len;
	uint32_t dlc_ok;		/* bit per DLC 0..8 */
	uint32_t dropped_pending;	/* FIFO frames after an unmatched ID */
	uint32_t list_fmi[2];
	uint32_t irq_count;
	uint32_t overrun_rf0r;
	int32_t busy_ret;		/* 4th can_transmit() with 3 busy */
	uint32_t can2_id, can2_ok;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;
static volatile uint32_t irq_frames;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

void can1_rx0_isr(void)
{
	uint32_t id;
	bool ext, rtr;
	uint8_t fmi, len, data[8];

	while (can_fifo_pending(CAN1, 0)) {
		can_receive(CAN1, 0, true, &id, &ext, &rtr, &fmi, &len, data, NULL);
		irq_frames++;
	}
}

static bool init(uint32_t can, uint32_t brp)
{
	can_reset(can);
	return can_init(can, false, false, false, false, false, false,
			CAN_BTR_SJW_1TQ, CAN_BTR_TS1_10TQ, CAN_BTR_TS2_3TQ, brp,
			true, true) == 0;
}

/* Send and wait for the mailbox to complete; cycles taken, 0 on timeout. */
static uint32_t send(uint32_t can, uint32_t id, bool ext, bool rtr, uint8_t len,
		     uint8_t *data)
{
	const uint32_t start = dwt_read_cycle_counter();
	const int mb = can_transmit(can, id, ext, rtr, len, data);

	if (mb < 0) {
		return 0;
	}
	const uint32_t rqcp = CAN_TSR_RQCP0 << (8 * mb);

	while (!(CAN_TSR(can) & rqcp)) {
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			return 0;
		}
	}
	const uint32_t t = cycles_since(start);

	CAN_TSR(can) = rqcp;	/* rc_w1 */
	return t;
}

static bool recv(uint32_t can, uint8_t fifo, uint32_t *id, bool *ext, bool *rtr,
		 uint8_t *fmi, uint8_t *len, uint8_t *data)
{
	if (!can_fifo_pending(can, fifo)) {
		return false;
	}
	can_receive(can, fifo, true, id, ext, rtr, fmi, len, data, NULL);
	return true;
}

static void filters(void)
{
	/* 0: std 0x123 exactly (data or remote) -> FIFO 0. */
	can_filter_id_mask_32bit_init(0, 0x123U << 21, (0x7FFU << 21) | 4U, 0, true);
	/* 1: ext 0x1ABCDEF exactly -> FIFO 1. */
	can_filter_id_mask_32bit_init(1, (0x1ABCDEFU << 3) | 4U,
				      (0x1FFFFFFFU << 3) | 4U, 1, true);
	/* 2: 16-bit list, std data frames 0x300 and 0x301 (twice each) -> FIFO 0. */
	can_filter_id_list_16bit_init(2, 0x300U << 5, 0x301U << 5,
				      0x300U << 5, 0x301U << 5, 0, true);
	/* 14 (CAN2's first bank): std 0x222 -> FIFO 0. */
	can_filter_id_mask_32bit_init(14, 0x222U << 21, (0x7FFU << 21) | 4U, 0, true);
}

static void test_rates(void)
{
	uint8_t d[8];

	memset(d, 0x55, sizeof(d));
	for (unsigned r = 0; r < NRATE; r++) {
		if (!init(CAN1, rates[r].brp)) {
			results.init_ret |= 1U << r;
			continue;
		}
		filters();
		uint32_t t0 = 0, t8 = 0;

		for (unsigned k = 0; k < 4; k++) {	/* best of 4 */
			const uint32_t a = send(CAN1, 0x555, false, false, 0, d);
			const uint32_t b = send(CAN1, 0x555, false, false, 8, d);

			t0 = (!t0 || (a && a < t0)) ? a : t0;
			t8 = (!t8 || (b && b < t8)) ? b : t8;
		}
		if (t8 > t0) {
			results.bps[r] = (uint32_t)((uint64_t)rcc_ahb_frequency * 64 / (t8 - t0));
		}
	}
	if (!results.init_ret) {
		results.ok |= 1U << OK_INIT;
	}
	bool ok = true;

	for (unsigned r = 0; r < NRATE; r++) {
		ok = ok && results.bps[r] * 100 >= rates[r].bps * 95 &&
		     results.bps[r] * 100 <= rates[r].bps * 105;
	}
	if (ok) {
		results.ok |= 1U << OK_RATE;
	}
}

static void test_frames(void)
{
	uint32_t id;
	bool ext, rtr;
	uint8_t fmi, len, data[8];
	static const uint8_t tx[8] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67 };

	init(CAN1, 6);	/* 500 kbit/s */
	filters();

	send(CAN1, 0x123, false, false, 8, (uint8_t *)tx);
	if (recv(CAN1, 0, &id, &ext, &rtr, &fmi, &len, data)) {
		results.std_id = id;
		results.std_fmi = fmi;
		results.std_len = len;
		memcpy((void *)results.std_data, data, 8);
		if (id == 0x123 && !ext && !rtr && len == 8 && fmi == 0 &&
		    memcmp(data, tx, 8) == 0) {
			results.ok |= 1U << OK_STD;
		}
	}

	send(CAN1, 0x1ABCDEF, true, false, 3, (uint8_t *)tx);
	if (recv(CAN1, 1, &id, &ext, &rtr, &fmi, &len, data)) {
		results.ext_id = id;
		results.ext_fmi = fmi;
		results.ext_is_ext = ext;
		if (id == 0x1ABCDEF && ext && !rtr && len == 3 && fmi == 0 &&
		    memcmp(data, tx, 3) == 0) {
			results.ok |= 1U << OK_EXT;
		}
	}

	send(CAN1, 0x123, false, true, 4, (uint8_t *)tx);
	if (recv(CAN1, 0, &id, &ext, &rtr, &fmi, &len, data)) {
		results.rtr_seen = rtr;
		results.rtr_len = len;
		if (id == 0x123 && rtr && len == 4) {
			results.ok |= 1U << OK_RTR;
		}
	}

	for (uint8_t n = 0; n <= 8; n++) {
		send(CAN1, 0x123, false, false, n, (uint8_t *)tx);
		if (recv(CAN1, 0, &id, &ext, &rtr, &fmi, &len, data) && len == n &&
		    memcmp(data, tx, n) == 0) {
			results.dlc_ok |= 1U << n;
		}
	}
	if (results.dlc_ok == 0x1FF) {
		results.ok |= 1U << OK_DLC;
	}

	send(CAN1, 0x456, false, false, 2, (uint8_t *)tx);
	send(CAN1, 0x1ABCDEE, true, false, 2, (uint8_t *)tx);
	results.dropped_pending = can_fifo_pending(CAN1, 0) + can_fifo_pending(CAN1, 1);
	if (!results.dropped_pending) {
		results.ok |= 1U << OK_DROP;
	}

	bool ok = true;

	for (unsigned k = 0; k < 2; k++) {
		send(CAN1, 0x300 + k, false, false, 1, (uint8_t *)tx);
		ok = ok && recv(CAN1, 0, &id, &ext, &rtr, &fmi, &len, data) &&
		     id == 0x300 + k;
		results.list_fmi[k] = fmi;
	}
	/* Filter 0 is FIFO 0's match 0; filter 2's four list entries are 1-4. */
	if (ok && results.list_fmi[0] != results.list_fmi[1] &&
	    results.list_fmi[0] >= 1 && results.list_fmi[0] <= 4 &&
	    results.list_fmi[1] >= 1 && results.list_fmi[1] <= 4) {
		results.ok |= 1U << OK_LIST;
	}
}

static void test_irq_overrun_mailboxes(void)
{
	uint8_t d[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };

	init(CAN1, 6);
	filters();
	can_enable_irq(CAN1, CAN_IER_FMPIE0);
	nvic_enable_irq(NVIC_CAN1_RX0_IRQ);
	for (unsigned k = 0; k < 5; k++) {
		send(CAN1, 0x123, false, false, 8, d);
	}
	nvic_disable_irq(NVIC_CAN1_RX0_IRQ);
	can_disable_irq(CAN1, CAN_IER_FMPIE0);
	results.irq_count = irq_frames;
	if (irq_frames == 5) {
		results.ok |= 1U << OK_IRQ;
	}

	/* Overrun: 4 frames, FIFO 0 holds 3. */
	for (unsigned k = 0; k < 4; k++) {
		send(CAN1, 0x123, false, false, 8, d);
	}
	results.overrun_rf0r = CAN_RF0R(CAN1);
	if ((results.overrun_rf0r & CAN_RF0R_FOVR0) && can_fifo_pending(CAN1, 0) == 3) {
		results.ok |= 1U << OK_OVERRUN;
	}

	/* Three mailboxes queued at 125 kbit/s, then a fourth. */
	init(CAN1, 24);
	filters();
	for (unsigned k = 0; k < 3; k++) {
		(void)can_transmit(CAN1, 0x456, false, false, 8, d);
	}
	results.busy_ret = can_transmit(CAN1, 0x456, false, false, 8, d);
	if (results.busy_ret == -1) {
		results.ok |= 1U << OK_MAILBOX;
	}
	const uint32_t t = dwt_read_cycle_counter();

	while (cycles_since(t) < rcc_ahb_frequency / 100) {	/* let them go */
		continue;
	}
}

static void test_can2(void)
{
	uint32_t id;
	bool ext, rtr;
	uint8_t fmi, len, data[8];
	uint8_t d[2] = { 0xC2, 0x02 };

	if (!init(CAN2, 6)) {
		return;
	}
	filters();
	send(CAN2, 0x222, false, false, 2, d);
	send(CAN2, 0x123, false, false, 2, d);	/* CAN1's filter: dropped */
	if (recv(CAN2, 0, &id, &ext, &rtr, &fmi, &len, data)) {
		results.can2_id = id;
		results.can2_ok = id == 0x222 && len == 2 && data[0] == 0xC2 &&
				  !can_fifo_pending(CAN2, 0);
	}
	if (results.can2_ok) {
		results.ok |= 1U << OK_CAN2;
	}
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_CAN1);
	rcc_periph_clock_enable(RCC_CAN2);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	/* CAN_RX pins, pulled up to recessive (see above). */
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO8);
	gpio_set_af(GPIOB, GPIO_AF9, GPIO8);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO12);
	gpio_set_af(GPIOB, GPIO_AF9, GPIO12);

	test_rates();
	test_frames();
	test_irq_overrun_mailboxes();
	test_can2();

	results.pass = results.ok == (1U << NOK) - 1;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (cycles_since(start) < rcc_ahb_frequency / 20) {
				continue;
			}
			led_toggle();
		}
	}
}
