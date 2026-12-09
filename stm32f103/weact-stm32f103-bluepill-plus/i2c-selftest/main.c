/*
 * I2C self-test for the libopencm3 STM32F1 I2C support on the STM32F103.
 *
 * Master: I2C1 on PB6 (SCL) / PB7 (SDA).
 * Slave:  I2C2 on PB10 (SCL) / PB11 (SDA), address 0x3C, interrupt driven.
 * Wires:  PB6-PB10 and PB7-PB11.
 *
 * The F1 can't pull up a pin in open-drain output mode and the board has no
 * I2C pull-ups, so the bus needs some. The test looks first (`bus`):
 *  - BUS_PULLUPS: external pull-ups (e.g. 4.7k from PB10 and PB11 to 3V3).
 *    Both parts run (part 2 also needs the wires).
 *  - BUS_JUMPERS: only the two wires. PB10/PB11 become inputs with their
 *    internal pull-ups, which pull the bus up for part 1; part 2 is skipped.
 *  - BUS_NONE: neither; nothing runs.
 *
 * Part 1: I2C1 addresses an absent device at 100 kHz and 400 kHz with
 * several APB1 clocks (i2c_set_speed() from rcc_get_i2c_clk_freq()). It
 * must see the NACK, and the SCL rate is measured by timing the clock edges
 * on PB6. rcc_set_ppre1() doesn't update rcc_apb1_frequency, so the test
 * sets it, as an application has to. The probe is done by hand:
 * i2c_transfer7() waits forever on a NACK.
 *
 * Part 2: I2C1 writes to the I2C2 slave with i2c_transfer7(), and reads
 * back 1, 2, 3 and 16 bytes through a register index with a repeated start.
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * run parts pass and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/i2c.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

#define SLAVE_ADDR	0x3C
#define ABSENT_ADDR	0x50

static const struct {
	uint8_t ppre1;
	uint32_t apb1_hz;
	enum i2c_speeds speed;
	uint32_t hz;
} speed_cases[] = {
	{ RCC_CFGR_PPRE_DIV2, 36000000, i2c_speed_sm_100k, 100000 },
	{ RCC_CFGR_PPRE_DIV2, 36000000, i2c_speed_fm_400k, 400000 },
	{ RCC_CFGR_PPRE_DIV4, 18000000, i2c_speed_sm_100k, 100000 },
	{ RCC_CFGR_PPRE_DIV4, 18000000, i2c_speed_fm_400k, 400000 },
	{ RCC_CFGR_PPRE_DIV16, 4500000, i2c_speed_sm_100k, 100000 },
};
#define NSPEED (sizeof(speed_cases) / sizeof(speed_cases[0]))

static const uint8_t read_lens[] = { 1, 2, 3, 16 };
#define NREAD (sizeof(read_lens) / sizeof(read_lens[0]))

enum bus { BUS_NONE, BUS_JUMPERS, BUS_PULLUPS };

struct results {
	enum bus bus;			/* what pulls the bus up */
	uint32_t kernel_hz[NSPEED];	/* rcc_get_i2c_clk_freq() */
	uint32_t scl_hz[NSPEED];	/* measured on PB6 */
	uint32_t scl_edges[NSPEED];	/* rising edges seen: 10 expected */
	uint32_t nack_ok;		/* bit per case: NACK seen, bus released */
	uint32_t speed_ok;		/* bit per case: SCL rate in range */
	uint32_t wired;			/* part 2: the slave answered */
	uint32_t write_ok;
	uint32_t read_ok;		/* bit per read length */
	uint32_t slave_rx, slave_tx;	/* bytes moved by the slave ISR */
	uint32_t slave_err;		/* SR1 error bits seen by the slave */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

/*
 * Slave: byte 0 of a write sets the index, later bytes fill regs[]. A read
 * sends tx_budget bytes: the slave preloads DR one byte ahead and can't
 * flush it, so it must not load more than the master will take.
 */
static volatile uint8_t regs[32];
static volatile uint8_t reg_index;
static volatile bool first_byte;
static volatile uint32_t tx_budget;

void i2c2_ev_isr(void)
{
	const uint32_t sr1 = I2C_SR1(I2C2);

	if (sr1 & I2C_SR1_ADDR) {
		(void)I2C_SR2(I2C2);	/* SR1 then SR2 clears ADDR */
		first_byte = true;
		I2C_CR2(I2C2) |= I2C_CR2_ITBUFEN;
	}
	if (sr1 & I2C_SR1_RxNE) {
		const uint8_t b = I2C_DR(I2C2);

		if (first_byte) {
			reg_index = b;
			first_byte = false;
		} else {
			regs[reg_index++ % sizeof(regs)] = b;
		}
		results.slave_rx++;
	}
	if (sr1 & I2C_SR1_TxE) {
		if (tx_budget) {
			I2C_DR(I2C2) = regs[reg_index++ % sizeof(regs)];
			tx_budget--;
			results.slave_tx++;
		} else {
			I2C_CR2(I2C2) &= ~I2C_CR2_ITBUFEN;
		}
	}
	if (sr1 & I2C_SR1_STOPF) {
		I2C_CR1(I2C2) |= 0;	/* SR1 then a CR1 write clears STOPF */
	}
}

void i2c2_er_isr(void)
{
	const uint32_t sr1 = I2C_SR1(I2C2);

	/* AF: the master's NACK ends a read; anything else is an error. */
	results.slave_err |= sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
	I2C_SR1(I2C2) = ~(sr1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR));
}

static void pins_od(uint32_t port, uint16_t pins)
{
	gpio_set_mode(port, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_ALTFN_OPENDRAIN, pins);
}

/* F1 input with pull-up (up) or pull-down, set through ODR. */
static void input_pull(uint32_t port, uint16_t pins, bool up)
{
	if (up) {
		gpio_set(port, pins);
	} else {
		gpio_clear(port, pins);
	}
	gpio_set_mode(port, GPIO_MODE_INPUT, GPIO_CNF_INPUT_PULL_UPDOWN, pins);
}

static void settle(void)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < rcc_ahb_frequency / 10000) {
		continue;
	}
}

/*
 * External pull-ups hold PB6/PB7 high against the internal pull-downs.
 * Otherwise the wires are there if PB6/PB7 follow PB10/PB11 both ways.
 */
static enum bus find_bus(void)
{
	const uint16_t m = GPIO6 | GPIO7, s = GPIO10 | GPIO11;

	input_pull(GPIOB, m | s, false);
	settle();
	if ((gpio_get(GPIOB, m) & m) == m) {
		return BUS_PULLUPS;
	}
	bool linked = true;

	for (int up = 0; up < 2; up++) {
		input_pull(GPIOB, m, !up);
		if (up) {
			gpio_set(GPIOB, s);
		} else {
			gpio_clear(GPIOB, s);
		}
		gpio_set_mode(GPIOB, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_PUSHPULL, s);
		settle();
		linked = linked && (gpio_get(GPIOB, m) == (up ? m : 0));
	}
	gpio_set_mode(GPIOB, GPIO_MODE_INPUT, GPIO_CNF_INPUT_FLOAT, m | s);
	return linked ? BUS_JUMPERS : BUS_NONE;
}

static void i2c_setup(uint32_t i2c, enum i2c_speeds speed)
{
	i2c_peripheral_disable(i2c);
	i2c_set_speed(i2c, speed, rcc_get_i2c_clk_freq(i2c) / 1000000);
	i2c_peripheral_enable(i2c);
}

static bool wait_sr1(uint32_t i2c, uint32_t bits, uint32_t timeout)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(I2C_SR1(i2c) & bits)) {
		if (dwt_read_cycle_counter() - start > timeout) {
			return false;
		}
	}
	return true;
}

/*
 * Address a device with no data, watching PB6 for SCL rising edges, then
 * STOP. Returns true if the address was acknowledged; *released when the
 * bus is free again afterwards.
 */
static bool probe(uint8_t addr, uint32_t *edges, uint32_t *hz, bool *released)
{
	const uint32_t timeout = rcc_ahb_frequency / 500;	/* 2 ms */
	uint32_t first = 0, last = 0, n = 0;
	bool level = gpio_get(GPIOB, GPIO6);
	bool acked = false;

	i2c_send_start(I2C1);
	if (!wait_sr1(I2C1, I2C_SR1_SB, timeout)) {
		*edges = 0;
		*hz = 0;
		*released = false;
		return false;
	}
	i2c_send_7bit_address(I2C1, addr, I2C_WRITE);

	/*
	 * The loop must catch every SCL high time (about 80 cycles at 400 kHz),
	 * so it reads only DWT_CYCCNT and GPIOB_IDR until the 9th clock pulse
	 * (the ACK bit) has ended; the I2C status registers are slow APB reads.
	 * Then it reads ADDR/AF once and sends the STOP, whose SCL rise is the
	 * 10th edge.
	 */
	const uint32_t start = DWT_CYCCNT;
	uint32_t now;
	bool stop_sent = false;

	do {
		now = DWT_CYCCNT;
		const bool l = GPIOB_IDR & GPIO6;

		if (l && !level) {
			if (!n) {
				first = now;
			}
			if (n < 9) {	/* 9 clock pulses; a 10th edge is the STOP */
				last = now;
			}
			n++;
		}
		level = l;
		if (!l && n >= 9 && !stop_sent) {
			const uint32_t sr1 = I2C_SR1(I2C1);

			if (sr1 & I2C_SR1_ADDR) {
				(void)I2C_SR2(I2C1);
				acked = true;
				i2c_send_stop(I2C1);
				stop_sent = true;
			} else if (sr1 & I2C_SR1_AF) {
				I2C_SR1(I2C1) = ~I2C_SR1_AF;
				i2c_send_stop(I2C1);
				stop_sent = true;
			}
		}
	} while ((!stop_sent || (I2C_SR2(I2C1) & I2C_SR2_BUSY)) && now - start < timeout);

	*released = stop_sent && !(I2C_SR2(I2C1) & I2C_SR2_BUSY);
	*edges = n;
	*hz = n > 1 ? (uint32_t)((uint64_t)rcc_ahb_frequency * ((n < 9 ? n : 9) - 1) /
				 (last - first)) : 0;
	return acked;
}

static uint32_t ppre_div(uint8_t ppre)
{
	return ppre < RCC_CFGR_PPRE_DIV2 ? 1 : 2U << (ppre - RCC_CFGR_PPRE_DIV2);
}

static void set_apb1(uint8_t ppre1)
{
	rcc_set_ppre1(ppre1);
	rcc_apb1_frequency = rcc_ahb_frequency / ppre_div(ppre1);
}

static void test_speeds(void)
{
	if (results.bus == BUS_JUMPERS) {
		input_pull(GPIOB, GPIO10 | GPIO11, true);
	}
	pins_od(GPIOB, GPIO6 | GPIO7);
	for (unsigned c = 0; c < NSPEED; c++) {
		uint32_t edges, hz;
		bool released;

		set_apb1(speed_cases[c].ppre1);
		i2c_setup(I2C1, speed_cases[c].speed);
		results.kernel_hz[c] = rcc_get_i2c_clk_freq(I2C1);
		const bool acked = probe(ABSENT_ADDR, &edges, &hz, &released);

		results.scl_edges[c] = edges;
		results.scl_hz[c] = hz;
		/* 9 clocks for address and NACK, then SCL rises for the STOP. */
		if (!acked && released && edges == 10) {
			results.nack_ok |= 1U << c;
		}
		/* Pull-ups slow the rising edges: allow -25%..+15%. */
		if (results.kernel_hz[c] == speed_cases[c].apb1_hz &&
		    hz <= speed_cases[c].hz * 115 / 100 &&
		    hz >= speed_cases[c].hz * 75 / 100) {
			results.speed_ok |= 1U << c;
		}
	}
	set_apb1(RCC_CFGR_PPRE_DIV2);
}

static void test_slave(void)
{
	uint32_t edges, hz;
	bool released;

	pins_od(GPIOB, GPIO10 | GPIO11);
	i2c_setup(I2C2, i2c_speed_sm_100k);
	i2c_set_own_7bit_slave_address(I2C2, SLAVE_ADDR);
	i2c_enable_ack(I2C2);
	I2C_CR2(I2C2) |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
	nvic_enable_irq(NVIC_I2C2_EV_IRQ);
	nvic_enable_irq(NVIC_I2C2_ER_IRQ);

	i2c_setup(I2C1, i2c_speed_sm_100k);
	results.wired = probe(SLAVE_ADDR, &edges, &hz, &released);
	if (!results.wired) {
		return;
	}

	/* Write: register index 4, then 16 bytes. */
	uint8_t w[17] = { 4 };

	for (unsigned i = 1; i < sizeof(w); i++) {
		w[i] = (uint8_t)(0xA0 + i);
	}
	i2c_transfer7(I2C1, SLAVE_ADDR, w, sizeof(w), NULL, 0);
	while (I2C_SR2(I2C1) & I2C_SR2_BUSY) {
		continue;
	}
	results.write_ok = true;
	for (unsigned i = 1; i < sizeof(w); i++) {
		results.write_ok &= regs[3 + i] == w[i];
	}

	/* Read back from index 4 with a repeated start, several lengths. */
	for (unsigned k = 0; k < NREAD; k++) {
		const uint8_t idx = 4;
		uint8_t r[16];

		memset(r, 0, sizeof(r));
		tx_budget = read_lens[k];
		i2c_transfer7(I2C1, SLAVE_ADDR, &idx, 1, r, read_lens[k]);
		while (I2C_SR2(I2C1) & I2C_SR2_BUSY) {
			continue;
		}
		if (memcmp(r, &w[1], read_lens[k]) == 0 && tx_budget == 0) {
			results.read_ok |= 1U << k;
		}
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_I2C1);
	rcc_periph_clock_enable(RCC_I2C2);
	led_off();
	led_setup();

	results.bus = find_bus();
	if (results.bus != BUS_NONE) {
		test_speeds();
	}
	if (results.bus == BUS_PULLUPS) {
		test_slave();
	}

	results.pass = (results.bus == BUS_NONE ||
			(results.nack_ok == (1U << NSPEED) - 1 &&
			 results.speed_ok == (1U << NSPEED) - 1)) &&
		       (!results.wired || (results.write_ok &&
					   results.read_ok == (1U << NREAD) - 1 &&
					   !results.slave_err));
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
