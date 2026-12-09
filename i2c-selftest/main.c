/*
 * I2C self-test for the libopencm3 STM32H5 I2C support.
 *
 * Master: I2C1 on PB6 (SCL) / PB7 (SDA), internal pull-ups.
 * Slave:  I2C2 on PB3 (SCL) / PB4 (SDA), address 0x3C, interrupt driven.
 *
 * Part 1 needs no wiring: I2C1 addresses an absent device at 100 kHz and
 * 400 kHz from several kernel clocks. It must see the NACK and STOP, and
 * the SCL rate is measured by timing the clock edges on PB6.
 *
 * Part 2 needs two wires, PB6-PB3 and PB7-PB4. I2C1 writes to the I2C2
 * slave with i2c_transfer7(), and reads back through a register index
 * with a repeated start. Skipped if nothing answers at 0x3C.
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
#define I2C_ISR_DIR	(1U << 16)	/* not in the common header */
#define I2C_OAR1_OA1EN	(1U << 15)	/* not in the common header */

static const struct {
	uint8_t clksel;
	enum i2c_speeds speed;
	uint32_t hz;
} speed_cases[] = {
	{ RCC_CCIPR4_I2CSEL_HSI, i2c_speed_sm_100k, 100000 },
	{ RCC_CCIPR4_I2CSEL_HSI, i2c_speed_fm_400k, 400000 },
	{ RCC_CCIPR4_I2CSEL_CSI, i2c_speed_sm_100k, 100000 },
	{ RCC_CCIPR4_I2CSEL_PLL3R, i2c_speed_sm_100k, 100000 },
	{ RCC_CCIPR4_I2CSEL_PLL3R, i2c_speed_fm_400k, 400000 },
};
#define NSPEED (sizeof(speed_cases) / sizeof(speed_cases[0]))

struct results {
	uint32_t kernel_hz[NSPEED];	/* rcc_get_i2c_clk_freq() */
	uint32_t scl_hz[NSPEED];	/* measured on PB6 */
	uint32_t scl_edges[NSPEED];	/* rising edges seen: 9 expected */
	uint32_t nack_ok;		/* bit per case: NACKF and STOPF seen */
	uint32_t speed_ok;		/* bit per case: SCL rate in range */
	uint32_t wired;			/* the slave answered */
	uint32_t write_ok, read_ok;
	uint32_t slave_rx, slave_tx;	/* bytes moved by the slave ISR */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

/* Slave: byte 0 of a write sets the index, later bytes fill regs[]. */
static volatile uint8_t regs[32];
static volatile uint8_t reg_index;
static volatile bool first_byte;

void i2c2_ev_isr(void)
{
	const uint32_t isr = I2C_ISR(I2C2);

	if (isr & I2C_ISR_ADDR) {
		first_byte = true;
		if (isr & I2C_ISR_DIR) {
			I2C_ISR(I2C2) |= I2C_ISR_TXE;	/* flush TXDR */
		}
		I2C_ICR(I2C2) = I2C_ICR_ADDRCF;
	}
	if (isr & I2C_ISR_RXNE) {
		const uint8_t b = I2C_RXDR(I2C2);

		if (first_byte) {
			reg_index = b;
			first_byte = false;
		} else {
			regs[reg_index++ % sizeof(regs)] = b;
		}
		results.slave_rx++;
	}
	if (isr & I2C_ISR_TXIS) {
		I2C_TXDR(I2C2) = regs[reg_index++ % sizeof(regs)];
		results.slave_tx++;
	}
	if (isr & I2C_ISR_NACKF) {
		I2C_ICR(I2C2) = I2C_ICR_NACKCF;	/* master's NACK ends a read */
	}
	if (isr & I2C_ISR_STOPF) {
		I2C_ICR(I2C2) = I2C_ICR_STOPCF;
	}
}

static void pins_od(uint32_t port, uint16_t pins, uint8_t af)
{
	gpio_mode_setup(port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);
	gpio_set_output_options(port, GPIO_OTYPE_OD, GPIO_OSPEED_2MHZ, pins);
	gpio_set_af(port, af, pins);
}

static void i2c_setup(uint32_t i2c, uint8_t clksel, enum i2c_speeds speed)
{
	i2c_peripheral_disable(i2c);
	rcc_set_peripheral_clk_sel(i2c, clksel);
	i2c_enable_analog_filter(i2c);
	i2c_set_digital_filter(i2c, 0);
	i2c_set_speed(i2c, speed, rcc_get_i2c_clk_freq(i2c) / 1000000);
	i2c_enable_stretching(i2c);
	i2c_set_7bit_addr_mode(i2c);
	i2c_peripheral_enable(i2c);
}

/*
 * Address a device with no data and AUTOEND, watching PB6 for SCL rising
 * edges. Returns true if the address was acknowledged.
 */
static bool probe(uint8_t addr, uint32_t *edges, uint32_t *hz, bool *stopped)
{
	const uint32_t timeout = rcc_ahb_frequency / 500;	/* 2 ms */
	uint32_t first = 0, last = 0, n = 0;
	bool level = gpio_get(GPIOB, GPIO6);

	I2C_ICR(I2C1) = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
	I2C_CR2(I2C1) = (uint32_t)addr << 1 | I2C_CR2_AUTOEND;
	I2C_CR2(I2C1) |= I2C_CR2_START;

	const uint32_t start = dwt_read_cycle_counter();
	uint32_t now;

	do {
		now = dwt_read_cycle_counter();
		const bool l = gpio_get(GPIOB, GPIO6);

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
	} while (!(I2C_ISR(I2C1) & I2C_ISR_STOPF) && now - start < timeout);

	const uint32_t isr = I2C_ISR(I2C1);

	*stopped = isr & I2C_ISR_STOPF;
	*edges = n;
	*hz = n > 1 ? (uint32_t)((uint64_t)rcc_ahb_frequency * ((n < 9 ? n : 9) - 1) /
				 (last - first)) : 0;
	I2C_ICR(I2C1) = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
	return *stopped && !(isr & I2C_ISR_NACKF);
}

static void test_speeds(void)
{
	pins_od(GPIOB, GPIO6 | GPIO7, GPIO_AF4);
	for (unsigned c = 0; c < NSPEED; c++) {
		uint32_t edges, hz;
		bool stopped;

		i2c_setup(I2C1, speed_cases[c].clksel, speed_cases[c].speed);
		results.kernel_hz[c] = rcc_get_i2c_clk_freq(I2C1);
		const bool acked = probe(ABSENT_ADDR, &edges, &hz, &stopped);

		results.scl_edges[c] = edges;
		results.scl_hz[c] = hz;
		/* 9 clocks for address and NACK, then SCL rises for the STOP. */
		if (!acked && stopped && edges == 10) {
			results.nack_ok |= 1U << c;
		}
		/*
		 * Weak internal pull-ups slow the rising edges (-25%), and the
		 * common i2c_set_speed() timings run about 5-11% fast (+15%).
		 */
		if (hz <= speed_cases[c].hz * 115 / 100 &&
		    hz >= speed_cases[c].hz * 75 / 100) {
			results.speed_ok |= 1U << c;
		}
	}
}

static void test_slave(void)
{
	uint32_t edges, hz;
	bool stopped;

	pins_od(GPIOB, GPIO3 | GPIO4, GPIO_AF8);
	i2c_setup(I2C2, RCC_CCIPR4_I2CSEL_HSI, i2c_speed_sm_100k);
	i2c_peripheral_disable(I2C2);
	I2C_OAR1(I2C2) = 0;
	I2C_OAR1(I2C2) = (uint32_t)SLAVE_ADDR << 1 | I2C_OAR1_OA1EN;
	I2C_CR1(I2C2) |= I2C_CR1_ADDRIE | I2C_CR1_RXIE | I2C_CR1_TXIE |
			 I2C_CR1_STOPIE | I2C_CR1_NACKIE;
	i2c_peripheral_enable(I2C2);
	nvic_enable_irq(NVIC_I2C2_EV_IRQ);

	i2c_setup(I2C1, RCC_CCIPR4_I2CSEL_HSI, i2c_speed_sm_100k);
	results.wired = probe(SLAVE_ADDR, &edges, &hz, &stopped);
	if (!results.wired) {
		return;
	}

	/* Write: register index 4, then 16 bytes. */
	uint8_t w[17] = { 4 };

	for (unsigned i = 1; i < sizeof(w); i++) {
		w[i] = (uint8_t)(0xA0 + i);
	}
	i2c_transfer7(I2C1, SLAVE_ADDR, w, sizeof(w), NULL, 0);
	while (i2c_busy(I2C1)) {
		continue;
	}
	results.write_ok = true;
	for (unsigned i = 1; i < sizeof(w); i++) {
		results.write_ok &= regs[3 + i] == w[i];
	}

	/* Read back from index 4 with a repeated start. */
	uint8_t idx = 4, r[16];

	memset(r, 0, sizeof(r));
	i2c_transfer7(I2C1, SLAVE_ADDR, &idx, 1, r, sizeof(r));
	while (i2c_busy(I2C1)) {
		continue;
	}
	results.read_ok = memcmp(r, &w[1], sizeof(r)) == 0;
}

int main(void)
{
	struct rcc_clock_config config = rcc_hse_8mhz_250mhz;

	/* PLL2 R at 40 MHz as an I2C kernel clock (PLL3 R on bigger parts). */
	config.pll2 = (struct rcc_pll) {
		.pll_source = RCC_PLLCFGR_PLLSRC_HSE,
		.divm = 2, .divn = 50, .divr = 5,
	};
	rcc_clock_setup_pll(&config);
	dwt_enable_cycle_counter();
	rcc_osc_on(RCC_CSI);
	rcc_wait_for_osc_ready(RCC_CSI);

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_I2C1);
	rcc_periph_clock_enable(RCC_I2C2);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_speeds();
	test_slave();

	results.pass = results.nack_ok == (1U << NSPEED) - 1 &&
		       results.speed_ok == (1U << NSPEED) - 1 &&
		       (!results.wired || (results.write_ok && results.read_ok));
	results.done = 1;

	gpio_set(LED_PORT, LED_PIN);
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (dwt_read_cycle_counter() - start < rcc_ahb_frequency / 20) {
				continue;
			}
			gpio_toggle(LED_PORT, LED_PIN);
		}
	}
}
