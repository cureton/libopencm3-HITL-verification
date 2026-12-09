/*
 * I3C self-test for the libopencm3 STM32H5 I3C support.
 *
 * Controller: I3C1 on PB6 (SCL) / PB7 (SDA). Target: I3C2 on PB3 (SCL) /
 * PB4 (SDA), interrupt driven. Both on HSI (32 MHz) as kernel clock, with
 * the GPIO pull-ups on the lines.
 *
 * Part 1, no wiring needed (I3C2 off): ENTDAA, private writes with and
 * without the arbitrable header and a legacy I2C write all find nobody,
 * and fail with the expected errors.
 *
 * Part 2, with two wires, PB6-PB3 and PB7-PB4 (detected):
 *  - ENTDAA assigns I3C2 a dynamic address; its ID, BCR and DCR, and
 *    GETPID/GETBCR/GETDCR read back the same;
 *  - private writes and reads of 20 bytes at 1, 4 and 8 MHz push-pull SCL,
 *    with the time taken; a read the target ends early, and one the
 *    controller ends early;
 *  - an IBI with a 1-byte payload;
 *  - RSTDAA, ENEC enabling hot-join (off at first: a target with hot-join
 *    enabled only takes part in ENTDAA after its hot-join request), a
 *    hot-join request, and a new ENTDAA;
 *  - legacy I2C write and read (no arbitrable header) to I2C2 as a slave at
 *    0x3C on the same pins.
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/i2c.h>
#include <libopencm3/stm32/i3c.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

#define DA1		0x32
#define DA2		0x33
#define I2C_SLAVE	0x3C
#define NSPEED		3
#define LEN		20

enum {
	OK_NOBODY, OK_ENTDAA, OK_GET, OK_XFER, OK_EARLY, OK_IBI, OK_HOTJOIN,
	OK_I2C, NOK
};

struct results {
	uint32_t wired;
	int32_t none_entdaa, none_priv_arb, none_priv_noarb, none_i2c;
	uint32_t timingr0, timingr1;
	int32_t entdaa;
	uint8_t ids[8];
	uint32_t target_devr0;
	int32_t getpid, getbcr, getdcr;
	uint8_t pid[6], bcr, dcr;
	int32_t wr[NSPEED], rd[NSPEED];
	uint32_t wr_ok, rd_ok;			/* bit per speed */
	uint32_t wr_us_x10[NSPEED], rd_us_x10[NSPEED];
	int32_t early_tgt, early_ctl;
	uint32_t early_sr_ctl, early_xdcnt_tgt;
	int32_t ibi;
	uint32_t ibi_addr, ibi_payload, ibi_end;
	int32_t rstdaa;
	uint32_t daval_after_rstdaa;
	int32_t enec;
	uint32_t hjen, hj_seen;
	int32_t entdaa2;
	uint32_t da2;
	int32_t i2c_wr, i2c_rd;
	uint32_t i2c_match;
	uint32_t target_err;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

/* Target (I3C2) state, served by its event interrupt. */
static volatile uint8_t t_rx[64], t_tx[64];
static volatile uint32_t t_rx_n, t_tx_n, t_tx_i, t_fcf, t_sr, t_dau, t_ibiend;

/* I2C2 slave. */
static volatile uint8_t s_regs[16], s_index;
static volatile bool s_first;

static uint32_t cycles_per_us(void)
{
	return rcc_ahb_frequency / 1000000U;
}

static void delay_us(uint32_t us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (dwt_read_cycle_counter() - start < us * cycles_per_us()) {
		continue;
	}
}

void i3c2_ev_isr(void)
{
	const uint32_t evr = I3C_EVR(I3C2);

	while (I3C_EVR(I3C2) & I3C_EVR_RXFNEF) {
		const uint8_t b = i3c_get_data(I3C2);

		if (t_rx_n < sizeof(t_rx)) {
			t_rx[t_rx_n++] = b;
		}
	}
	if ((I3C_IER(I3C2) & I3C_IER_TXFNFIE) && (evr & I3C_EVR_TXFNFF)) {
		if (t_tx_i < t_tx_n) {
			i3c_send_data(I3C2, t_tx[t_tx_i++]);
		}
		if (t_tx_i >= t_tx_n) {
			i3c_disable_interrupts(I3C2, I3C_IER_TXFNFIE);
		}
	}
	if (evr & I3C_EVR_FCF) {
		t_sr = I3C_SR(I3C2);
		t_fcf++;
		i3c_clear_events(I3C2, I3C_EVR_FCF);
	}
	if (evr & I3C_EVR_DAUPDF) {
		t_dau++;
		i3c_clear_events(I3C2, I3C_EVR_DAUPDF);
	}
	if (evr & I3C_EVR_IBIENDF) {
		t_ibiend++;
		i3c_clear_events(I3C2, I3C_EVR_IBIENDF);
	}
	if (evr & I3C_EVR_ERRF) {
		results.target_err = I3C_SER(I3C2) | 0x10000U;
		i3c_clear_events(I3C2, I3C_EVR_ERRF);
	}
	/* Events served by the hardware alone. */
	i3c_clear_events(I3C2, evr & (I3C_EVR_GETF | I3C_EVR_STAF | I3C_EVR_INTUPDF |
				      I3C_EVR_RSTF | I3C_EVR_MWLUPDF | I3C_EVR_MRLUPDF |
				      I3C_EVR_ASUPDF | I3C_EVR_RXTGTENDF));
}

void i2c2_ev_isr(void)
{
	const uint32_t isr = I2C_ISR(I2C2);

	if (isr & I2C_ISR_ADDR) {
		s_first = true;
		if (isr & I2C_ISR_DIR_READ) {
			I2C_ISR(I2C2) |= I2C_ISR_TXE;
		}
		I2C_ICR(I2C2) = I2C_ICR_ADDRCF;
	}
	if (isr & I2C_ISR_RXNE) {
		const uint8_t b = I2C_RXDR(I2C2);

		if (s_first) {
			s_index = b;
			s_first = false;
		} else {
			s_regs[s_index++ % sizeof(s_regs)] = b;
		}
	}
	if (isr & I2C_ISR_TXIS) {
		I2C_TXDR(I2C2) = s_regs[s_index++ % sizeof(s_regs)];
	}
	if (isr & I2C_ISR_NACKF) {
		I2C_ICR(I2C2) = I2C_ICR_NACKCF;
	}
	if (isr & I2C_ISR_STOPF) {
		I2C_ICR(I2C2) = I2C_ICR_STOPCF;
	}
}

static void pins_af(uint16_t pins, uint8_t af)
{
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);
	gpio_set_output_options(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, pins);
	gpio_set_af(GPIOB, af, pins);
}

/* PB3 driven, PB6 follows it with its pull the other way: wired. */
static bool detect_wires(void)
{
	bool ok = true;

	gpio_mode_setup(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO3 | GPIO4);
	for (int v = 0; v < 2; v++) {
		if (v) {
			gpio_set(GPIOB, GPIO3 | GPIO4);
		} else {
			gpio_clear(GPIOB, GPIO3 | GPIO4);
		}
		gpio_mode_setup(GPIOB, GPIO_MODE_INPUT, v ? GPIO_PUPD_PULLDOWN : GPIO_PUPD_PULLUP,
				GPIO6 | GPIO7);
		delay_us(50);
		const uint16_t in = gpio_get(GPIOB, GPIO6 | GPIO7);

		ok &= v ? in == (GPIO6 | GPIO7) : in == 0;
	}
	gpio_mode_setup(GPIOB, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO3 | GPIO4 | GPIO6 | GPIO7);
	return ok;
}

static bool controller_timing(uint32_t pp_hz, uint32_t od_hz)
{
	i3c_disable(I3C1);
	const bool ok = i3c_controller_set_timing(I3C1, rcc_get_i3c_clk_freq(I3C1), pp_hz,
						  od_hz, 100000);
	i3c_enable(I3C1);
	return ok;
}

static void controller_setup(void)
{
	rcc_periph_reset_pulse(RST_I3C1);
	rcc_set_peripheral_clk_sel(I3C1, RCC_CCIPR4_I3CSEL_HSI);
	pins_af(GPIO6 | GPIO7, GPIO_AF3);
	i3c_set_controller(I3C1);
	i3c_controller_set_timing(I3C1, rcc_get_i3c_clk_freq(I3C1), 1000000, 200000, 100000);
	results.timingr0 = I3C_TIMINGR0(I3C1);
	results.timingr1 = I3C_TIMINGR1(I3C1);
	i3c_set_own_dynamic_address(I3C1, 0x10);
	i3c_controller_set_target(I3C1, 1, DA1, I3C_DEVRX_IBIACK | I3C_DEVRX_IBIDEN);
	I3C_CFGR(I3C1) |= I3C_CFGR_HJACK;
	i3c_enable(I3C1);
}

static void target_setup(void)
{
	rcc_periph_reset_pulse(RST_I3C2);
	rcc_set_peripheral_clk_sel(I3C2, RCC_CCIPR4_I3CSEL_HSI);
	pins_af(GPIO3 | GPIO4, GPIO_AF3);
	i3c_set_target(I3C2);
	i3c_target_set_timing(I3C2, rcc_get_i3c_clk_freq(I3C2));
	/* ST's MIPI manufacturer ID, fixed ID type, instance 5. */
	i3c_target_set_characteristics(I3C2, I3C_BCR_BCR2, 0x00,
				       (0x0104U << I3C_EPIDR_MIPIMID_SHIFT) |
				       (5U << I3C_EPIDR_MIPIID_SHIFT));
	i3c_target_set_requests(I3C2, I3C_DEVR0_IBIEN);
	i3c_target_set_max_lengths(I3C2, 64, 64, 1);
	i3c_enable_interrupts(I3C2, I3C_IER_RXFNEIE | I3C_IER_FCIE | I3C_IER_DAUPDIE |
			      I3C_IER_IBIENDIE | I3C_IER_ERRIE | I3C_IER_GETIE |
			      I3C_IER_STAIE | I3C_IER_INTUPDIE | I3C_IER_RSTIE);
	nvic_enable_irq(NVIC_I3C2_EV_IRQ);
	i3c_enable(I3C2);
}

static bool wait_count(volatile uint32_t *v, uint32_t want, uint32_t us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (*v < want) {
		if (dwt_read_cycle_counter() - start > us * cycles_per_us()) {
			return false;
		}
	}
	return true;
}

static void test_nobody(void)
{
	static const uint8_t d[2] = { 1, 2 };
	static const uint8_t a = DA1;

	results.none_entdaa = i3c_entdaa(I3C1, &a, 1, NULL);
	results.none_priv_arb = i3c_private_write(I3C1, DA1, d, 2);
	i3c_disable(I3C1);
	I3C_CFGR(I3C1) |= I3C_CFGR_NOARBH;
	i3c_enable(I3C1);
	results.none_priv_noarb = i3c_private_write(I3C1, DA1, d, 2);
	results.none_i2c = i3c_i2c_write(I3C1, 0x50, d, 2);
	i3c_disable(I3C1);
	I3C_CFGR(I3C1) &= ~I3C_CFGR_NOARBH;
	i3c_enable(I3C1);

	const uint32_t ce2 = I3C_SER_PERR | I3C_SER_CODERR_CE2;

	if (results.none_entdaa == -(int32_t)ce2 && results.none_priv_arb == -(int32_t)ce2 &&
	    results.none_priv_noarb == -(int32_t)I3C_SER_ANACK &&
	    results.none_i2c == -(int32_t)I3C_SER_ANACK) {
		results.ok |= 1U << OK_NOBODY;
	}
}

static void test_entdaa(void)
{
	static const uint8_t a = DA1;
	uint8_t ids[1][8];
	uint8_t da;

	results.entdaa = i3c_entdaa(I3C1, &a, 1, ids);
	memcpy((void *)results.ids, ids[0], 8);
	wait_count(&t_dau, 1, 1000);
	results.target_devr0 = I3C_DEVR0(I3C2);
	if (results.entdaa == 1 && i3c_target_get_dynamic_address(I3C2, &da) && da == DA1 &&
	    (ids[0][6] & I3C_BCR_BCR2) && ids[0][7] == 0x00) {
		results.ok |= 1U << OK_ENTDAA;
	}

	uint8_t pid[6], bcr = 0, dcr = 0xFF;

	results.getpid = i3c_ccc_direct_read(I3C1, I3C_CCC_GETPID, DA1, pid, 6);
	results.getbcr = i3c_ccc_direct_read(I3C1, I3C_CCC_GETBCR, DA1, &bcr, 1);
	results.getdcr = i3c_ccc_direct_read(I3C1, I3C_CCC_GETDCR, DA1, &dcr, 1);
	memcpy((void *)results.pid, pid, 6);
	results.bcr = bcr;
	results.dcr = dcr;
	if (results.getpid == 6 && results.getbcr == 1 && results.getdcr == 1 &&
	    !memcmp(pid, ids[0], 6) && bcr == ids[0][6] && dcr == ids[0][7]) {
		results.ok |= 1U << OK_GET;
	}
}

static uint32_t us_x10_since(uint32_t start)
{
	return (dwt_read_cycle_counter() - start) * 10U / cycles_per_us();
}

static void test_transfers(void)
{
	static const struct {
		uint32_t pp, od;
	} speed[NSPEED] = { { 1000000, 200000 }, { 4000000, 500000 }, { 8000000, 500000 } };
	uint8_t out[LEN], in[LEN];

	for (unsigned s = 0; s < NSPEED; s++) {
		controller_timing(speed[s].pp, speed[s].od);

		for (unsigned i = 0; i < LEN; i++) {
			out[i] = (uint8_t)(0x40 + s * 0x20 + i);
		}
		t_rx_n = 0;
		t_fcf = 0;
		uint32_t t = dwt_read_cycle_counter();

		results.wr[s] = i3c_private_write(I3C1, DA1, out, LEN);
		results.wr_us_x10[s] = us_x10_since(t);
		wait_count(&t_fcf, 1, 1000);
		if (results.wr[s] == LEN && t_rx_n == LEN && !memcmp(out, (void *)t_rx, LEN)) {
			results.wr_ok |= 1U << s;
		}

		for (unsigned i = 0; i < LEN; i++) {
			t_tx[i] = (uint8_t)(0x90 + s * 0x10 + i);
		}
		t_tx_n = LEN;
		t_tx_i = 0;
		t_fcf = 0;
		i3c_target_prepare_read(I3C2, LEN);
		i3c_enable_interrupts(I3C2, I3C_IER_TXFNFIE);
		delay_us(20);
		memset(in, 0, sizeof(in));
		t = dwt_read_cycle_counter();
		results.rd[s] = i3c_private_read(I3C1, DA1, in, LEN);
		results.rd_us_x10[s] = us_x10_since(t);
		wait_count(&t_fcf, 1, 1000);
		if (results.rd[s] == LEN && !memcmp(in, (void *)t_tx, LEN)) {
			results.rd_ok |= 1U << s;
		}
	}
	if (results.wr_ok == (1U << NSPEED) - 1 && results.rd_ok == (1U << NSPEED) - 1) {
		results.ok |= 1U << OK_XFER;
	}
	controller_timing(1000000, 200000);

	/* The target has 5 bytes; the controller asks for 10. */
	uint8_t buf[10];

	for (unsigned i = 0; i < 5; i++) {
		t_tx[i] = (uint8_t)(0xE0 + i);
	}
	t_tx_n = 5;
	t_tx_i = 0;
	i3c_target_prepare_read(I3C2, 5);
	i3c_enable_interrupts(I3C2, I3C_IER_TXFNFIE);
	delay_us(20);
	results.early_tgt = i3c_private_read(I3C1, DA1, buf, 10);
	results.early_sr_ctl = I3C_SR(I3C1);

	/* The target has 10 bytes; the controller takes 4. */
	for (unsigned i = 0; i < 10; i++) {
		t_tx[i] = (uint8_t)(0xF0 + i);
	}
	t_tx_n = 10;
	t_tx_i = 0;
	t_fcf = 0;
	i3c_target_prepare_read(I3C2, 10);
	i3c_enable_interrupts(I3C2, I3C_IER_TXFNFIE);
	delay_us(20);
	results.early_ctl = i3c_private_read(I3C1, DA1, buf, 4);
	wait_count(&t_fcf, 1, 1000);
	results.early_xdcnt_tgt = t_sr & I3C_SR_XDCNT_MASK;
	i3c_disable_interrupts(I3C2, I3C_IER_TXFNFIE);
	I3C_CFGR(I3C2) |= I3C_CFGR_TXFLUSH;

	if (results.early_tgt == 5 && (results.early_sr_ctl & I3C_SR_ABT) &&
	    results.early_ctl == 4 && buf[3] == 0xF3 && results.early_xdcnt_tgt == 4) {
		results.ok |= 1U << OK_EARLY;
	}
}

static void test_ibi(void)
{
	uint8_t addr = 0;
	uint32_t payload = 0;
	const uint32_t start = dwt_read_cycle_counter();

	t_ibiend = 0;
	i3c_target_send_ibi(I3C2, 0xA5, 1);
	results.ibi = -1;
	while (results.ibi < 0 && dwt_read_cycle_counter() - start < 10000 * cycles_per_us()) {
		results.ibi = i3c_controller_get_ibi(I3C1, &addr, &payload);
	}
	wait_count(&t_ibiend, 1, 1000);
	results.ibi_addr = addr;
	results.ibi_payload = payload;
	results.ibi_end = t_ibiend;
	if (results.ibi == 1 && addr == DA1 && (payload & 0xFF) == 0xA5 && t_ibiend == 1) {
		results.ok |= 1U << OK_IBI;
	}
}

static void test_hotjoin(void)
{
	static const uint8_t a = DA2;
	static const uint8_t enec = I3C_CCC_EVENT_HJ;
	uint8_t da;

	t_dau = 0;
	results.rstdaa = i3c_ccc_broadcast(I3C1, I3C_CCC_RSTDAA_BC, NULL, 0);
	wait_count(&t_dau, 1, 1000);
	results.daval_after_rstdaa = i3c_target_get_dynamic_address(I3C2, &da);

	/* The target starts with hot-join disabled; ENEC enables it. */
	results.enec = i3c_ccc_broadcast(I3C1, I3C_CCC_ENEC_BC, &enec, 1);
	delay_us(100);
	results.hjen = !!(I3C_DEVR0(I3C2) & I3C_DEVR0_HJEN);

	i3c_target_send_hot_join(I3C2);
	const uint32_t start = dwt_read_cycle_counter();

	while (!(i3c_get_events(I3C1) & I3C_EVR_HJF) &&
	       dwt_read_cycle_counter() - start < 10000 * cycles_per_us()) {
		continue;
	}
	results.hj_seen = !!(i3c_get_events(I3C1) & I3C_EVR_HJF);
	i3c_clear_events(I3C1, I3C_EVR_HJF);

	t_dau = 0;
	results.entdaa2 = i3c_entdaa(I3C1, &a, 1, NULL);
	wait_count(&t_dau, 1, 1000);
	results.da2 = i3c_target_get_dynamic_address(I3C2, &da) ? da : 0xFF;
	if (results.rstdaa == 0 && !results.daval_after_rstdaa && results.enec == 1 &&
	    results.hjen && results.hj_seen &&
	    results.entdaa2 == 1 && results.da2 == DA2) {
		results.ok |= 1U << OK_HOTJOIN;
	}
}

static void test_i2c(void)
{
	static const uint8_t wr[5] = { 4, 0x11, 0x22, 0x33, 0x44 };
	uint8_t rd[4];
	static const uint8_t idx = 4;

	/* I2C2 takes PB3/PB4 from I3C2. */
	i3c_disable(I3C2);
	nvic_disable_irq(NVIC_I3C2_EV_IRQ);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO3 | GPIO4);
	gpio_set_output_options(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_2MHZ, GPIO3 | GPIO4);
	gpio_set_af(GPIOB, GPIO_AF8, GPIO3 | GPIO4);
	rcc_periph_clock_enable(RCC_I2C2);
	i2c_peripheral_disable(I2C2);
	rcc_set_peripheral_clk_sel(I2C2, RCC_CCIPR4_I2CSEL_HSI);
	i2c_enable_analog_filter(I2C2);
	i2c_set_speed(I2C2, i2c_speed_sm_100k, rcc_get_i2c_clk_freq(I2C2) / 1000000);
	i2c_enable_stretching(I2C2);
	I2C_OAR1(I2C2) = 0;
	I2C_OAR1(I2C2) = (uint32_t)I2C_SLAVE << 1 | I2C_OAR1_OA1EN_ENABLE;
	I2C_CR1(I2C2) |= I2C_CR1_ADDRIE | I2C_CR1_RXIE | I2C_CR1_TXIE |
			 I2C_CR1_NACKIE | I2C_CR1_STOPIE;
	i2c_peripheral_enable(I2C2);
	nvic_enable_irq(NVIC_I2C2_EV_IRQ);

	/* An I2C device doesn't acknowledge the I3C broadcast header. */
	i3c_disable(I3C1);
	I3C_CFGR(I3C1) |= I3C_CFGR_NOARBH;
	i3c_enable(I3C1);
	results.i2c_wr = i3c_i2c_write(I3C1, I2C_SLAVE, wr, sizeof(wr));
	delay_us(200);
	results.i2c_rd = i3c_i2c_write(I3C1, I2C_SLAVE, &idx, 1);
	if (results.i2c_rd == 1) {
		results.i2c_rd = i3c_i2c_read(I3C1, I2C_SLAVE, rd, sizeof(rd));
	}
	results.i2c_match = !memcmp(rd, wr + 1, 4) && s_regs[4] == 0x11 && s_regs[7] == 0x44;
	if (results.i2c_wr == 5 && results.i2c_rd == 4 && results.i2c_match) {
		results.ok |= 1U << OK_I2C;
	}
	nvic_disable_irq(NVIC_I2C2_EV_IRQ);
	i2c_peripheral_disable(I2C2);
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_I3C1);
	rcc_periph_clock_enable(RCC_I3C2);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	results.wired = detect_wires();
	controller_setup();
	test_nobody();

	if (results.wired) {
		target_setup();
		delay_us(100);
		test_entdaa();
		test_transfers();
		test_ibi();
		test_hotjoin();
		test_i2c();
	}

	const uint32_t need = results.wired ? (1U << NOK) - 1 : 1U << OK_NOBODY;

	results.pass = (results.ok & need) == need;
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
