/*
 * SPI self-test for the libopencm3 STM32F4 SPI support on the STM32F446.
 *
 * Master: SPI1 on PA5 (SCK) / PA6 (MISO) / PA7 (MOSI).
 * Slave:  SPI2 on PB13 (SCK) / PC2 (MISO) / PB15 (MOSI), software NSS
 *         (not PB14 for MISO: that is LD3, the red LED).
 *
 * Part 1 needs no wiring:
 *  - SCK rate of SPI1-SPI4 for several baud rate prescalers, timed over a
 *    256-frame transfer with the cycle counter, against
 *    rcc_get_spi_clk_freq() / prescaler. A master needs no pins to clock.
 *  - Frames per call: one spi_xfer() / spi_send() must put exactly one frame
 *    on the wire (timed at a slow SCK).
 *  - The receive path, with MISO pulled up and then down.
 *
 * Part 2 needs three wires, PA5-PB13, PA6-PC2 and PA7-PB15: SPI1 exchanges
 * frames with SPI2 in each SPI mode, 8/16-bit frames, MSB and LSB first,
 * and with hardware CRC (spi_enable_crc(), spi_set_next_tx_from_crc()):
 * matching polynomials must give no CRC error, different ones must give
 * one on both sides. Both directions are checked. Skipped if the wires
 * aren't found.
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * run parts pass and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/spi.h>
#include "board.h"

#define NFRAMES		256	/* rate measurement */
#define NWIRED		16	/* frames per wired case */

static const struct clk_case {
	uint32_t spi;
	uint32_t br;
	uint16_t div;
	bool apb2;		/* expected kernel clock: APB2 or APB1 */
} clk_cases[] = {
	{ SPI1, SPI_CR1_BAUDRATE_FPCLK_DIV_64, 64, true },
	{ SPI1, SPI_CR1_BAUDRATE_FPCLK_DIV_8, 8, true },
	{ SPI2, SPI_CR1_BAUDRATE_FPCLK_DIV_4, 4, false },
	{ SPI2, SPI_CR1_BAUDRATE_FPCLK_DIV_32, 32, false },
	{ SPI3, SPI_CR1_BAUDRATE_FPCLK_DIV_16, 16, false },
	{ SPI4, SPI_CR1_BAUDRATE_FPCLK_DIV_16, 16, true },
	{ SPI4, SPI_CR1_BAUDRATE_FPCLK_DIV_128, 128, true },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

static const struct wired_case {
	uint8_t dsize;		/* bits: 8 or 16 */
	uint8_t mode;
	bool lsb;
	uint8_t crc;		/* 0 none, 1 matching polynomials, 2 different */
} wired_cases[] = {
	{ 8, 0, false, 0 },
	{ 8, 1, false, 0 },
	{ 8, 2, false, 0 },
	{ 8, 3, false, 0 },
	{ 8, 0, true, 0 },
	{ 16, 0, false, 0 },
	{ 16, 3, true, 0 },
	{ 8, 0, false, 1 },
	{ 16, 1, false, 1 },
	{ 8, 0, false, 2 },
};
#define NWCASE (sizeof(wired_cases) / sizeof(wired_cases[0]))

struct results {
	uint32_t kernel_hz[NCLK];	/* rcc_get_spi_clk_freq() */
	uint32_t sck_hz[NCLK];		/* measured */
	uint32_t clk_ok;		/* bit per case */
	uint32_t frames[2];		/* spi_xfer(), spi_send() */
	uint32_t frames_ok;		/* bit per call */
	uint32_t pull_rx[2];		/* MISO pulled up, then down */
	uint32_t pull_ok;
	uint32_t wired;			/* bit per wire found */
	uint32_t wired_ok;		/* bit per case */
	uint32_t case_frame[NWCASE];	/* first bad frame, 0xFF none, 0x1xx flags */
	uint32_t case_got[NWCASE];	/* master got << 16 | slave got */
	uint32_t case_sr[NWCASE];	/* master SR << 16 | slave SR at the end */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void spi_reset(uint32_t spi)
{
	switch (spi) {
	case SPI1:
		rcc_periph_reset_pulse(RST_SPI1);
		break;
	case SPI2:
		rcc_periph_reset_pulse(RST_SPI2);
		break;
	case SPI3:
		rcc_periph_reset_pulse(RST_SPI3);
		break;
	default:
		rcc_periph_reset_pulse(RST_SPI4);
		break;
	}
}

static void spi_af_pins(void)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO5 | GPIO6 | GPIO7);
	gpio_set_output_options(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, GPIO5 | GPIO7);
	gpio_set_af(GPIOA, GPIO_AF5, GPIO5 | GPIO6 | GPIO7);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO13 | GPIO15);
	gpio_set_af(GPIOB, GPIO_AF5, GPIO13 | GPIO15);
	gpio_mode_setup(GPIOC, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO2);
	gpio_set_output_options(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, GPIO2);
	gpio_set_af(GPIOC, GPIO_AF5, GPIO2);
}

/* Master with software NSS held high, so it needs no NSS pin. */
static void master_init(uint32_t spi, uint32_t br, uint32_t cpol, uint32_t cpha,
			uint32_t dff, uint32_t lsb)
{
	spi_init_master(spi, br, cpol, cpha, dff, lsb);
	spi_enable_software_slave_management(spi);
	spi_set_nss_high(spi);
}

/*
 * SCK rate: time a 256-frame, 8-bit transfer, written as fast as TXE
 * allows, until BSY clears. 0 if it doesn't finish within 50 ms.
 */
static uint32_t measure_sck(const struct clk_case *c)
{
	spi_reset(c->spi);
	master_init(c->spi, c->br, SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE,
		    SPI_CR1_CPHA_CLK_TRANSITION_1, SPI_CR1_DFF_8BIT, SPI_CR1_MSBFIRST);
	spi_enable(c->spi);

	const uint32_t limit = rcc_ahb_frequency / 20;
	const uint32_t start = dwt_read_cycle_counter();

	for (unsigned i = 0; i < NFRAMES; i++) {
		while (!(SPI_SR(c->spi) & SPI_SR_TXE)) {
			if (cycles_since(start) > limit) {
				spi_reset(c->spi);
				return 0;
			}
		}
		SPI_DR(c->spi) = (uint8_t)i;
	}
	while (!(SPI_SR(c->spi) & SPI_SR_TXE) || (SPI_SR(c->spi) & SPI_SR_BSY)) {
		if (cycles_since(start) > limit) {
			spi_reset(c->spi);
			return 0;
		}
	}
	const uint32_t cycles = cycles_since(start);

	spi_reset(c->spi);
	return (uint32_t)((uint64_t)NFRAMES * 8U * rcc_ahb_frequency / cycles);
}

static void test_clocks(void)
{
	for (unsigned i = 0; i < NCLK; i++) {
		const struct clk_case *c = &clk_cases[i];
		const uint32_t apb = c->apb2 ? rcc_apb2_frequency : rcc_apb1_frequency;

		results.sck_hz[i] = measure_sck(c);
		results.kernel_hz[i] = rcc_get_spi_clk_freq(c->spi);
		const uint32_t want = apb / c->div;
		const uint32_t got = results.sck_hz[i];

		if (got > want - want / 50 && got < want + want / 50 &&
		    results.kernel_hz[i] == apb) {
			results.clk_ok |= 1U << i;
		}
	}
}

/*
 * Cycles until BSY clears after one call at a slow SCK (APB2 / 256).
 * which: 0 spi_xfer(), 1 spi_send(); 2 writes DR by hand, as the
 * reference for the start-up latency.
 */
static uint32_t time_call(int which)
{
	spi_reset(SPI1);
	master_init(SPI1, SPI_CR1_BAUDRATE_FPCLK_DIV_256, SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE,
		    SPI_CR1_CPHA_CLK_TRANSITION_1, SPI_CR1_DFF_8BIT, SPI_CR1_MSBFIRST);
	spi_enable(SPI1);

	const uint32_t start = dwt_read_cycle_counter();

	switch (which) {
	case 0:
		(void)spi_xfer(SPI1, 0x5A);
		break;
	case 1:
		spi_send(SPI1, 0x5A);
		break;
	default:
		SPI_DR(SPI1) = 0x5A;
		break;
	}
	while ((!(SPI_SR(SPI1) & SPI_SR_TXE) || (SPI_SR(SPI1) & SPI_SR_BSY)) &&
	       cycles_since(start) < rcc_ahb_frequency / 10) {
		continue;
	}
	const uint32_t cycles = cycles_since(start);

	spi_reset(SPI1);
	return cycles;
}

/* Frames sent by each call: 1 plus its extra time over the reference. */
static void test_frames(void)
{
	const uint32_t ref = time_call(2);
	const uint32_t frame = (uint32_t)(8ULL * 256U * rcc_ahb_frequency / rcc_apb2_frequency);

	for (int i = 0; i < 2; i++) {
		const int32_t extra = (int32_t)(time_call(i) - ref);

		results.frames[i] = 1 + (extra + (int32_t)frame / 2) / (int32_t)frame;
		if (results.frames[i] == 1) {
			results.frames_ok |= 1U << i;
		}
	}
}

/* MISO (PA6) pulled up, then down, with nothing driving it. */
static void test_pull(void)
{
	static const uint8_t pulls[2] = { GPIO_PUPD_PULLUP, GPIO_PUPD_PULLDOWN };
	static const uint32_t want[2] = { 0xFF, 0x00 };

	for (unsigned i = 0; i < 2; i++) {
		gpio_mode_setup(GPIOA, GPIO_MODE_AF, pulls[i], GPIO6);
		spi_reset(SPI1);
		master_init(SPI1, SPI_CR1_BAUDRATE_FPCLK_DIV_64, SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE,
			    SPI_CR1_CPHA_CLK_TRANSITION_1, SPI_CR1_DFF_8BIT, SPI_CR1_MSBFIRST);
		spi_enable(SPI1);
		results.pull_rx[i] = spi_xfer(SPI1, 0x33);
		if (results.pull_rx[i] == want[i]) {
			results.pull_ok |= 1U << i;
		}
	}
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO6);
	spi_reset(SPI1);
}

/* Drive one pin and check another follows, both levels. */
static bool linked(uint32_t oport, uint16_t opin, uint32_t iport, uint16_t ipin)
{
	bool ok = true;

	gpio_mode_setup(oport, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, opin);
	for (int level = 0; level < 2; level++) {
		gpio_mode_setup(iport, GPIO_MODE_INPUT,
				level ? GPIO_PUPD_PULLDOWN : GPIO_PUPD_PULLUP, ipin);
		if (level) {
			gpio_set(oport, opin);
		} else {
			gpio_clear(oport, opin);
		}
		const uint32_t start = dwt_read_cycle_counter();

		while (cycles_since(start) < rcc_ahb_frequency / 10000) {
			continue;
		}
		ok &= (gpio_get(iport, ipin) != 0) == (level != 0);
	}
	gpio_mode_setup(oport, GPIO_MODE_INPUT, GPIO_PUPD_NONE, opin);
	gpio_mode_setup(iport, GPIO_MODE_INPUT, GPIO_PUPD_NONE, ipin);
	return ok;
}

static uint32_t pattern(unsigned i, unsigned salt, uint32_t mask)
{
	uint32_t x = (i + 1U) * 0x9E3779B1U ^ salt * 0x85EBCA77U;

	x ^= x >> 15;
	return x & mask;
}

static bool wait_rxne(uint32_t spi)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(SPI_SR(spi) & SPI_SR_RXNE)) {
		if (cycles_since(start) > rcc_ahb_frequency / 1000) {
			return false;
		}
	}
	return true;
}

static bool run_wired(unsigned n, const struct wired_case *w)
{
	const uint32_t mask = w->dsize == 16 ? 0xFFFFU : 0xFFU;
	const uint32_t dff = w->dsize == 16 ? SPI_CR1_DFF_16BIT : SPI_CR1_DFF_8BIT;
	const uint32_t cpol = w->mode & 2 ? SPI_CR1_CPOL_CLK_TO_1_WHEN_IDLE :
					    SPI_CR1_CPOL_CLK_TO_0_WHEN_IDLE;
	const uint32_t cpha = w->mode & 1 ? SPI_CR1_CPHA_CLK_TRANSITION_2 :
					    SPI_CR1_CPHA_CLK_TRANSITION_1;

	spi_reset(SPI1);
	spi_reset(SPI2);

	/* Master first, enabled, so SCK sits at its idle level: 84 / 32 = 2.6 MHz. */
	master_init(SPI1, SPI_CR1_BAUDRATE_FPCLK_DIV_32, cpol, cpha, dff,
		    w->lsb ? SPI_CR1_LSBFIRST : SPI_CR1_MSBFIRST);
	if (w->crc) {
		SPI_CRCPR(SPI1) = 7;
		spi_enable_crc(SPI1);
	}
	spi_enable(SPI1);

	/* Slave: software NSS held active. */
	spi_set_slave_mode(SPI2);
	spi_enable_software_slave_management(SPI2);
	spi_set_nss_low(SPI2);
	if (w->dsize == 16) {
		spi_set_dff_16bit(SPI2);
	}
	spi_set_standard_mode(SPI2, w->mode);
	if (w->lsb) {
		spi_send_lsb_first(SPI2);
	}
	if (w->crc) {
		SPI_CRCPR(SPI2) = w->crc == 1 ? 7 : 0x31;
		spi_enable_crc(SPI2);
	}
	spi_enable(SPI2);

	bool ok = true;

	results.case_frame[n] = 0xFF;
	for (unsigned i = 0; i < NWIRED && ok; i++) {
		const uint32_t m = pattern(i, n, mask), s = pattern(i, n + 100, mask);
		const bool last = w->crc && i == NWIRED - 1;

		spi_write(SPI2, s);
		if (last) {
			spi_set_next_tx_from_crc(SPI2);
		}
		spi_write(SPI1, m);
		if (last) {
			spi_set_next_tx_from_crc(SPI1);
		}
		bool got = wait_rxne(SPI1);
		const uint32_t m_got = got ? SPI_DR(SPI1) & mask : 0xDEAD;

		got = got && wait_rxne(SPI2);
		const uint32_t s_got = got ? SPI_DR(SPI2) & mask : 0xDEAD;

		if (!got || m_got != s || s_got != m) {
			ok = false;
			results.case_frame[n] = i;
			results.case_got[n] = (m_got & 0xFFFFU) << 16 | (s_got & 0xFFFFU);
		}
	}
	if (ok && w->crc) {
		/* The CRC frame follows the last data frame on its own. */
		ok = wait_rxne(SPI1) && wait_rxne(SPI2);
		(void)SPI_DR(SPI1);
		(void)SPI_DR(SPI2);
		while (SPI_SR(SPI1) & SPI_SR_BSY) {
			continue;
		}
		if (!ok) {
			results.case_frame[n] = 0x1FF;
		}
	}
	const uint32_t sr1 = SPI_SR(SPI1), sr2 = SPI_SR(SPI2);

	results.case_sr[n] = sr1 << 16 | sr2;
	if ((sr1 | sr2) & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_UDR)) {
		ok = false;
	}
	if (w->crc) {
		const bool want_err = w->crc == 2;

		ok = ok && ((sr1 & SPI_SR_CRCERR) != 0) == want_err &&
		     ((sr2 & SPI_SR_CRCERR) != 0) == want_err;
	} else if ((sr1 | sr2) & SPI_SR_CRCERR) {
		ok = false;
	}
	spi_reset(SPI1);
	spi_reset(SPI2);
	return ok;
}

static void test_wired(void)
{
	results.wired = linked(GPIOA, GPIO5, GPIOB, GPIO13) |
			linked(GPIOC, GPIO2, GPIOA, GPIO6) << 1 |
			linked(GPIOA, GPIO7, GPIOB, GPIO15) << 2;
	spi_af_pins();
	if (results.wired != 7) {
		return;
	}
	for (unsigned n = 0; n < NWCASE; n++) {
		if (run_wired(n, &wired_cases[n])) {
			results.wired_ok |= 1U << n;
		}
	}
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_SPI1);
	rcc_periph_clock_enable(RCC_SPI2);
	rcc_periph_clock_enable(RCC_SPI3);
	rcc_periph_clock_enable(RCC_SPI4);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	spi_af_pins();

	test_clocks();
	test_frames();
	test_pull();
	test_wired();

	results.pass = results.clk_ok == (1U << NCLK) - 1 &&
		       results.frames_ok == 3 && results.pull_ok == 3 &&
		       (results.wired != 7 || results.wired_ok == (1U << NWCASE) - 1);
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
