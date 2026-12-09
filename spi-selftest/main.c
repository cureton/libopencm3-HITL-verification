/*
 * SPI self-test for the libopencm3 STM32H5 SPI support.
 *
 * Master: SPI1 on PA5 (SCK) / PA6 (MISO) / PA7 (MOSI).
 * Slave:  SPI2 on PB13 (SCK) / PB14 (MISO) / PB15 (MOSI), software NSS.
 *
 * Part 1 needs no wiring:
 *  - SCK rate of SPI1, SPI2 and SPI3 from each kernel clock source, timed
 *    over a 256-frame transfer with the cycle counter, against
 *    rcc_get_spi_clk_freq() / prescaler.
 *  - Frames per call: one spi_xfer8() / spi_write16()+spi_read16() /
 *    spi_xfer() must put exactly one frame on the wire (timed at a slow SCK).
 *  - The receive path, with MISO pulled up and then down.
 *
 * Part 2 needs three wires, PA5-PB13, PA6-PB14 and PA7-PB15: SPI1 exchanges
 * frames with SPI2 in each SPI mode, 4/8/12/16/32-bit frames, MSB and LSB
 * first, and with a fixed transfer size ending in EOT. Both directions are
 * checked. Skipped if the wires aren't found.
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

/* Not in the common header. */
#define SPI_IFCR_ALL	0x00000FF8U
#define SPI_SR_RXPLVL_SHIFT	13
#define SPI_SR_RXPLVL_MASK	0x3U

#define NFRAMES		256	/* rate measurement */
#define NWIRED		16	/* frames per wired case */

static const struct clk_case {
	uintptr_t spi;
	uint8_t sel;
	uint8_t per;		/* CKPERSEL, when sel is PER */
	uint32_t mbr;
	uint16_t div;
	uint32_t kernel_hz;	/* expected */
} clk_cases[] = {
	{ SPI1, RCC_CCIPR3_SPI123SEL_PLL1Q, 0, SPI_CFG1_MBR_DIV64, 64, 100000000 },
	{ SPI1, RCC_CCIPR3_SPI123SEL_PLL1Q, 0, SPI_CFG1_MBR_DIV8, 8, 100000000 },
	{ SPI1, RCC_CCIPR3_SPI123SEL_PLL2P, 0, SPI_CFG1_MBR_DIV32, 32, 50000000 },
	{ SPI1, RCC_CCIPR3_SPI123SEL_PER, RCC_CCIPR5_CKPERSEL_HSI, SPI_CFG1_MBR_DIV16, 16, 32000000 },
	{ SPI1, RCC_CCIPR3_SPI123SEL_PER, RCC_CCIPR5_CKPERSEL_CSI, SPI_CFG1_MBR_DIV2, 2, 4000000 },
	{ SPI1, RCC_CCIPR3_SPI123SEL_PER, RCC_CCIPR5_CKPERSEL_HSE, SPI_CFG1_MBR_DIV4, 4, 8000000 },
	{ SPI2, RCC_CCIPR3_SPI123SEL_PLL2P, 0, SPI_CFG1_MBR_DIV32, 32, 50000000 },
	{ SPI3, RCC_CCIPR3_SPI123SEL_PER, RCC_CCIPR5_CKPERSEL_HSI, SPI_CFG1_MBR_DIV16, 16, 32000000 },
	/* No PLL3 on the H503: the selection is reserved, expect no clock. */
	{ SPI1, RCC_CCIPR3_SPI123SEL_PLL3P, 0, SPI_CFG1_MBR_DIV2, 2, 0 },
};
#define NCLK (sizeof(clk_cases) / sizeof(clk_cases[0]))

static const struct wired_case {
	uint8_t dsize;		/* bits */
	uint8_t mode;
	bool lsb;
	bool tsize;		/* fixed transfer size, check EOT */
} wired_cases[] = {
	{ 8, 0, false, false },
	{ 8, 1, false, false },
	{ 8, 2, false, false },
	{ 8, 3, false, false },
	{ 8, 0, true, false },
	{ 16, 0, false, false },
	{ 16, 3, true, false },
	{ 32, 0, false, false },
	{ 12, 1, false, false },
	{ 4, 0, false, false },
	{ 8, 0, false, true },
};
#define NWCASE (sizeof(wired_cases) / sizeof(wired_cases[0]))

struct results {
	uint32_t kernel_hz[NCLK];	/* rcc_get_spi_clk_freq() */
	uint32_t sck_hz[NCLK];		/* measured */
	uint32_t clk_ok;		/* bit per case */
	uint32_t frames[3];		/* xfer8, write16+read16, xfer (8-bit) */
	uint32_t frames_ok;		/* bit per call */
	uint32_t pull_rx[2];		/* MISO pulled up, then down */
	uint32_t pull_ok;
	uint32_t wired;			/* bit per wire found */
	uint32_t wired_ok;		/* bit per case */
	uint32_t fail_case, fail_frame, fail_m_got, fail_s_got, fail_sent;
	uint32_t pass;
	uint32_t done;
	uint32_t case_frame[NWCASE];	/* first bad frame, 0xFF none, 0x1xx flags */
	uint32_t case_got[NWCASE];	/* master got << 16 | slave got (low bits) */
};

volatile struct results results;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void spi_reset(uintptr_t spi)
{
	switch (spi) {
	case SPI1:
		rcc_periph_reset_pulse(RST_SPI1);
		break;
	case SPI2:
		rcc_periph_reset_pulse(RST_SPI2);
		break;
	default:
		rcc_periph_reset_pulse(RST_SPI3);
		break;
	}
}

static void spi_af_pins(void)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO5 | GPIO6 | GPIO7);
	gpio_set_output_options(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, GPIO5 | GPIO7);
	gpio_set_af(GPIOA, GPIO_AF5, GPIO5 | GPIO6 | GPIO7);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO13 | GPIO14 | GPIO15);
	gpio_set_output_options(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, GPIO14);
	gpio_set_af(GPIOB, GPIO_AF5, GPIO13 | GPIO14 | GPIO15);
	gpio_mode_setup(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO3 | GPIO4 | GPIO5);
	gpio_set_af(GPIOB, GPIO_AF6, GPIO3 | GPIO4 | GPIO5);
}

/*
 * SCK rate: time a 256-frame, 8-bit transfer from CSTART to EOT. The FIFO is
 * fed and drained by byte accesses, fast enough that the master never waits.
 * 0 if it doesn't finish within 50 ms.
 */
static uint32_t measure_sck(const struct clk_case *c)
{
	spi_reset(c->spi);
	if (c->sel == RCC_CCIPR3_SPI123SEL_PER) {
		rcc_set_per_clksel(c->per);
	}
	rcc_set_peripheral_clk_sel(c->spi, c->sel);
	spi_init_master(c->spi, c->mbr, SPI_CFG2_CPOL_CLK_TO_0_WHEN_IDLE,
			SPI_CFG2_CPHA_CLK_TRANSITION_1, SPI_CFG1_DSIZE_8BIT,
			SPI_CFG2_MSBFIRST, SPI_CFG2_SP_MOTOROLA);
	spi_set_transfer_size(c->spi, NFRAMES);
	spi_enable(c->spi);

	unsigned sent = 0;
	const uint32_t limit = rcc_ahb_frequency / 20;
	const uint32_t start = dwt_read_cycle_counter();

	SPI_CR1(c->spi) |= SPI_CR1_CSTART;
	while (!(SPI_SR(c->spi) & SPI_SR_EOT)) {
		const uint32_t sr = SPI_SR(c->spi);

		if ((sr & SPI_SR_TXP) && sent < NFRAMES) {
			MMIO8(c->spi + 0x20U) = (uint8_t)sent++;
		}
		if (sr & SPI_SR_RXP) {
			(void)MMIO8(c->spi + 0x30U);
		}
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

		results.sck_hz[i] = measure_sck(c);
		results.kernel_hz[i] = rcc_get_spi_clk_freq(c->spi);
		const uint32_t want = c->kernel_hz / c->div;
		const uint32_t got = results.sck_hz[i];
		const bool rate_ok = want ? got > want - want / 50 && got < want + want / 50 :
					    got == 0;

		if (rate_ok && results.kernel_hz[i] == c->kernel_hz) {
			results.clk_ok |= 1U << i;
		}
	}
}

/*
 * Cycles until the TX side is idle (TXC) after one call at a slow SCK
 * (CSI / 256 = 15.6 kHz). which: 0 spi_xfer8(), 1 spi_write16() +
 * spi_read16(), 2 spi_xfer() with 8-bit frames; 3 and 4 move one 8-bit or
 * 16-bit frame by hand, as references for the start-up latency.
 */
static uint32_t time_call(int which)
{
	const bool wide = which == 1 || which == 4;

	spi_reset(SPI1);
	rcc_set_per_clksel(RCC_CCIPR5_CKPERSEL_CSI);
	rcc_set_peripheral_clk_sel(SPI1, RCC_CCIPR3_SPI123SEL_PER);
	spi_init_master(SPI1, SPI_CFG1_MBR_DIV256, SPI_CFG2_CPOL_CLK_TO_0_WHEN_IDLE,
			SPI_CFG2_CPHA_CLK_TRANSITION_1,
			wide ? SPI_CFG1_DSIZE_16BIT : SPI_CFG1_DSIZE_8BIT,
			SPI_CFG2_MSBFIRST, SPI_CFG2_SP_MOTOROLA);
	spi_enable(SPI1);

	const uint32_t start = dwt_read_cycle_counter();

	switch (which) {
	case 0:
		(void)spi_xfer8(SPI1, 0x5A);
		break;
	case 1:
		spi_write16(SPI1, 0x5AA5);
		(void)spi_read16(SPI1);
		break;
	case 2:
		(void)spi_xfer(SPI1, 0x5A);
		break;
	default:
		if (wide) {
			MMIO16(SPI1 + 0x20U) = 0x5AA5;
		} else {
			MMIO8(SPI1 + 0x20U) = 0x5A;
		}
		SPI_CR1(SPI1) |= SPI_CR1_CSTART;
		break;
	}
	/* TXC: TX FIFO empty and the last frame shifted out. */
	while (!(SPI_SR(SPI1) & SPI_SR_TXC) && cycles_since(start) < rcc_ahb_frequency / 10) {
		continue;
	}
	const uint32_t cycles = cycles_since(start);

	spi_reset(SPI1);
	return cycles;
}

/* Frames sent by each call: 1 plus its extra time over the reference. */
static void test_frames(void)
{
	const uint32_t ref8 = time_call(3), ref16 = time_call(4);

	for (int i = 0; i < 3; i++) {
		const bool wide = i == 1;
		const uint32_t frame = (uint32_t)((uint64_t)(wide ? 16U : 8U) * 256U *
						  rcc_ahb_frequency / 4000000U);
		const int32_t extra = (int32_t)(time_call(i) - (wide ? ref16 : ref8));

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
		rcc_set_peripheral_clk_sel(SPI1, RCC_CCIPR3_SPI123SEL_PLL1Q);
		spi_init_master(SPI1, SPI_CFG1_MBR_DIV64, SPI_CFG2_CPOL_CLK_TO_0_WHEN_IDLE,
				SPI_CFG2_CPHA_CLK_TRANSITION_1, SPI_CFG1_DSIZE_8BIT,
				SPI_CFG2_MSBFIRST, SPI_CFG2_SP_MOTOROLA);
		spi_set_transfer_size(SPI1, 1);
		spi_enable(SPI1);
		SPI_CR1(SPI1) |= SPI_CR1_CSTART;
		MMIO8(SPI1 + 0x20U) = 0x33;
		while (!(SPI_SR(SPI1) & SPI_SR_EOT)) {
			continue;
		}
		results.pull_rx[i] = MMIO8(SPI1 + 0x30U);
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

static bool run_wired(unsigned n, const struct wired_case *w)
{
	const uint32_t mask = w->dsize == 32 ? 0xFFFFFFFFU : (1U << w->dsize) - 1U;
	const uint32_t dsize = w->dsize - 1U;
	const uint32_t cpol = w->mode & 2 ? SPI_CFG2_CPOL_CLK_TO_1_WHEN_IDLE :
					    SPI_CFG2_CPOL_CLK_TO_0_WHEN_IDLE;
	const uint32_t cpha = w->mode & 1 ? SPI_CFG2_CPHA_CLK_TRANSITION_2 :
					    SPI_CFG2_CPHA_CLK_TRANSITION_1;

	spi_reset(SPI1);
	spi_reset(SPI2);
	rcc_set_peripheral_clk_sel(SPI1, RCC_CCIPR3_SPI123SEL_PLL1Q);
	rcc_set_peripheral_clk_sel(SPI2, RCC_CCIPR3_SPI123SEL_PLL2P);

	/*
	 * Master first: 100 MHz / 32 = 3.125 MHz. spi_init_master() sets AFCNTR,
	 * so SCK sits at its idle level from here on and the slave, enabled
	 * next, sees no stray edge.
	 */
	spi_init_master(SPI1, SPI_CFG1_MBR_DIV32, cpol, cpha, dsize,
			w->lsb ? SPI_CFG2_LSBFIRST : SPI_CFG2_MSBFIRST, SPI_CFG2_SP_MOTOROLA);
	if (w->tsize) {
		spi_set_transfer_size(SPI1, NWIRED);
	}

	/* Slave: software NSS held active. */
	spi_set_slave_mode(SPI2);
	spi_enable_software_slave_management(SPI2);
	spi_set_nss_low(SPI2);
	spi_set_data_size(SPI2, dsize);
	spi_set_standard_mode(SPI2, w->mode);
	if (w->lsb) {
		spi_send_lsb_first(SPI2);
	}
	spi_enable(SPI2);
	spi_enable(SPI1);

	bool ok = true;

	results.case_frame[n] = 0xFF;
	for (unsigned i = 0; i < NWIRED && ok; i++) {
		const uint32_t m = pattern(i, n, mask), s = pattern(i, n + 100, mask);
		uint32_t m_got, s_got;

		if (w->dsize == 8) {
			spi_write8(SPI2, s);
			m_got = spi_xfer8(SPI1, m);
			s_got = spi_read8(SPI2);
		} else if (w->dsize == 16) {
			spi_write16(SPI2, s);
			spi_write16(SPI1, m);
			m_got = spi_read16(SPI1);
			s_got = spi_read16(SPI2);
		} else {
			spi_write(SPI2, s);
			m_got = spi_xfer(SPI1, m);
			s_got = spi_read(SPI2);
		}
		m_got &= mask;
		s_got &= mask;
		if (m_got != s || s_got != m) {
			ok = false;
			results.case_frame[n] = i;
			results.case_got[n] = (m_got & 0xFFFFU) << 16 | (s_got & 0xFFFFU);
			results.fail_case = n;
			results.fail_frame = i;
			results.fail_m_got = m_got;
			results.fail_s_got = s_got;
			results.fail_sent = m;
		}
	}
	const uint32_t err = SPI_SR_OVR | SPI_SR_UDR | SPI_SR_MODF;

	if ((SPI_SR(SPI1) & err) || (SPI_SR(SPI2) & SPI_SR_OVR)) {
		ok = false;
		if (results.case_frame[n] == 0xFF) {
			results.case_frame[n] = 0x100U | (SPI_SR(SPI1) & 0x3E0U) >> 5;
		}
		if (!results.fail_case) {
			results.fail_case = 0x100U | n;
			results.fail_frame = SPI_SR(SPI1);
			results.fail_m_got = SPI_SR(SPI2);
		}
	}
	if (w->tsize && !(SPI_SR(SPI1) & SPI_SR_EOT)) {
		ok = false;
	}
	spi_reset(SPI1);
	spi_reset(SPI2);
	return ok;
}

static void test_wired(void)
{
	results.wired = linked(GPIOA, GPIO5, GPIOB, GPIO13) |
			linked(GPIOB, GPIO14, GPIOA, GPIO6) << 1 |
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
	struct rcc_clock_config config = rcc_hse_8mhz_250mhz;

	/* PLL1 Q 100 MHz; PLL2 P 50 MHz, from HSE (8 / 2 * 50 = 200 MHz VCO). */
	config.pll1.divq = 5;
	config.pll2 = (struct rcc_pll) {
		.pll_source = RCC_PLLCFGR_PLLSRC_HSE,
		.divm = 2, .divn = 50, .divp = 4,
	};
	rcc_clock_setup_pll(&config);
	dwt_enable_cycle_counter();
	rcc_osc_on(RCC_CSI);
	rcc_wait_for_osc_ready(RCC_CSI);

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_SPI1);
	rcc_periph_clock_enable(RCC_SPI2);
	rcc_periph_clock_enable(RCC_SPI3);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	spi_af_pins();

	test_clocks();
	test_frames();
	test_pull();
	test_wired();

	results.pass = results.clk_ok == (1U << NCLK) - 1 &&
		       results.frames_ok == 7 && results.pull_ok == 3 &&
		       (results.wired != 7 || results.wired_ok == (1U << NWCASE) - 1);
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
