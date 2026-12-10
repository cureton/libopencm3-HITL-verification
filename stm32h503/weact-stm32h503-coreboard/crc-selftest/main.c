/*
 * CRC calculation unit self-test for the STM32H503, no wiring: libopencm3's
 * stm32/crc.h against a software model and published check values.
 * The same checks on every board (generated from one template), with
 * each board's own clock and LED.
 *
 * The programmable unit (crc_v2: polynomial, size, initial value, bit reversal) defaults to CRC-32 with polynomial 0x04C11DB7, initial
 * value 0xFFFFFFFF, MSB first, no reflection and no final XOR, one 32-bit
 * word per write to CRC_DR: CRC-32/MPEG-2 over each word's bytes, most
 * significant first. The software model below computes the same.
 *
 *  - OK_RESET: crc_reset() loads 0xFFFFFFFF (read back from CRC_DR).
 *  - OK_VECTORS: crc_calculate() of single words against constants worked
 *    out off-target (0x00000000 -> 0xC704DD7B, 0x12345678 -> 0xDF8A8A2B,
 *    0xFFFFFFFF -> 0x00000000), and "12345678" as two big-endian words ->
 *    0x49E3C2FB, CRC-32/MPEG-2 of that string.
 *  - OK_CHAIN: without a reset, each crc_calculate() continues from the
 *    last (the CRC of a buffer word by word equals the software model's).
 *  - OK_BLOCK: crc_calculate_block() over 256 words equals word-by-word
 *    crc_calculate() and the software model.
 *  - OK_RANDOM: 64 pseudo-random buffers of 1-64 words against the model.
 *  - OK_MIDRESET: crc_reset() half-way through a buffer starts afresh.
 *  - OK_IDR: CRC_IDR, the free data register, holds 32 bits and keeps
 *    its value across crc_reset().
 *  - OK_SPEED: crc_calculate_block() against the software model, in core
 *    cycles per word (the hardware must be faster).
 *
 * The H5's unit is the programmable one; libopencm3's crc_v2 calls set it
 * up. Standard CRCs of "123456789" (their published check values), fed
 * a byte at a time through CRC_DR8:
 *  - OK_REGS: crc_set_polysize/polynomial/initial/reverse_input and
 *    crc_reverse_output_enable/disable write CRC_CR, CRC_POL and CRC_INIT.
 *  - OK_MPEG2_BYTES: the default setup, byte writes: CRC-32/MPEG-2, 0x0376E6E7.
 *  - OK_ZLIB: CRC-32 (zlib, Ethernet): input reversed per byte, output
 *    reversed, final XOR in software: 0xCBF43926.
 *  - OK_CCITT: CRC-16/CCITT-FALSE (16-bit, 0x1021, init 0xFFFF): 0x29B1.
 *  - OK_ARC: CRC-16/ARC (0x8005, init 0, reflected): 0xBB3D.
 *  - OK_SMBUS: CRC-8/SMBUS (0x07, init 0): 0xF4.
 *  - OK_MMC: CRC-7/MMC (7-bit, 0x09, init 0): 0x75.
 *  - OK_HALFWORDS: CRC-16/CCITT-FALSE of "12345678" through CRC_DR16
 *    (two bytes a write) equals the byte-at-a-time result.
 *  - OK_INIT: crc_set_initial() is what crc_reset() loads.
 *  - OK_DEFAULTS: after the RCC reset pulse, CRC_POL is 0x04C11DB7
 *    (CRC_POL_DEFAULT), CRC_INIT 0xFFFFFFFF and CRC_CR 0.
 *
 * Runs the core at 250 MHz from the 8 MHz crystal. Results are in `results`; the LED
 * stays on when everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/crc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

#define BLOCK_WORDS	256
#define RANDOM_BUFS	64

/* Checks, one bit each in results.ok. */
enum {
	OK_RESET, OK_VECTORS, OK_CHAIN, OK_BLOCK, OK_RANDOM, OK_MIDRESET, OK_IDR, OK_SPEED, OK_REGS, OK_MPEG2_BYTES, OK_ZLIB, OK_CCITT, OK_ARC, OK_SMBUS, OK_MMC, OK_HALFWORDS, OK_INIT, OK_DEFAULTS, NOK
};

struct results {
	uint32_t reset_value;		/* CRC_DR after crc_reset() */
	uint32_t vectors[4];		/* crc_calculate() of the test vectors */
	uint32_t chain, chain_model;	/* word by word vs the model */
	uint32_t block, block_words, block_model;
	uint32_t random_bad;		/* random buffers that didn't match */
	uint32_t midreset;
	uint32_t idr_read, idr_after_reset;
	uint32_t hw_cycles_per_word_x10;	/* crc_calculate_block() */
	uint32_t sw_cycles_per_word_x10;	/* the software model */
	uint32_t regs_cr, regs_pol, regs_init;	/* after the crc_v2 setters */
	uint32_t mpeg2_bytes, zlib, ccitt, arc, smbus, mmc;
	uint32_t halfwords, halfwords_bytes;
	uint32_t init_reset;		/* CRC_DR after crc_set_initial() + reset */
	uint32_t default_cr, default_pol, default_init;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t buf[BLOCK_WORDS];

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

/* The unit's default CRC in software: 32-bit words, MSB first. */
static uint32_t model_word(uint32_t crc, uint32_t w)
{
	crc ^= w;
	for (unsigned i = 0; i < 32; i++) {
		crc = crc & 0x80000000U ? (crc << 1) ^ 0x04C11DB7U : crc << 1;
	}
	return crc;
}

static uint32_t model(const uint32_t *p, uint32_t n)
{
	uint32_t crc = 0xFFFFFFFFU;

	while (n--) {
		crc = model_word(crc, *p++);
	}
	return crc;
}

static uint32_t rng_state = 0x2545F491U;

static uint32_t rng(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static void test_reset(void)
{
	(void)crc_calculate(0xDEADBEEFU);	/* leave something to clear */
	crc_reset();
	results.reset_value = CRC_DR;
	if (results.reset_value == 0xFFFFFFFFU) {
		results.ok |= 1U << OK_RESET;
	}
}

static void test_vectors(void)
{
	static const uint32_t in[3] = { 0x00000000U, 0x12345678U, 0xFFFFFFFFU };
	static const uint32_t want[4] = {
		0xC704DD7BU, 0xDF8A8A2BU, 0x00000000U, 0x49E3C2FBU
	};
	bool ok = true;

	for (unsigned i = 0; i < 3; i++) {
		crc_reset();
		results.vectors[i] = crc_calculate(in[i]);
		ok = ok && results.vectors[i] == want[i];
	}
	crc_reset();
	(void)crc_calculate(0x31323334U);		/* "1234" */
	results.vectors[3] = crc_calculate(0x35363738U);	/* "5678" */
	ok = ok && results.vectors[3] == want[3];
	if (ok) {
		results.ok |= 1U << OK_VECTORS;
	}
}

static void fill(uint32_t *p, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		p[i] = rng();
	}
}

static void test_chain_and_block(void)
{
	fill(buf, BLOCK_WORDS);
	crc_reset();
	uint32_t c = 0;

	for (unsigned i = 0; i < BLOCK_WORDS; i++) {
		c = crc_calculate(buf[i]);
	}
	results.chain = c;
	results.chain_model = model(buf, BLOCK_WORDS);
	if (results.chain == results.chain_model) {
		results.ok |= 1U << OK_CHAIN;
	}

	crc_reset();
	results.block = crc_calculate_block(buf, BLOCK_WORDS);
	results.block_words = BLOCK_WORDS;
	results.block_model = results.chain_model;
	if (results.block == results.chain && results.block == results.block_model) {
		results.ok |= 1U << OK_BLOCK;
	}

	for (unsigned k = 0; k < RANDOM_BUFS; k++) {
		const uint32_t n = 1 + rng() % 64;

		fill(buf, n);
		crc_reset();
		if (crc_calculate_block(buf, (int)n) != model(buf, n)) {
			results.random_bad++;
		}
	}
	if (!results.random_bad) {
		results.ok |= 1U << OK_RANDOM;
	}

	/* A reset half-way: the rest is a fresh CRC. */
	fill(buf, 32);
	crc_reset();
	(void)crc_calculate_block(buf, 16);
	crc_reset();
	results.midreset = crc_calculate_block(&buf[16], 16);
	if (results.midreset == model(&buf[16], 16)) {
		results.ok |= 1U << OK_MIDRESET;
	}
}

static void test_idr(void)
{
	CRC_IDR = 0xFFFFFFFFU;
	results.idr_read = CRC_IDR;
	crc_reset();
	results.idr_after_reset = CRC_IDR;
	const uint32_t want = 32 == 32 ? 0xFFFFFFFFU : (1U << 32) - 1;

	if (results.idr_read == want && results.idr_after_reset == want) {
		results.ok |= 1U << OK_IDR;
	}
	CRC_IDR = 0;
}

static void test_speed(void)
{
	fill(buf, BLOCK_WORDS);
	crc_reset();
	uint32_t t = dwt_read_cycle_counter();
	const uint32_t hw = crc_calculate_block(buf, BLOCK_WORDS);
	const uint32_t hw_cycles = cycles_since(t);

	t = dwt_read_cycle_counter();
	const uint32_t sw = model(buf, BLOCK_WORDS);
	const uint32_t sw_cycles = cycles_since(t);

	results.hw_cycles_per_word_x10 = hw_cycles * 10 / BLOCK_WORDS;
	results.sw_cycles_per_word_x10 = sw_cycles * 10 / BLOCK_WORDS;
	if (hw == sw && hw_cycles < sw_cycles) {
		results.ok |= 1U << OK_SPEED;
	}
}

/* ---- Programmable unit (crc_v2) ---- */

static const char check[] = "123456789";

/* Set up, reset, feed "123456789" a byte at a time, read the CRC. */
static uint32_t std_crc(uint32_t polysize, uint32_t poly, uint32_t init,
			uint32_t rev_in, bool rev_out)
{
	crc_set_polysize(polysize);
	crc_set_polynomial(poly);
	crc_set_initial(init);
	crc_set_reverse_input(rev_in);
	if (rev_out) {
		crc_reverse_output_enable();
	} else {
		crc_reverse_output_disable();
	}
	crc_reset();
	for (unsigned i = 0; i < sizeof(check) - 1; i++) {
		CRC_DR8 = (uint8_t)check[i];
	}
	return CRC_DR;
}

static void defaults(void)
{
	crc_set_polysize(CRC_CR_POLYSIZE_32);
	crc_set_polynomial(CRC_POL_DEFAULT);
	crc_set_initial(0xFFFFFFFFU);
	crc_set_reverse_input(CRC_CR_REV_IN_NONE);
	crc_reverse_output_disable();
	crc_reset();
}

static void test_programmable(void)
{
	/* The setters reach the registers. */
	crc_set_polysize(CRC_CR_POLYSIZE_16);
	crc_set_polynomial(0x1021U);
	crc_set_initial(0x1234U);
	crc_set_reverse_input(CRC_CR_REV_IN_HALF);
	crc_reverse_output_enable();
	results.regs_cr = CRC_CR;
	results.regs_pol = CRC_POL;
	results.regs_init = CRC_INIT;
	if ((results.regs_cr & 0xF8U) == (CRC_CR_POLYSIZE_16 | CRC_CR_REV_IN_HALF |
					  CRC_CR_REV_OUT) &&
	    results.regs_pol == 0x1021U && results.regs_init == 0x1234U) {
		results.ok |= 1U << OK_REGS;
	}

	results.mpeg2_bytes = std_crc(CRC_CR_POLYSIZE_32, CRC_POL_DEFAULT, 0xFFFFFFFFU,
				      CRC_CR_REV_IN_NONE, false);
	if (results.mpeg2_bytes == 0x0376E6E7U) {
		results.ok |= 1U << OK_MPEG2_BYTES;
	}
	results.zlib = std_crc(CRC_CR_POLYSIZE_32, CRC_POL_DEFAULT, 0xFFFFFFFFU,
			       CRC_CR_REV_IN_BYTE, true) ^ 0xFFFFFFFFU;
	if (results.zlib == 0xCBF43926U) {
		results.ok |= 1U << OK_ZLIB;
	}
	results.ccitt = std_crc(CRC_CR_POLYSIZE_16, 0x1021U, 0xFFFFU, CRC_CR_REV_IN_NONE, false);
	if (results.ccitt == 0x29B1U) {
		results.ok |= 1U << OK_CCITT;
	}
	results.arc = std_crc(CRC_CR_POLYSIZE_16, 0x8005U, 0, CRC_CR_REV_IN_BYTE, true);
	if (results.arc == 0xBB3DU) {
		results.ok |= 1U << OK_ARC;
	}
	results.smbus = std_crc(CRC_CR_POLYSIZE_8, 0x07U, 0, CRC_CR_REV_IN_NONE, false);
	if (results.smbus == 0xF4U) {
		results.ok |= 1U << OK_SMBUS;
	}
	results.mmc = std_crc(CRC_CR_POLYSIZE_7, 0x09U, 0, CRC_CR_REV_IN_NONE, false);
	if (results.mmc == 0x75U) {
		results.ok |= 1U << OK_MMC;
	}

	/* CRC-16/CCITT-FALSE of "12345678": halfword writes against bytes. */
	static const char s[] = "12345678";

	crc_set_polysize(CRC_CR_POLYSIZE_16);
	crc_set_polynomial(0x1021U);
	crc_set_initial(0xFFFFU);
	crc_set_reverse_input(CRC_CR_REV_IN_NONE);
	crc_reverse_output_disable();
	crc_reset();
	for (unsigned i = 0; i < 8; i++) {
		CRC_DR8 = (uint8_t)s[i];
	}
	results.halfwords_bytes = CRC_DR;
	crc_reset();
	for (unsigned i = 0; i < 8; i += 2) {
		CRC_DR16 = (uint16_t)((uint8_t)s[i] << 8 | (uint8_t)s[i + 1]);
	}
	results.halfwords = CRC_DR;
	if (results.halfwords == results.halfwords_bytes) {
		results.ok |= 1U << OK_HALFWORDS;
	}

	defaults();
	crc_set_initial(0x5A5A5A5AU);
	crc_reset();
	results.init_reset = CRC_DR;
	if (results.init_reset == 0x5A5A5A5AU) {
		results.ok |= 1U << OK_INIT;
	}

	/* Reset values, from the RCC reset. */
	rcc_periph_reset_pulse(RST_CRC);
	results.default_cr = CRC_CR;
	results.default_pol = CRC_POL;
	results.default_init = CRC_INIT;
	if (results.default_cr == 0 && results.default_pol == CRC_POL_DEFAULT &&
	    results.default_init == 0xFFFFFFFFU) {
		results.ok |= 1U << OK_DEFAULTS;
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_CRC);
	gpio_clear(LED_PORT, LED_PIN);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_reset();
	test_vectors();
	test_chain_and_block();
	test_idr();
	test_speed();
	test_programmable();

	results.pass = results.ok == (1U << NOK) - 1;
	results.done = 1;

	gpio_set(LED_PORT, LED_PIN);
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (cycles_since(start) < rcc_ahb_frequency / 20) {
				continue;
			}
			gpio_toggle(LED_PORT, LED_PIN);
		}
	}
}
