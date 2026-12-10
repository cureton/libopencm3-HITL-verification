/*
 * CRC calculation unit self-test for the STM32F411, no wiring: libopencm3's
 * stm32/crc.h against a software model and published check values.
 * The same checks on every board (generated from one template), with
 * each board's own clock and LED.
 *
 * The fixed unit computes CRC-32 with polynomial 0x04C11DB7, initial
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
 *  - OK_IDR: CRC_IDR, the free data register, holds 8 bits and keeps
 *    its value across crc_reset().
 *  - OK_SPEED: crc_calculate_block() against the software model, in core
 *    cycles per word (the hardware must be faster).
 *
 * Runs the core at 96 MHz from the 25 MHz crystal. Results are in `results`; the LED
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
	OK_RESET, OK_VECTORS, OK_CHAIN, OK_BLOCK, OK_RANDOM, OK_MIDRESET, OK_IDR, OK_SPEED, NOK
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
	const uint32_t want = 8 == 32 ? 0xFFFFFFFFU : (1U << 8) - 1;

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

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_CRC);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_reset();
	test_vectors();
	test_chain_and_block();
	test_idr();
	test_speed();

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
