/*
 * DMA self-test for the libopencm3 STM32H5 GPDMA support. No wiring.
 *
 *  - Memory-to-memory copies on all 16 channels (GPDMA1 and GPDMA2), with
 *    the transfer-complete and half-transfer flags.
 *  - Data widths: 8 and 16 bit copies (odd length, unaligned), 8 -> 32 bit
 *    (zero-extended) and 32 -> 8 bit (truncated).
 *  - Transfer-complete interrupts on GPDMA1 channel 0 and GPDMA2 channel 7.
 *  - Request selection above 63 (TIM3_UP is 81): the field is 8 bits wide,
 *    and a stale high bit from an earlier request mustn't survive; TIM3
 *    updates at 20 kHz pace 32 writes into TIM3_CCR1.
 *  - ADC1 conversions (VREFINT) moved to memory by the ADC1 request.
 *  - Triggers: a channel gated by another channel's transfer complete, and
 *    single transfers released by TIM2 TRGO at 10 kHz.
 *  - dma_disable_channel() stopping a running transfer.
 *  - A linked list of three blocks on GPDMA2.
 *  - A source stride (address offset) on 2D channel 7.
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * pass and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

/* General-purpose timers by register, so the test doesn't need the timer driver. */
#define TIM_CR1(t)	MMIO32((t) + 0x00U)
#define TIM_CR2(t)	MMIO32((t) + 0x04U)
#define TIM_DIER(t)	MMIO32((t) + 0x0CU)
#define TIM_EGR(t)	MMIO32((t) + 0x14U)
#define TIM_PSC(t)	MMIO32((t) + 0x28U)
#define TIM_ARR(t)	MMIO32((t) + 0x2CU)
#define TIM_CCR1(t)	MMIO32((t) + 0x34U)
#define TIM_DIER_UDE	(1U << 8)

/* CBR2 isn't in the common header; it's only on channels 6 and 7. */
#define DMA_CBR2(dma, n)	MMIO32(DMA_CHANNEL((dma), (n)) + 0x58U)

enum {
	OK_ALLCH, OK_FLAGS, OK_W8, OK_W16, OK_W8TO32, OK_W32TO8, OK_IRQ, OK_REQSEL, OK_TIM3,
	OK_ADC, OK_CHAIN, OK_TRIG, OK_DISABLE, OK_LL, OK_STRIDE, NOK
};

struct results {
	uint32_t allch_fail;		/* bit (controller * 8 + channel): data wrong */
	uint32_t allch_flags_fail;	/* same bits: TC or HT flag missing */
	uint32_t width[4];		/* 8, 16 bit: mismatches; 8->32, 32->8: first word */
	uint32_t irq_count[2];		/* GPDMA1 ch0, GPDMA2 ch7 */
	uint32_t reqsel_readback;
	uint32_t tim3_us, tim3_ccr1;	/* 32 TIM3_UP requests at 20 kHz */
	uint32_t vrefint_cal, adc_min, adc_max, adc_n;
	uint32_t chain_wait_bndt, chain_ok;	/* gated channel's BNDT before the trigger */
	uint32_t trig_1ms_words, trig_done;	/* TIM2 TRGO at 10 kHz */
	uint32_t dis_words, dis_words_later, dis_en;
	uint32_t ll_bad;		/* bit per block with wrong data */
	uint32_t ll_cllr;
	uint32_t stride_dst[8];
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t src[64], dst[64];
static uint16_t adc_buf[16];
static uint32_t lli[2][4];
static volatile uint32_t irq_count[2];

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

static bool wait_flag(uintptr_t dma, uint8_t ch, uint32_t flag, uint32_t timeout_us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!dma_get_interrupt_flag(dma, ch, flag)) {
		if (dwt_read_cycle_counter() - start > timeout_us * cycles_per_us()) {
			return false;
		}
	}
	return true;
}

static void fill(void)
{
	for (unsigned i = 0; i < 64; i++) {
		src[i] = 0xA5000000U + i * 0x00010203U;
		dst[i] = 0;
	}
}

/* Reset a channel and clear every configuration register. */
static void chan_prepare(uintptr_t dma, uint8_t ch)
{
	dma_channel_reset(dma, ch);
	DMA_CTR1(dma, ch) = 0;
	DMA_CTR2(dma, ch) = 0;
	DMA_CBR1(dma, ch) = 0;
	DMA_CLBAR(dma, ch) = 0;
	DMA_CLLR(dma, ch) = 0;
	if (ch >= 6) {
		DMA_CTR3(dma, ch) = 0;
		DMA_CBR2(dma, ch) = 0;
	}
	dma_clear_interrupt_flags(dma, ch, DMA_ISR_FLAGS);
}

/* Set up a software-request memory-to-memory copy; don't start it. */
static void copy_setup(uintptr_t dma, uint8_t ch, const void *from, void *to,
		       uint16_t bytes, uint8_t sdw, uint8_t ddw)
{
	chan_prepare(dma, ch);
	dma_set_source_width(dma, ch, sdw);
	dma_set_destination_width(dma, ch, ddw);
	dma_enable_source_increment_mode(dma, ch);
	dma_enable_destination_increment_mode(dma, ch);
	dma_set_software_request(dma, ch);
	dma_set_source_address(dma, ch, (uintptr_t)from);
	dma_set_destination_address(dma, ch, (uintptr_t)to);
	dma_set_number_of_data(dma, ch, bytes);
}

static bool copy(uintptr_t dma, uint8_t ch, const void *from, void *to, uint16_t bytes,
		 uint8_t sdw, uint8_t ddw)
{
	copy_setup(dma, ch, from, to, bytes, sdw, ddw);
	dma_enable_channel(dma, ch);
	return wait_flag(dma, ch, DMA_TCIF, 10000);
}

static void test_all_channels(void)
{
	static const uintptr_t ctl[2] = { GPDMA1, GPDMA2 };

	for (unsigned c = 0; c < 2; c++) {
		for (uint8_t ch = 0; ch < 8; ch++) {
			const uint32_t bit = 1U << (c * 8 + ch);

			fill();
			const bool tc = copy(ctl[c], ch, src, dst, 64 * 4, DMA_CxTR1_DW_WORD,
					     DMA_CxTR1_DW_WORD);
			if (memcmp(src, dst, sizeof(src)) != 0) {
				results.allch_fail |= bit;
			}
			if (!tc || !dma_get_interrupt_flag(ctl[c], ch, DMA_HTIF)) {
				results.allch_flags_fail |= bit;
			}
		}
	}
	if (!results.allch_fail) {
		results.ok |= 1U << OK_ALLCH;
	}
	if (!results.allch_flags_fail) {
		results.ok |= 1U << OK_FLAGS;
	}
}

static void test_widths(void)
{
	uint8_t *s8 = (uint8_t *)src, *d8 = (uint8_t *)dst;
	unsigned bad;

	/* 33 bytes, to an odd destination address. */
	fill();
	copy(GPDMA1, 6, s8, d8 + 1, 33, DMA_CxTR1_DW_BYTE, DMA_CxTR1_DW_BYTE);
	bad = memcmp(s8, d8 + 1, 33) != 0;
	bad += d8[0] != 0 || d8[34] != 0;
	results.width[0] = bad;
	if (!bad) {
		results.ok |= 1U << OK_W8;
	}

	/* 17 half-words. */
	fill();
	copy(GPDMA1, 6, src, dst, 34, DMA_CxTR1_DW_HALF_WORD, DMA_CxTR1_DW_HALF_WORD);
	bad = memcmp(src, dst, 34) != 0;
	bad += ((uint16_t *)dst)[17] != 0;
	results.width[1] = bad;
	if (!bad) {
		results.ok |= 1U << OK_W16;
	}

	/* 8 bytes to 8 words: zero-extended. */
	fill();
	for (unsigned i = 0; i < 8; i++) {
		s8[i] = 0x81 + i;
	}
	copy(GPDMA1, 6, s8, dst, 8, DMA_CxTR1_DW_BYTE, DMA_CxTR1_DW_WORD);
	results.width[2] = dst[0];
	bad = 0;
	for (unsigned i = 0; i < 8; i++) {
		bad += dst[i] != 0x81U + i;
	}
	bad += dst[8] != 0;
	if (!bad) {
		results.ok |= 1U << OK_W8TO32;
	}

	/* 8 words to 8 bytes: the low byte of each. */
	fill();
	copy(GPDMA1, 6, src, d8, 32, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_BYTE);
	results.width[3] = dst[0];
	bad = 0;
	for (unsigned i = 0; i < 8; i++) {
		bad += d8[i] != (uint8_t)src[i];
	}
	bad += d8[8] != 0;
	if (!bad) {
		results.ok |= 1U << OK_W32TO8;
	}
}

void gpdma1_channel0_isr(void)
{
	dma_clear_interrupt_flags(GPDMA1, 0, DMA_TCIF);
	irq_count[0]++;
}

void gpdma2_channel7_isr(void)
{
	dma_clear_interrupt_flags(GPDMA2, 7, DMA_TCIF);
	irq_count[1]++;
}

static void test_irq(void)
{
	nvic_enable_irq(NVIC_GPDMA1_CHANNEL0_IRQ);
	nvic_enable_irq(NVIC_GPDMA2_CHANNEL7_IRQ);
	fill();
	copy_setup(GPDMA1, 0, src, dst, 64, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	dma_enable_interrupts(GPDMA1, 0, DMA_TCIF);
	copy_setup(GPDMA2, 7, src + 32, dst + 32, 64, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	dma_enable_interrupts(GPDMA2, 7, DMA_TCIF);
	dma_enable_channel(GPDMA1, 0);
	dma_enable_channel(GPDMA2, 7);
	delay_us(100);
	dma_disable_interrupts(GPDMA1, 0, DMA_TCIF);
	dma_disable_interrupts(GPDMA2, 7, DMA_TCIF);
	nvic_disable_irq(NVIC_GPDMA1_CHANNEL0_IRQ);
	nvic_disable_irq(NVIC_GPDMA2_CHANNEL7_IRQ);
	results.irq_count[0] = irq_count[0];
	results.irq_count[1] = irq_count[1];
	if (irq_count[0] == 1 && irq_count[1] == 1 && memcmp(src, dst, 64) == 0 &&
	    memcmp(src + 32, dst + 32, 64) == 0) {
		results.ok |= 1U << OK_IRQ;
	}
}

/* Timer at 1 MHz; APB1 is undivided, so the timer clock is HCLK. */
static void timer_setup(uint32_t tim, uint32_t hz)
{
	TIM_CR1(tim) = 0;
	TIM_PSC(tim) = cycles_per_us() - 1U;
	TIM_ARR(tim) = 1000000U / hz - 1U;
	TIM_EGR(tim) = 1;
	TIM_CR2(tim) = 0x2U << 4;	/* TRGO on update */
}

static void test_tim3_request(void)
{
	rcc_periph_clock_enable(RCC_TIM3);
	rcc_periph_reset_pulse(RST_TIM3);
	timer_setup(TIM3_BASE, 20000);

	fill();
	for (unsigned i = 0; i < 32; i++) {
		src[i] = 100 + i;
	}
	chan_prepare(GPDMA1, 2);
	dma_set_source_width(GPDMA1, 2, DMA_CxTR1_DW_WORD);
	dma_set_destination_width(GPDMA1, 2, DMA_CxTR1_DW_WORD);
	dma_enable_source_increment_mode(GPDMA1, 2);
	dma_set_hardware_request(GPDMA1, 2);
	dma_set_destination_flow_control(GPDMA1, 2);
	/* A request with bits 6 and 7 set first: they must be cleared. */
	dma_request_select(GPDMA1, 2, 0xC8);
	dma_request_select(GPDMA1, 2, GPDMA_CxTR2_REQSEL_TIM3_UP);
	results.reqsel_readback = DMA_CTR2(GPDMA1, 2) & 0xFFU;
	if (results.reqsel_readback == GPDMA_CxTR2_REQSEL_TIM3_UP) {
		results.ok |= 1U << OK_REQSEL;
	}
	dma_set_source_address(GPDMA1, 2, (uintptr_t)src);
	dma_set_destination_address(GPDMA1, 2, (uintptr_t)&TIM_CCR1(TIM3_BASE));
	dma_set_number_of_data(GPDMA1, 2, 32 * 4);
	dma_enable_channel(GPDMA1, 2);

	TIM_DIER(TIM3_BASE) = TIM_DIER_UDE;
	const uint32_t start = dwt_read_cycle_counter();
	TIM_CR1(TIM3_BASE) = 1;
	const bool tc = wait_flag(GPDMA1, 2, DMA_TCIF, 10000);
	results.tim3_us = (dwt_read_cycle_counter() - start) / cycles_per_us();
	TIM_CR1(TIM3_BASE) = 0;
	TIM_DIER(TIM3_BASE) = 0;
	results.tim3_ccr1 = TIM_CCR1(TIM3_BASE);
	/* 32 updates at 50 us, the first one after a full period. */
	if (tc && results.tim3_us >= 1550 && results.tim3_us <= 1650 &&
	    results.tim3_ccr1 == 131) {
		results.ok |= 1U << OK_TIM3;
	}
}

static void test_adc(void)
{
	uint8_t channel = ADC_CHANNEL_VREF;

	rcc_periph_clock_enable(RCC_ADC);
	rcc_periph_reset_pulse(RST_ADC);
	rcc_set_peripheral_clk_sel(ADC1, RCC_CCIPR5_ADCDACSEL_HCLK);
	adc_set_clk_source(ADC1, ADC_CCR_CKMODE_CKX);
	adc_set_clk_prescale(ADC1, ADC_CCR_PRESC_DIV4);
	adc_disable_deeppwd(ADC1);
	adc_enable_regulator(ADC1);
	delay_us(30);
	adc_calibrate(ADC1);
	delay_us(1);
	adc_power_on(ADC1);
	adc_enable_vrefint();
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_640DOT5CYC);
	adc_set_regular_sequence(ADC1, 1, &channel);
	adc_set_continuous_conversion_mode(ADC1);
	adc_enable_dma(ADC1);

	chan_prepare(GPDMA1, 3);
	dma_set_source_width(GPDMA1, 3, DMA_CxTR1_DW_HALF_WORD);
	dma_set_destination_width(GPDMA1, 3, DMA_CxTR1_DW_HALF_WORD);
	dma_enable_destination_increment_mode(GPDMA1, 3);
	dma_set_hardware_request(GPDMA1, 3);
	dma_request_select(GPDMA1, 3, GPDMA_CxTR2_REQSEL_ADC1);
	dma_set_source_address(GPDMA1, 3, (uintptr_t)&ADC_DR(ADC1));
	dma_set_destination_address(GPDMA1, 3, (uintptr_t)adc_buf);
	dma_set_number_of_data(GPDMA1, 3, sizeof(adc_buf));
	dma_enable_channel(GPDMA1, 3);

	adc_start_conversion_regular(ADC1);
	const bool tc = wait_flag(GPDMA1, 3, DMA_TCIF, 20000);
	ADC_CR(ADC1) |= ADC_CR_ADSTP;
	while (ADC_CR(ADC1) & ADC_CR_ADSTP) {
		continue;
	}
	adc_disable_dma(ADC1);

	results.vrefint_cal = ST_VREFINT_CAL;
	results.adc_min = 0xFFFF;
	for (unsigned i = 0; i < 16; i++) {
		if (adc_buf[i] != 0) {
			results.adc_n++;
		}
		if (adc_buf[i] < results.adc_min) {
			results.adc_min = adc_buf[i];
		}
		if (adc_buf[i] > results.adc_max) {
			results.adc_max = adc_buf[i];
		}
	}
	if (tc && results.adc_n == 16 && results.adc_max - results.adc_min < 30 &&
	    results.adc_min + 60 > results.vrefint_cal && results.adc_max < results.vrefint_cal + 60) {
		results.ok |= 1U << OK_ADC;
	}
}

/* Channel 5 waits for channel 4's transfer complete. */
static void test_chain(void)
{
	fill();
	copy_setup(GPDMA1, 5, src, dst + 32, 32 * 4, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	dma_trigger_select(GPDMA1, 5, GPDMA_CxTR2_TRIGSEL_GPDMA1_CH4_TCF);
	dma_set_trigger_mode(GPDMA1, 5, DMA_CxTR2_TRIGM_BLOCK);
	dma_set_trigger_polarity(GPDMA1, 5, DMA_CxTR2_TRIGPOL_RISING);
	dma_enable_channel(GPDMA1, 5);
	delay_us(100);
	results.chain_wait_bndt = dma_get_number_of_data(GPDMA1, 5);
	const bool early = dma_get_interrupt_flag(GPDMA1, 5, DMA_TCIF) || dst[32] != 0;

	const bool tc4 = copy(GPDMA1, 4, src + 32, dst, 32 * 4, DMA_CxTR1_DW_WORD,
			      DMA_CxTR1_DW_WORD);
	const bool tc5 = wait_flag(GPDMA1, 5, DMA_TCIF, 1000);
	results.chain_ok = (early ? 0U : 1U) | tc4 << 1 | tc5 << 2 |
			   (memcmp(src, dst + 32, 128) == 0) << 3 |
			   (memcmp(src + 32, dst, 128) == 0) << 4;
	if (results.chain_ok == 0x1F && results.chain_wait_bndt == 128) {
		results.ok |= 1U << OK_CHAIN;
	}
}

/* One word per TIM2 TRGO, at 10 kHz. */
static void trig_setup(uint16_t words)
{
	rcc_periph_clock_enable(RCC_TIM2);
	rcc_periph_reset_pulse(RST_TIM2);
	timer_setup(TIM2_BASE, 10000);
	fill();
	copy_setup(GPDMA1, 1, src, dst, words * 4, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	dma_trigger_select(GPDMA1, 1, GPDMA_CxTR2_TRIGSEL_TIM2_TRGO);
	dma_set_trigger_mode(GPDMA1, 1, DMA_CxTR2_TRIGM_SINGLE_BURST);
	dma_set_trigger_polarity(GPDMA1, 1, DMA_CxTR2_TRIGPOL_RISING);
	dma_enable_channel(GPDMA1, 1);
}

static unsigned words_copied(void)
{
	unsigned n = 0;

	while (n < 64 && dst[n] == src[n]) {
		n++;
	}
	return n;
}

static void test_timer_trigger(void)
{
	trig_setup(16);
	delay_us(200);
	const bool early = words_copied() != 0;

	TIM_CR1(TIM2_BASE) = 1;
	delay_us(1000);
	results.trig_1ms_words = words_copied();
	results.trig_done = wait_flag(GPDMA1, 1, DMA_TCIF, 2000) && words_copied() == 16 &&
			    dst[16] == 0;
	TIM_CR1(TIM2_BASE) = 0;
	if (!early && results.trig_done && results.trig_1ms_words >= 9 &&
	    results.trig_1ms_words <= 11) {
		results.ok |= 1U << OK_TRIG;
	}
}

static void test_disable(void)
{
	trig_setup(64);
	TIM_CR1(TIM2_BASE) = 1;
	delay_us(550);
	dma_disable_channel(GPDMA1, 1);
	results.dis_words = words_copied();
	delay_us(1000);
	results.dis_words_later = words_copied();
	results.dis_en = DMA_CCR(GPDMA1, 1) & DMA_CxCR_EN;
	TIM_CR1(TIM2_BASE) = 0;
	if (results.dis_words >= 4 && results.dis_words <= 6 &&
	    results.dis_words_later == results.dis_words && !results.dis_en) {
		results.ok |= 1U << OK_DISABLE;
	}
}

/* Three blocks on GPDMA2 channel 1: one in the registers, two linked. */
static void test_linked_list(void)
{
	const uint32_t upd = DMA_CxLLR_UB1 | DMA_CxLLR_USA | DMA_CxLLR_UDA | DMA_CxLLR_ULL;

	fill();
	copy_setup(GPDMA2, 1, src, dst, 16 * 4, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	lli[0][0] = 8 * 4;
	lli[0][1] = (uintptr_t)(src + 16);
	lli[0][2] = (uintptr_t)(dst + 24);
	lli[0][3] = ((uintptr_t)lli[1] & 0xFFFCU) | upd;
	lli[1][0] = 4 * 4;
	lli[1][1] = (uintptr_t)(src + 32);
	lli[1][2] = (uintptr_t)(dst + 40);
	lli[1][3] = 0;
	dma_setup_linked_list(GPDMA2, 1, (const uintptr_t *)lli[0], upd);
	dma_enable_channel(GPDMA2, 1);

	const uint32_t start = dwt_read_cycle_counter();
	while ((DMA_CCR(GPDMA2, 1) & DMA_CxCR_EN) &&
	       dwt_read_cycle_counter() - start < 10000 * cycles_per_us()) {
		continue;
	}
	results.ll_cllr = DMA_CLLR(GPDMA2, 1);
	results.ll_bad = (memcmp(src, dst, 64) != 0) | (memcmp(src + 16, dst + 24, 32) != 0) << 1 |
			 (memcmp(src + 32, dst + 40, 16) != 0) << 2 |
			 (dst[16] != 0 || dst[32] != 0 || dst[44] != 0) << 3 |
			 ((DMA_CCR(GPDMA2, 1) & DMA_CxCR_EN) != 0) << 4;
	if (!results.ll_bad && results.ll_cllr == 0) {
		results.ok |= 1U << OK_LL;
	}
}

/* Source offset 4 after each word on channel 7: every other word. */
static void test_stride(void)
{
	bool good = true;

	fill();
	copy_setup(GPDMA1, 7, src, dst, 8 * 4, DMA_CxTR1_DW_WORD, DMA_CxTR1_DW_WORD);
	dma_set_source_stride(GPDMA1, 7, 4);
	dma_enable_channel(GPDMA1, 7);
	good &= wait_flag(GPDMA1, 7, DMA_TCIF, 1000);
	for (unsigned i = 0; i < 8; i++) {
		results.stride_dst[i] = dst[i];
		good &= dst[i] == src[2 * i];
	}
	good &= dst[8] == 0;
	if (good) {
		results.ok |= 1U << OK_STRIDE;
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_GPDMA1);
	rcc_periph_clock_enable(RCC_GPDMA2);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_all_channels();
	test_widths();
	test_irq();
	test_tim3_request();
	test_adc();
	test_chain();
	test_timer_trigger();
	test_disable();
	test_linked_list();
	test_stride();

	results.pass = results.ok == (1U << NOK) - 1;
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
