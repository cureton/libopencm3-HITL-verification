/*
 * DMA self-test for the libopencm3 STM32F4 DMA support on the STM32F411.
 * Needs no wiring.
 *
 *  - Memory-to-memory copies on all 8 DMA2 streams (DMA1 can't do them),
 *    with the TC and HT flags.
 *  - Data width packing (8-bit source, 32-bit destination) through the
 *    FIFO, and FIFO mode with INCR4 bursts.
 *  - Transfer-complete interrupts on every DMA2 stream vector.
 *  - A peripheral request: TIM3_UP (DMA1 stream 2, channel 5) paces 16
 *    writes to TIM3_CCR1, one per 100 us timer update.
 *  - ADC1 to memory (DMA2 stream 0, channel 0), in double-buffer mode:
 *    the stream switches between two buffers and keeps going.
 *  - Stopping a running stream: EN reads back 0 and NDTR is left part way.
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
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
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NWORDS	64

/* Checks, one bit each in results.ok. */
enum { OK_M2M, OK_PACK, OK_BURST, OK_IRQ, OK_TIM, OK_DBM, OK_STOP, NOK };

struct results {
	uint32_t m2m_ok;		/* bit per DMA2 stream */
	uint32_t m2m_flags[8];		/* TCIF << 1 | HTIF after each copy */
	uint32_t pack_got[4];		/* first destination words */
	uint32_t irq_count[8];		/* TC interrupts per stream */
	uint32_t tim_ccr1, tim_ndtr;
	uint32_t tim_us;		/* time for 16 requests: about 1500 us */
	uint32_t dbm_tc;		/* buffer switches seen */
	uint32_t dbm_ct_seen;		/* bit 0: CT was 0, bit 1: CT was 1 */
	uint32_t dbm_sample[2];		/* first sample in each buffer */
	uint32_t stop_en, stop_ndtr;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t src[NWORDS] __attribute__((aligned(16)));
static uint32_t dst[NWORDS] __attribute__((aligned(16)));
static volatile uint16_t adc_buf[2][8];
static uint16_t ccr_values[16];
static volatile uint32_t irq_counts[8];

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void tc_isr(uint8_t stream)
{
	if (dma_get_interrupt_flag(DMA2, stream, DMA_TCIF)) {
		dma_clear_interrupt_flags(DMA2, stream, DMA_TCIF | DMA_HTIF);
		irq_counts[stream]++;
	}
}

void dma2_stream0_isr(void) { tc_isr(0); }
void dma2_stream1_isr(void) { tc_isr(1); }
void dma2_stream2_isr(void) { tc_isr(2); }
void dma2_stream3_isr(void) { tc_isr(3); }
void dma2_stream4_isr(void) { tc_isr(4); }
void dma2_stream5_isr(void) { tc_isr(5); }
void dma2_stream6_isr(void) { tc_isr(6); }
void dma2_stream7_isr(void) { tc_isr(7); }

static const uint8_t dma2_irq[8] = {
	NVIC_DMA2_STREAM0_IRQ, NVIC_DMA2_STREAM1_IRQ, NVIC_DMA2_STREAM2_IRQ,
	NVIC_DMA2_STREAM3_IRQ, NVIC_DMA2_STREAM4_IRQ, NVIC_DMA2_STREAM5_IRQ,
	NVIC_DMA2_STREAM6_IRQ, NVIC_DMA2_STREAM7_IRQ
};

static void fill(uint32_t salt)
{
	for (unsigned i = 0; i < NWORDS; i++) {
		src[i] = (i + 1) * 0x9E3779B1U ^ salt;
		dst[i] = 0;
	}
}

/* Memory to memory: the "peripheral" side is the source. */
static void m2m_setup(uint8_t stream, uint32_t psize, uint32_t msize, uint16_t n)
{
	dma_stream_reset(DMA2, stream);
	dma_set_transfer_mode(DMA2, stream, DMA_SxCR_DIR_MEM_TO_MEM);
	dma_set_peripheral_address(DMA2, stream, (uint32_t)src);
	dma_set_memory_address(DMA2, stream, (uint32_t)dst);
	dma_set_peripheral_size(DMA2, stream, psize);
	dma_set_memory_size(DMA2, stream, msize);
	dma_enable_peripheral_increment_mode(DMA2, stream);
	dma_enable_memory_increment_mode(DMA2, stream);
	dma_set_number_of_data(DMA2, stream, n);
}

static bool wait_tc(uint32_t dma, uint8_t stream)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!dma_get_interrupt_flag(dma, stream, DMA_TCIF)) {
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			return false;
		}
	}
	return true;
}

static void test_m2m(void)
{
	for (uint8_t s = 0; s < 8; s++) {
		fill(s);
		m2m_setup(s, DMA_SxCR_PSIZE_32BIT, DMA_SxCR_MSIZE_32BIT, NWORDS);
		dma_enable_stream(DMA2, s);
		const bool tc = wait_tc(DMA2, s);

		results.m2m_flags[s] = (uint32_t)tc << 1 |
				       dma_get_interrupt_flag(DMA2, s, DMA_HTIF);
		if (tc && results.m2m_flags[s] == 3 && !memcmp(src, dst, sizeof(src))) {
			results.m2m_ok |= 1U << s;
		}
	}
	if (results.m2m_ok == 0xFF) {
		results.ok |= 1U << OK_M2M;
	}

	/* Packing: 16 bytes in, 4 words out (FIFO needed: no direct mode). */
	fill(0x55);
	m2m_setup(1, DMA_SxCR_PSIZE_8BIT, DMA_SxCR_MSIZE_32BIT, 16);
	dma_enable_fifo_mode(DMA2, 1);
	dma_set_fifo_threshold(DMA2, 1, DMA_SxFCR_FTH_4_4_FULL);
	dma_enable_stream(DMA2, 1);
	bool ok = wait_tc(DMA2, 1);

	for (unsigned i = 0; i < 4; i++) {
		results.pack_got[i] = dst[i];
	}
	if (ok && !memcmp(src, dst, 16) && dst[4] == 0) {
		results.ok |= 1U << OK_PACK;
	}

	/* FIFO with 4-beat bursts on both sides. */
	fill(0xAA);
	m2m_setup(2, DMA_SxCR_PSIZE_32BIT, DMA_SxCR_MSIZE_32BIT, NWORDS);
	dma_enable_fifo_mode(DMA2, 2);
	dma_set_fifo_threshold(DMA2, 2, DMA_SxFCR_FTH_4_4_FULL);
	dma_set_memory_burst(DMA2, 2, DMA_SxCR_MBURST_INCR4);
	dma_set_peripheral_burst(DMA2, 2, DMA_SxCR_PBURST_INCR4);
	dma_enable_stream(DMA2, 2);
	ok = wait_tc(DMA2, 2);
	if (ok && !memcmp(src, dst, sizeof(src)) &&
	    !dma_get_interrupt_flag(DMA2, 2, DMA_TEIF | DMA_FEIF)) {
		results.ok |= 1U << OK_BURST;
	}
}

static void test_irqs(void)
{
	for (uint8_t s = 0; s < 8; s++) {
		fill(s + 10);
		m2m_setup(s, DMA_SxCR_PSIZE_32BIT, DMA_SxCR_MSIZE_32BIT, 8);
		dma_enable_transfer_complete_interrupt(DMA2, s);
		nvic_enable_irq(dma2_irq[s]);
		dma_enable_stream(DMA2, s);
	}
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < rcc_ahb_frequency / 1000) {
		continue;
	}
	bool ok = true;

	for (uint8_t s = 0; s < 8; s++) {
		nvic_disable_irq(dma2_irq[s]);
		dma_stream_reset(DMA2, s);
		results.irq_count[s] = irq_counts[s];
		ok = ok && irq_counts[s] == 1;
	}
	if (ok) {
		results.ok |= 1U << OK_IRQ;
	}
}

static void tim3_start(uint32_t period_us)
{
	rcc_periph_reset_pulse(RST_TIM3);
	timer_set_prescaler(TIM3, rcc_get_timer_clk_freq(TIM3) / 1000000 - 1);
	timer_set_period(TIM3, period_us - 1);
	timer_generate_event(TIM3, TIM_EGR_UG);
	timer_clear_flag(TIM3, TIM_SR_UIF);
	timer_enable_irq(TIM3, TIM_DIER_UDE);
	timer_enable_counter(TIM3);
}

/* TIM3 update requests, DMA1 stream 2 channel 5, write CCR1. */
static void tim3_dma_setup(uint16_t n)
{
	dma_stream_reset(DMA1, 2);
	dma_channel_select(DMA1, 2, DMA_SxCR_CHSEL_5);
	dma_set_transfer_mode(DMA1, 2, DMA_SxCR_DIR_MEM_TO_PERIPHERAL);
	dma_set_peripheral_address(DMA1, 2, (uint32_t)&TIM_CCR1(TIM3));
	dma_set_memory_address(DMA1, 2, (uint32_t)ccr_values);
	dma_set_peripheral_size(DMA1, 2, DMA_SxCR_PSIZE_16BIT);
	dma_set_memory_size(DMA1, 2, DMA_SxCR_MSIZE_16BIT);
	dma_enable_memory_increment_mode(DMA1, 2);
	dma_set_number_of_data(DMA1, 2, n);
	dma_enable_stream(DMA1, 2);
}

static void test_timer(void)
{
	for (unsigned i = 0; i < 16; i++) {
		ccr_values[i] = (uint16_t)(0x100 + i);
	}
	tim3_dma_setup(16);
	const uint32_t start = dwt_read_cycle_counter();

	tim3_start(100);
	const bool tc = wait_tc(DMA1, 2);

	results.tim_us = cycles_since(start) / (rcc_ahb_frequency / 1000000);
	timer_disable_counter(TIM3);
	results.tim_ccr1 = TIM_CCR1(TIM3);
	results.tim_ndtr = dma_get_number_of_data(DMA1, 2);
	if (tc && results.tim_ccr1 == 0x10F && results.tim_ndtr == 0 &&
	    results.tim_us >= 1400 && results.tim_us <= 1800) {
		results.ok |= 1U << OK_TIM;
	}

	/* Stop: 16 requests at 1 ms, stopped after about 5. */
	tim3_dma_setup(16);
	tim3_start(1000);
	const uint32_t t0 = dwt_read_cycle_counter();

	while (cycles_since(t0) < rcc_ahb_frequency / 1000 * 5 + rcc_ahb_frequency / 2000) {
		continue;
	}
	dma_disable_stream(DMA1, 2);
	const uint32_t t1 = dwt_read_cycle_counter();

	while ((DMA_SCR(DMA1, 2) & DMA_SxCR_EN) && cycles_since(t1) < rcc_ahb_frequency / 1000) {
		continue;
	}
	timer_disable_counter(TIM3);
	results.stop_en = !!(DMA_SCR(DMA1, 2) & DMA_SxCR_EN);
	results.stop_ndtr = dma_get_number_of_data(DMA1, 2);
	if (!results.stop_en && results.stop_ndtr >= 9 && results.stop_ndtr <= 12 &&
	    dma_get_interrupt_flag(DMA1, 2, DMA_TCIF)) {
		/* Suspending a stream ends it with TCIF set (RM0383 9.3.14). */
		results.ok |= 1U << OK_STOP;
	}
	dma_stream_reset(DMA1, 2);
}

/* ADC1 continuous on VREFINT into two 8-sample buffers, double-buffer mode. */
static void test_double_buffer(void)
{
	uint8_t ch[1] = { ADC_CHANNEL_VREF };

	rcc_periph_reset_pulse(RST_ADC);
	adc_set_clk_prescale(ADC_CCR_ADCPRE_BY4);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_480CYC);
	adc_enable_temperature_sensor();
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_set_continuous_conversion_mode(ADC1);
	adc_enable_dma(ADC1);
	adc_set_dma_continue(ADC1);
	adc_power_on(ADC1);

	dma_stream_reset(DMA2, 0);
	dma_channel_select(DMA2, 0, DMA_SxCR_CHSEL_0);
	dma_set_transfer_mode(DMA2, 0, DMA_SxCR_DIR_PERIPHERAL_TO_MEM);
	dma_set_peripheral_address(DMA2, 0, (uint32_t)&ADC_DR(ADC1));
	dma_set_memory_address(DMA2, 0, (uint32_t)adc_buf[0]);
	dma_set_memory_address_1(DMA2, 0, (uint32_t)adc_buf[1]);
	dma_set_peripheral_size(DMA2, 0, DMA_SxCR_PSIZE_16BIT);
	dma_set_memory_size(DMA2, 0, DMA_SxCR_MSIZE_16BIT);
	dma_enable_memory_increment_mode(DMA2, 0);
	dma_enable_double_buffer_mode(DMA2, 0);
	dma_set_number_of_data(DMA2, 0, 8);
	dma_enable_stream(DMA2, 0);

	const uint32_t start = dwt_read_cycle_counter();

	adc_start_conversion_regular(ADC1);
	/* 8 conversions take 8 * 492 / 24 MHz = 164 us: watch for ~2 ms. */
	while (cycles_since(start) < rcc_ahb_frequency / 500) {
		results.dbm_ct_seen |= 1U << dma_get_target(DMA2, 0);
		if (dma_get_interrupt_flag(DMA2, 0, DMA_TCIF)) {
			dma_clear_interrupt_flags(DMA2, 0, DMA_TCIF);
			results.dbm_tc++;
		}
	}
	dma_disable_stream(DMA2, 0);
	adc_set_single_conversion_mode(ADC1);
	results.dbm_sample[0] = adc_buf[0][0];
	results.dbm_sample[1] = adc_buf[1][0];

	const uint32_t cal = MMIO16(0x1FFF7A2AU);
	const bool near0 = results.dbm_sample[0] + 100 > cal && results.dbm_sample[0] < cal + 100;
	const bool near1 = results.dbm_sample[1] + 100 > cal && results.dbm_sample[1] < cal + 100;

	if (results.dbm_tc >= 8 && results.dbm_ct_seen == 3 && near0 && near1) {
		results.ok |= 1U << OK_DBM;
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_DMA1);
	rcc_periph_clock_enable(RCC_DMA2);
	rcc_periph_clock_enable(RCC_TIM3);
	rcc_periph_clock_enable(RCC_ADC1);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	test_m2m();
	test_irqs();
	test_timer();
	test_double_buffer();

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
