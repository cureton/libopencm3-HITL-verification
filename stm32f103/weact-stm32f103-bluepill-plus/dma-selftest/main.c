/*
 * DMA self-test for the libopencm3 STM32F1 DMA support on the STM32F103
 * (DMA1, 7 channels; the medium-density parts have no DMA2). Needs no
 * wiring.
 *
 *  - Memory-to-memory copies on all 7 channels, with the TC and HT flags.
 *  - Data width conversion: 8-bit source to 32-bit destination. The F1 has
 *    no FIFO, so each byte is zero-extended into its own word (RM0008
 *    "Programmable data width"), unlike the F4's packing.
 *  - Transfer-complete interrupts on every channel's vector.
 *  - A peripheral request: TIM3_UP (DMA1 channel 3) paces 16 writes to
 *    TIM3_CCR1, one per 100 us timer update.
 *  - ADC1 to memory (DMA1 channel 1) in circular mode: the channel wraps
 *    and keeps going, with HT and TC each buffer pass.
 *  - Stopping a running channel: EN clears and CNDTR is left part way.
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
#define NCH	7

/* Checks, one bit each in results.ok. */
enum { OK_M2M, OK_WIDTH, OK_IRQ, OK_TIM, OK_CIRC, OK_STOP, NOK };

struct results {
	uint32_t m2m_ok;		/* bit per channel (bit 0 = channel 1) */
	uint32_t m2m_flags[NCH];	/* TCIF << 1 | HTIF after each copy */
	uint32_t width_got[4];		/* first destination words */
	uint32_t irq_count[NCH];	/* TC interrupts per channel */
	uint32_t tim_ccr1, tim_ndtr;
	uint32_t tim_us;		/* time for 16 requests: about 1500 us */
	uint32_t circ_ht, circ_tc;	/* HT/TC interrupts in 20 ms */
	uint32_t circ_sample[2];	/* first and last sample in the buffer */
	uint32_t stop_en, stop_ndtr;
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint32_t src[NWORDS];
static uint32_t dst[NWORDS];
static volatile uint16_t adc_buf[16];
static uint16_t ccr_values[16];
static volatile uint32_t irq_counts[NCH];
static volatile uint32_t circ_ht, circ_tc;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void tc_isr(uint8_t ch)
{
	if (dma_get_interrupt_flag(DMA1, ch, DMA_TCIF)) {
		dma_clear_interrupt_flags(DMA1, ch, DMA_TCIF | DMA_HTIF);
		irq_counts[ch - 1]++;
	}
}

/* Channel 1 counts HT/TC for the circular test, or TC like the rest. */
void dma1_channel1_isr(void)
{
	if (DMA_CCR(DMA1, 1) & DMA_CCR_CIRC) {
		if (dma_get_interrupt_flag(DMA1, 1, DMA_HTIF)) {
			dma_clear_interrupt_flags(DMA1, 1, DMA_HTIF);
			circ_ht++;
		}
		if (dma_get_interrupt_flag(DMA1, 1, DMA_TCIF)) {
			dma_clear_interrupt_flags(DMA1, 1, DMA_TCIF);
			circ_tc++;
		}
		return;
	}
	tc_isr(1);
}
void dma1_channel2_isr(void) { tc_isr(2); }
void dma1_channel3_isr(void) { tc_isr(3); }
void dma1_channel4_isr(void) { tc_isr(4); }
void dma1_channel5_isr(void) { tc_isr(5); }
void dma1_channel6_isr(void) { tc_isr(6); }
void dma1_channel7_isr(void) { tc_isr(7); }

static const uint8_t irqs[NCH] = {
	NVIC_DMA1_CHANNEL1_IRQ, NVIC_DMA1_CHANNEL2_IRQ, NVIC_DMA1_CHANNEL3_IRQ,
	NVIC_DMA1_CHANNEL4_IRQ, NVIC_DMA1_CHANNEL5_IRQ, NVIC_DMA1_CHANNEL6_IRQ,
	NVIC_DMA1_CHANNEL7_IRQ,
};

static bool wait_tc(uint8_t ch)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!dma_get_interrupt_flag(DMA1, ch, DMA_TCIF)) {
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			return false;
		}
	}
	return true;
}

/* Memory to memory: the peripheral address is the source (DIR = 0). */
static void m2m_setup(uint8_t ch, const void *from, void *to, uint16_t n,
		      uint32_t psize, uint32_t msize)
{
	dma_channel_reset(DMA1, ch);
	dma_enable_mem2mem_mode(DMA1, ch);
	dma_set_read_from_peripheral(DMA1, ch);
	dma_set_peripheral_address(DMA1, ch, (uint32_t)from);
	dma_set_memory_address(DMA1, ch, (uint32_t)to);
	dma_enable_peripheral_increment_mode(DMA1, ch);
	dma_enable_memory_increment_mode(DMA1, ch);
	dma_set_peripheral_size(DMA1, ch, psize);
	dma_set_memory_size(DMA1, ch, msize);
	dma_set_number_of_data(DMA1, ch, n);
}

static void test_m2m(void)
{
	for (uint8_t ch = 1; ch <= NCH; ch++) {
		for (unsigned i = 0; i < NWORDS; i++) {
			src[i] = 0x01010101U * ch ^ i * 0x9E3779B1U;
			dst[i] = 0;
		}
		m2m_setup(ch, src, dst, NWORDS, DMA_CCR_PSIZE_32BIT, DMA_CCR_MSIZE_32BIT);
		dma_enable_channel(DMA1, ch);
		const bool tc = wait_tc(ch);

		results.m2m_flags[ch - 1] = dma_get_interrupt_flag(DMA1, ch, DMA_TCIF) << 1 |
					    dma_get_interrupt_flag(DMA1, ch, DMA_HTIF);
		if (tc && results.m2m_flags[ch - 1] == 3 &&
		    memcmp(src, dst, sizeof(src)) == 0 &&
		    dma_get_number_of_data(DMA1, ch) == 0) {
			results.m2m_ok |= 1U << (ch - 1);
		}
		dma_channel_reset(DMA1, ch);
	}
	if (results.m2m_ok == (1U << NCH) - 1) {
		results.ok |= 1U << OK_M2M;
	}
}

/* 8-bit source, 32-bit destination: each byte lands zero-extended. */
static void test_width(void)
{
	static const uint8_t bytes[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };

	memset(dst, 0xEE, sizeof(dst));
	m2m_setup(2, bytes, dst, 8, DMA_CCR_PSIZE_8BIT, DMA_CCR_MSIZE_32BIT);
	dma_enable_channel(DMA1, 2);
	const bool tc = wait_tc(2);

	dma_channel_reset(DMA1, 2);
	bool ok = tc && dst[8] == 0xEEEEEEEEU;

	for (unsigned i = 0; i < 8; i++) {
		ok = ok && dst[i] == bytes[i];
	}
	for (unsigned i = 0; i < 4; i++) {
		results.width_got[i] = dst[i];
	}
	if (ok) {
		results.ok |= 1U << OK_WIDTH;
	}
}

static void test_irqs(void)
{
	for (uint8_t ch = 1; ch <= NCH; ch++) {
		m2m_setup(ch, src, dst, NWORDS, DMA_CCR_PSIZE_32BIT, DMA_CCR_MSIZE_32BIT);
		dma_enable_transfer_complete_interrupt(DMA1, ch);
		nvic_enable_irq(irqs[ch - 1]);
		dma_enable_channel(DMA1, ch);
		const uint32_t start = dwt_read_cycle_counter();

		while (!irq_counts[ch - 1] && cycles_since(start) < rcc_ahb_frequency / 100) {
			continue;
		}
		nvic_disable_irq(irqs[ch - 1]);
		dma_channel_reset(DMA1, ch);
	}
	bool ok = true;

	for (unsigned i = 0; i < NCH; i++) {
		results.irq_count[i] = irq_counts[i];
		ok = ok && irq_counts[i] == 1;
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

/* TIM3 update requests, DMA1 channel 3, write CCR1. */
static void tim3_dma_setup(uint16_t n)
{
	dma_channel_reset(DMA1, 3);
	dma_set_read_from_memory(DMA1, 3);
	dma_set_peripheral_address(DMA1, 3, (uint32_t)&TIM_CCR1(TIM3));
	dma_set_memory_address(DMA1, 3, (uint32_t)ccr_values);
	dma_set_peripheral_size(DMA1, 3, DMA_CCR_PSIZE_16BIT);
	dma_set_memory_size(DMA1, 3, DMA_CCR_MSIZE_16BIT);
	dma_enable_memory_increment_mode(DMA1, 3);
	dma_set_number_of_data(DMA1, 3, n);
	dma_enable_channel(DMA1, 3);
}

static void test_timer(void)
{
	for (unsigned i = 0; i < 16; i++) {
		ccr_values[i] = (uint16_t)(0x100 + i);
	}
	tim3_dma_setup(16);
	const uint32_t start = dwt_read_cycle_counter();

	tim3_start(100);
	const bool tc = wait_tc(3);

	results.tim_us = cycles_since(start) / (rcc_ahb_frequency / 1000000);
	timer_disable_counter(TIM3);
	results.tim_ccr1 = TIM_CCR1(TIM3);
	results.tim_ndtr = dma_get_number_of_data(DMA1, 3);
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
	dma_disable_channel(DMA1, 3);
	const uint32_t n_stop = dma_get_number_of_data(DMA1, 3);
	const uint32_t t1 = dwt_read_cycle_counter();

	while (cycles_since(t1) < rcc_ahb_frequency / 1000 * 3) {	/* 3 more updates */
		continue;
	}
	timer_disable_counter(TIM3);
	results.stop_en = !!(DMA_CCR(DMA1, 3) & DMA_CCR_EN);
	results.stop_ndtr = dma_get_number_of_data(DMA1, 3);
	/* Stopped part way, and no more transfers after EN was cleared. */
	if (!results.stop_en && results.stop_ndtr >= 9 && results.stop_ndtr <= 12 &&
	    results.stop_ndtr == n_stop && !dma_get_interrupt_flag(DMA1, 3, DMA_TCIF)) {
		results.ok |= 1U << OK_STOP;
	}
	dma_channel_reset(DMA1, 3);
}

/* ADC1 continuous on VREFINT into a 16-sample circular buffer, 20 ms. */
static void test_circular(void)
{
	uint8_t ch[1] = { ADC_CHANNEL_VREF };

	rcc_periph_reset_pulse(RST_ADC1);
	rcc_set_adcpre(RCC_CFGR_ADCPRE_DIV6);			/* 12 MHz */
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_239DOT5CYC);
	adc_power_on(ADC1);
	const uint32_t t0 = dwt_read_cycle_counter();

	while (cycles_since(t0) < rcc_ahb_frequency / 100000) {
		continue;
	}
	adc_reset_calibration(ADC1);
	adc_calibrate(ADC1);
	adc_enable_temperature_sensor();
	adc_set_regular_sequence(ADC1, 1, ch);
	adc_set_continuous_conversion_mode(ADC1);
	adc_enable_external_trigger_regular(ADC1, ADC_CR2_EXTSEL_SWSTART);
	adc_enable_dma(ADC1);

	dma_channel_reset(DMA1, 1);
	dma_set_read_from_peripheral(DMA1, 1);
	dma_set_peripheral_address(DMA1, 1, (uint32_t)&ADC_DR(ADC1));
	dma_set_memory_address(DMA1, 1, (uint32_t)adc_buf);
	dma_set_peripheral_size(DMA1, 1, DMA_CCR_PSIZE_16BIT);
	dma_set_memory_size(DMA1, 1, DMA_CCR_MSIZE_16BIT);
	dma_enable_memory_increment_mode(DMA1, 1);
	dma_enable_circular_mode(DMA1, 1);
	dma_set_number_of_data(DMA1, 1, 16);
	dma_enable_half_transfer_interrupt(DMA1, 1);
	dma_enable_transfer_complete_interrupt(DMA1, 1);
	nvic_enable_irq(NVIC_DMA1_CHANNEL1_IRQ);
	dma_enable_channel(DMA1, 1);

	/* 252 ADC clocks per sample at 12 MHz: 21 us, so 16 take 336 us. */
	adc_start_conversion_regular(ADC1);
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < rcc_ahb_frequency / 50) {
		continue;
	}
	adc_disable_dma(ADC1);
	adc_set_single_conversion_mode(ADC1);
	nvic_disable_irq(NVIC_DMA1_CHANNEL1_IRQ);
	dma_channel_reset(DMA1, 1);
	results.circ_ht = circ_ht;
	results.circ_tc = circ_tc;
	results.circ_sample[0] = adc_buf[0];
	results.circ_sample[1] = adc_buf[15];

	/* About 20000 / 336 = 59 passes, each with one HT and one TC. */
	if (circ_tc >= 55 && circ_tc <= 62 &&
	    (circ_ht == circ_tc || circ_ht == circ_tc + 1) &&
	    adc_buf[0] > 1000 && adc_buf[0] < 2000 &&
	    adc_buf[15] > 1000 && adc_buf[15] < 2000) {
		results.ok |= 1U << OK_CIRC;
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_DMA1);
	rcc_periph_clock_enable(RCC_TIM3);
	rcc_periph_clock_enable(RCC_ADC1);
	led_off();
	led_setup();

	test_m2m();
	test_width();
	test_irqs();
	test_timer();
	test_circular();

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
