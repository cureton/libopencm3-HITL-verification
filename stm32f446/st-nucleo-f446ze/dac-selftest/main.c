/*
 * DAC self-test for the libopencm3 STM32F4 DAC support on the STM32F446.
 * Needs no wiring: the DAC outputs, PA4 (channel 1) and PA5 (channel 2),
 * are also ADC1 channels 4 and 5, so ADC1 reads them back.
 *
 *  - Levels: several codes on each channel, buffered and unbuffered,
 *    against the ADC reading (same VREF+, so codes should match).
 *  - Data formats: 12-bit right and left aligned, 8-bit, and the dual
 *    register (dac_load_data_buffer_single/dual()), checked in DOR1/DOR2.
 *  - Software trigger: with the trigger on, DOR only follows the data
 *    register after dac_software_trigger().
 *  - Triangle and noise generation, stepped by software triggers.
 *  - DMA: TIM6 TRGO at 10 kHz moves a 32-sample ramp from memory to
 *    channel 1 (DMA1 stream 5, channel 7) in circular mode for 50 ms; then
 *    the DMA is stopped with the trigger still running, which must raise
 *    the DMA underrun flag and its interrupt (TIM6_DAC vector).
 *  - Two library checks, expected to fail (see the README): changing the
 *    trigger source after one is set (dac_set_trigger_source() only ORs
 *    TSEL in), and setting the waveform of both channels at once
 *    (DAC_CHANNEL_BOTH doesn't clear the old WAVE bits).
 *
 * Results are in `results` for the debugger; the LED stays on when
 * everything passes and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/dac.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/timer.h>
#include "board.h"

#define NLEVEL	5
#define NRAMP	32

enum {
	OK_LEVELS, OK_UNBUF, OK_FORMATS, OK_SWTRIG, OK_TRIANGLE, OK_NOISE,
	OK_DMA, OK_UNDERRUN, OK_TRIGSEL, OK_BOTH_WAVE, NOK
};

struct results {
	uint32_t level_raw[2][NLEVEL];	/* ADC reading per code, buffered */
	uint32_t unbuf_raw[2][3];	/* codes 0, 2048, 4095, unbuffered */
	uint32_t formats_dor[4];	/* 12L, 8R, dual ch1, dual ch2 */
	uint32_t swtrig_dor[2];		/* before and after the trigger */
	uint32_t tri_dor[8];		/* after 1..8 triggers */
	uint32_t noise_dor[8];
	uint32_t dma_tc, dma_ht;	/* buffer passes seen in 50 ms */
	uint32_t dma_dor_ok;		/* DOR1 samples that were ramp values */
	uint32_t underrun_sr, underrun_irq;
	uint32_t tsel_after;		/* TSEL1 after SW then TIM6: 0 expected */
	uint32_t wave_after;		/* WAVE1/WAVE2 after BOTH disable: 0 expected */
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static const uint16_t codes[NLEVEL] = { 512, 1024, 2048, 3072, 3584 };
static uint16_t ramp[NRAMP];
static volatile uint32_t udr_irqs;

void tim6_dac_isr(void)
{
	if (DAC_SR(DAC1) & DAC_SR_DMAUDR1) {
		DAC_SR(DAC1) = DAC_SR_DMAUDR1;	/* rc_w1 */
		DAC_CR(DAC1) &= ~DAC_CR_DMAUDRIE1;
		udr_irqs++;
	}
}

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static void delay_us(uint32_t us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < us * (rcc_ahb_frequency / 1000000U)) {
		continue;
	}
}

static bool near(uint32_t got, uint32_t want, uint32_t tol)
{
	return got + tol >= want && got <= want + tol;
}

static void adc_setup(void)
{
	rcc_periph_reset_pulse(RST_ADC);
	adc_set_clk_prescale(ADC_CCR_ADCPRE_BY4);
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_480CYC);
	adc_power_on(ADC1);
	delay_us(10);
}

/* Average of 8 conversions of one channel. */
static uint32_t adc_read(uint8_t channel)
{
	uint8_t ch[1] = { channel };
	uint32_t sum = 0;

	adc_set_regular_sequence(ADC1, 1, ch);
	for (unsigned i = 0; i < 8; i++) {
		adc_start_conversion_regular(ADC1);
		while (!adc_eoc(ADC1)) {
			continue;
		}
		sum += adc_read_regular(ADC1);
	}
	return sum / 8;
}

static void dac_fresh(void)
{
	rcc_periph_reset_pulse(RST_DAC);
}

static void test_levels(void)
{
	dac_fresh();
	dac_enable(DAC1, DAC_CHANNEL_BOTH);
	bool ok = true;

	for (unsigned c = 0; c < 2; c++) {
		const int chan = c ? DAC_CHANNEL2 : DAC_CHANNEL1;

		for (unsigned i = 0; i < NLEVEL; i++) {
			dac_load_data_buffer_single(DAC1, codes[i], DAC_ALIGN_RIGHT12, chan);
			delay_us(50);
			results.level_raw[c][i] = adc_read(c ? 5 : 4);
			ok = ok && near(results.level_raw[c][i], codes[i], 40);
		}
	}
	if (ok) {
		results.ok |= 1U << OK_LEVELS;
	}

	/* Unbuffered: reaches the rails. */
	static const uint16_t ucodes[3] = { 0, 2048, 4095 };

	dac_fresh();
	dac_buffer_disable(DAC1, DAC_CHANNEL_BOTH);
	dac_enable(DAC1, DAC_CHANNEL_BOTH);
	ok = true;
	for (unsigned c = 0; c < 2; c++) {
		const int chan = c ? DAC_CHANNEL2 : DAC_CHANNEL1;

		for (unsigned i = 0; i < 3; i++) {
			dac_load_data_buffer_single(DAC1, ucodes[i], DAC_ALIGN_RIGHT12, chan);
			delay_us(200);
			results.unbuf_raw[c][i] = adc_read(c ? 5 : 4);
			ok = ok && near(results.unbuf_raw[c][i], ucodes[i], 40);
		}
	}
	if (ok) {
		results.ok |= 1U << OK_UNBUF;
	}
}

static void test_formats(void)
{
	dac_fresh();
	dac_enable(DAC1, DAC_CHANNEL_BOTH);
	dac_load_data_buffer_single(DAC1, 0xABC0, DAC_ALIGN_LEFT12, DAC_CHANNEL1);
	delay_us(5);
	results.formats_dor[0] = DAC_DOR1(DAC1);
	dac_load_data_buffer_single(DAC1, 0x5A, DAC_ALIGN_RIGHT8, DAC_CHANNEL1);
	delay_us(5);
	results.formats_dor[1] = DAC_DOR1(DAC1);
	dac_load_data_buffer_dual(DAC1, 1000, 3000, DAC_ALIGN_RIGHT12);
	delay_us(5);
	results.formats_dor[2] = DAC_DOR1(DAC1);
	results.formats_dor[3] = DAC_DOR2(DAC1);
	if (results.formats_dor[0] == 0xABC && results.formats_dor[1] == 0x5A0 &&
	    results.formats_dor[2] == 1000 && results.formats_dor[3] == 3000) {
		results.ok |= 1U << OK_FORMATS;
	}
}

/* Channel 1 with the software trigger. */
static void sw_trigger_setup(void)
{
	dac_fresh();
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_enable(DAC1, DAC_CHANNEL1);
}

static void sw_trigger(void)
{
	dac_software_trigger(DAC1, DAC_CHANNEL1);
	while (DAC_SWTRIGR(DAC1) & DAC_SWTRIGR_SWTRIG1) {
		continue;
	}
	delay_us(2);
}

static void test_triggers(void)
{
	sw_trigger_setup();
	dac_load_data_buffer_single(DAC1, 1234, DAC_ALIGN_RIGHT12, DAC_CHANNEL1);
	delay_us(5);
	results.swtrig_dor[0] = DAC_DOR1(DAC1);
	sw_trigger();
	results.swtrig_dor[1] = DAC_DOR1(DAC1);
	if (results.swtrig_dor[0] == 0 && results.swtrig_dor[1] == 1234) {
		results.ok |= 1U << OK_SWTRIG;
	}

	/* Triangle, full amplitude, from 0: one step per trigger. */
	dac_fresh();
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL1, DAC_WAVE_TRIANGLE);
	dac_set_waveform_characteristics(DAC1, DAC_CHANNEL1, 11);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_enable(DAC1, DAC_CHANNEL1);
	dac_load_data_buffer_single(DAC1, 0, DAC_ALIGN_RIGHT12, DAC_CHANNEL1);
	bool ok = true;

	for (unsigned i = 0; i < 8; i++) {
		sw_trigger();
		results.tri_dor[i] = DAC_DOR1(DAC1);
		ok = ok && (i == 0 || results.tri_dor[i] == results.tri_dor[i - 1] + 1);
	}
	if (ok) {
		results.ok |= 1U << OK_TRIANGLE;
	}

	/* Noise, 12-bit LFSR: values change and stay in range. */
	dac_fresh();
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL1, DAC_WAVE_NOISE);
	dac_set_waveform_characteristics(DAC1, DAC_CHANNEL1, 11);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_enable(DAC1, DAC_CHANNEL1);
	unsigned changes = 0;

	for (unsigned i = 0; i < 8; i++) {
		sw_trigger();
		results.noise_dor[i] = DAC_DOR1(DAC1);
		changes += i && results.noise_dor[i] != results.noise_dor[i - 1];
	}
	if (changes >= 6) {
		results.ok |= 1U << OK_NOISE;
	}
}

static void test_dma(void)
{
	for (unsigned i = 0; i < NRAMP; i++) {
		ramp[i] = (uint16_t)(i * 128);
	}
	dac_fresh();
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_T6);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_dma_enable(DAC1, DAC_CHANNEL1);
	dac_enable(DAC1, DAC_CHANNEL1);

	dma_stream_reset(DMA1, 5);
	dma_channel_select(DMA1, 5, DMA_SxCR_CHSEL_7);
	dma_set_transfer_mode(DMA1, 5, DMA_SxCR_DIR_MEM_TO_PERIPHERAL);
	dma_set_peripheral_address(DMA1, 5, (uint32_t)&DAC_DHR12R1(DAC1));
	dma_set_memory_address(DMA1, 5, (uint32_t)ramp);
	dma_set_peripheral_size(DMA1, 5, DMA_SxCR_PSIZE_16BIT);
	dma_set_memory_size(DMA1, 5, DMA_SxCR_MSIZE_16BIT);
	dma_enable_memory_increment_mode(DMA1, 5);
	dma_enable_circular_mode(DMA1, 5);
	dma_set_number_of_data(DMA1, 5, NRAMP);
	dma_enable_stream(DMA1, 5);

	rcc_periph_reset_pulse(RST_TIM6);
	timer_set_prescaler(TIM6, rcc_get_timer_clk_freq(TIM6) / 1000000 - 1);
	timer_set_period(TIM6, 99);			/* 10 kHz */
	timer_set_master_mode(TIM6, TIM_CR2_MMS_UPDATE);
	timer_enable_counter(TIM6);

	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < rcc_ahb_frequency / 20) {	/* 50 ms */
		if (dma_get_interrupt_flag(DMA1, 5, DMA_TCIF)) {
			dma_clear_interrupt_flags(DMA1, 5, DMA_TCIF);
			results.dma_tc++;
		}
		if (dma_get_interrupt_flag(DMA1, 5, DMA_HTIF)) {
			dma_clear_interrupt_flags(DMA1, 5, DMA_HTIF);
			results.dma_ht++;
		}
		const uint32_t dor = DAC_DOR1(DAC1);

		results.dma_dor_ok += (dor % 128) == 0 && dor < NRAMP * 128;
	}
	/* 500 triggers / 32 = 15.6 passes. */
	if (results.dma_tc >= 14 && results.dma_tc <= 17 &&
	    results.dma_ht >= 14 && results.dma_ht <= 17 && results.dma_dor_ok > 1000) {
		results.ok |= 1U << OK_DMA;
	}

	/* Stop the DMA with the trigger running: underrun. */
	DAC_SR(DAC1) = DAC_SR_DMAUDR1;
	DAC_CR(DAC1) |= DAC_CR_DMAUDRIE1;
	nvic_enable_irq(NVIC_TIM6_DAC_IRQ);
	dma_disable_stream(DMA1, 5);
	delay_us(1000);
	results.underrun_sr = DAC_SR(DAC1);
	results.underrun_irq = udr_irqs;
	nvic_disable_irq(NVIC_TIM6_DAC_IRQ);
	timer_disable_counter(TIM6);
	if (udr_irqs >= 1) {
		results.ok |= 1U << OK_UNDERRUN;
	}
	dma_stream_reset(DMA1, 5);
}

/* The two library checks. */
static void test_library(void)
{
	dac_fresh();
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_T6);
	results.tsel_after = (DAC_CR(DAC1) >> DAC_CR_TSEL1_SHIFT) & 7U;
	if (results.tsel_after == 0) {
		results.ok |= 1U << OK_TRIGSEL;
	}

	dac_fresh();
	dac_set_waveform_generation(DAC1, DAC_CHANNEL1, DAC_WAVE_TRIANGLE);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL2, DAC_WAVE_TRIANGLE);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL_BOTH, DAC_WAVE_DISABLE);
	results.wave_after = (DAC_CR(DAC1) >> DAC_CR_WAVE1_SHIFT & DAC_CR_WAVEx_MASK) |
			     (DAC_CR(DAC1) >> DAC_CR_WAVE2_SHIFT & DAC_CR_WAVEx_MASK) << 4;
	if (results.wave_after == 0) {
		results.ok |= 1U << OK_BOTH_WAVE;
	}
	dac_fresh();
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_ADC1);
	rcc_periph_clock_enable(RCC_DAC);
	rcc_periph_clock_enable(RCC_DMA1);
	rcc_periph_clock_enable(RCC_TIM6);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO4 | GPIO5);

	adc_setup();
	test_levels();
	test_formats();
	test_triggers();
	test_dma();
	test_library();

	results.pass = results.ok == (1U << NOK) - 1;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			delay_us(50000);
			led_toggle();
		}
	}
}
