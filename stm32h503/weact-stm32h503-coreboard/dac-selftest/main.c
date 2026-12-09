/*
 * DAC self-test for the libopencm3 STM32H5 DAC support.
 *
 * DAC1 channel 1 drives PA4 and channel 2 drives PA5, which are also ADC1
 * inputs 18 and 19, so the ADC measures the outputs with no wiring:
 *  - Buffered and unbuffered output at several codes on both channels.
 *  - 12-bit right, 12-bit left and 8-bit data, and the dual-channel load,
 *    read back from the output registers.
 *  - Software trigger: the output only changes on dac_software_trigger().
 *  - TIM6 (channel 1, 1 kHz) and TIM7 (channel 2, 2 kHz) triggers driving
 *    triangle generation, counted over 50 ms; this also checks the H5
 *    trigger numbering.
 *  - Noise generation.
 *
 * PA5 is also wired to PB13 by the SPI self-test; PB13 is left as a
 * floating input, which doesn't load the DAC.
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * pass and flashes quickly when anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/dac.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

/* Basic timers by register, so the test doesn't need the timer driver. */
#define TIM_CR1(t)	MMIO32((t) + 0x00U)
#define TIM_CR2(t)	MMIO32((t) + 0x04U)
#define TIM_EGR(t)	MMIO32((t) + 0x14U)
#define TIM_PSC(t)	MMIO32((t) + 0x28U)
#define TIM_ARR(t)	MMIO32((t) + 0x2CU)

#define ADC_CH_PA4	18
#define ADC_CH_PA5	19

static const uint16_t buffered_codes[] = { 410, 1024, 2048, 3072, 3685 };
#define NBUF (sizeof(buffered_codes) / sizeof(buffered_codes[0]))
static const uint16_t unbuffered_codes[] = { 0, 2048, 4095 };
#define NUNBUF (sizeof(unbuffered_codes) / sizeof(unbuffered_codes[0]))

enum {
	OK_BUF1, OK_BUF2, OK_UNBUF1, OK_UNBUF2, OK_FORMAT, OK_SWTRIG, OK_TIM6, OK_TIM7,
	OK_NOISE, NOK
};

struct results {
	uint32_t buf_adc[2][NBUF];	/* ADC reading per code, channel 1, 2 */
	uint32_t unbuf_adc[2][NUNBUF];
	uint32_t format_dor[4];		/* 12R, 12L, 8R, dual (DOR2 << 16 | DOR1) */
	uint32_t swtrig_dor[2];		/* before, after the trigger */
	uint32_t tim_dor[2];		/* triangle count after 50 ms: TIM6 ch1, TIM7 ch2 */
	uint32_t noise_distinct;	/* of 64 noise outputs */
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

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

static bool within(uint32_t got, uint32_t want, uint32_t tol)
{
	return got + tol >= want && got <= want + tol;
}

static void adc_setup(void)
{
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
	adc_set_sample_time_on_all_channels(ADC1, ADC_SMPR_SMP_640DOT5CYC);
}

static uint32_t adc16(uint8_t channel)
{
	uint32_t sum = 0;

	adc_set_regular_sequence(ADC1, 1, &channel);
	for (int i = 0; i < 16; i++) {
		adc_start_conversion_regular(ADC1);
		while (!adc_eoc(ADC1)) {
			continue;
		}
		sum += adc_read_regular(ADC1);
	}
	return (sum + 8) / 16;
}

/* Reset the DAC; both channels in normal mode, buffered or not. */
static void dac_setup(bool buffered)
{
	rcc_periph_reset_pulse(RST_DAC1);
	dac_set_high_frequency_mode(DAC1, DAC_MCR_HFSEL_AHB160);
	if (!buffered) {
		dac_buffer_disable(DAC1, DAC_CHANNEL_BOTH);
	}
	dac_enable(DAC1, DAC_CHANNEL_BOTH);
	dac_wait_on_ready(DAC1, DAC_CHANNEL_BOTH);
}

static bool sweep(int ch, const uint16_t *codes, unsigned n, volatile uint32_t *out,
		  uint32_t tol)
{
	const int channel = ch ? DAC_CHANNEL2 : DAC_CHANNEL1;
	bool ok = true;

	for (unsigned i = 0; i < n; i++) {
		dac_load_data_buffer_single(DAC1, codes[i], DAC_ALIGN_RIGHT12, channel);
		delay_us(50);
		out[i] = adc16(ch ? ADC_CH_PA5 : ADC_CH_PA4);
		ok &= within(out[i], codes[i], tol);
	}
	return ok;
}

static void test_levels(void)
{
	dac_setup(true);
	for (int ch = 0; ch < 2; ch++) {
		if (sweep(ch, buffered_codes, NBUF, results.buf_adc[ch], 40)) {
			results.ok |= 1U << (OK_BUF1 + ch);
		}
	}
	dac_setup(false);
	for (int ch = 0; ch < 2; ch++) {
		if (sweep(ch, unbuffered_codes, NUNBUF, results.unbuf_adc[ch], 40)) {
			results.ok |= 1U << (OK_UNBUF1 + ch);
		}
	}
}

static void test_formats(void)
{
	dac_setup(true);
	dac_load_data_buffer_single(DAC1, 0x123, DAC_ALIGN_RIGHT12, DAC_CHANNEL1);
	results.format_dor[0] = DAC_DOR1(DAC1);
	dac_load_data_buffer_single(DAC1, 0x4560, DAC_ALIGN_LEFT12, DAC_CHANNEL1);
	results.format_dor[1] = DAC_DOR1(DAC1);
	dac_load_data_buffer_single(DAC1, 0x78, DAC_ALIGN_RIGHT8, DAC_CHANNEL1);
	results.format_dor[2] = DAC_DOR1(DAC1);
	dac_load_data_buffer_dual(DAC1, 0x9AB, 0xCDE, DAC_ALIGN_RIGHT12);
	results.format_dor[3] = DAC_DOR2(DAC1) << 16 | DAC_DOR1(DAC1);
	if (results.format_dor[0] == 0x123 && results.format_dor[1] == 0x456 &&
	    results.format_dor[2] == 0x780 && results.format_dor[3] == 0x0CDE09AB) {
		results.ok |= 1U << OK_FORMAT;
	}
}

static void test_swtrig(void)
{
	dac_setup(true);
	dac_disable(DAC1, DAC_CHANNEL1);
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_enable(DAC1, DAC_CHANNEL1);
	dac_wait_on_ready(DAC1, DAC_CHANNEL1);
	dac_load_data_buffer_single(DAC1, 1000, DAC_ALIGN_RIGHT12, DAC_CHANNEL1);
	delay_us(10);
	results.swtrig_dor[0] = DAC_DOR1(DAC1);
	dac_software_trigger(DAC1, DAC_CHANNEL1);
	delay_us(10);
	results.swtrig_dor[1] = DAC_DOR1(DAC1);
	if (results.swtrig_dor[0] == 0 && results.swtrig_dor[1] == 1000) {
		results.ok |= 1U << OK_SWTRIG;
	}
}

static void basic_timer(uint32_t tim, uint32_t hz)
{
	/* APB1 undivided: basic timers run at HCLK. 1 MHz count. */
	TIM_PSC(tim) = rcc_ahb_frequency / 1000000U - 1U;
	TIM_ARR(tim) = 1000000U / hz - 1U;
	TIM_EGR(tim) = 1;
	TIM_CR2(tim) = 0x2U << 4;	/* TRGO on update */
}

/*
 * Triangle generation adds one per trigger from DHR = 0, so after 50 ms
 * the output counts the triggers: 50 from TIM6 at 1 kHz on channel 1,
 * 100 from TIM7 at 2 kHz on channel 2.
 */
static void test_timer_triggers(void)
{
	rcc_periph_clock_enable(RCC_TIM6);
	rcc_periph_clock_enable(RCC_TIM7);
	rcc_periph_reset_pulse(RST_TIM6);
	rcc_periph_reset_pulse(RST_TIM7);
	basic_timer(TIM6_BASE, 1000);
	basic_timer(TIM7_BASE, 2000);

	dac_setup(true);
	dac_disable(DAC1, DAC_CHANNEL_BOTH);
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_T6 | DAC_CR_TSEL2_T7);
	dac_trigger_enable(DAC1, DAC_CHANNEL_BOTH);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL1, DAC_WAVE_TRIANGLE);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL2, DAC_WAVE_TRIANGLE);
	dac_set_waveform_characteristics(DAC1, DAC_CHANNEL1, 11);
	dac_set_waveform_characteristics(DAC1, DAC_CHANNEL2, 11);
	dac_enable(DAC1, DAC_CHANNEL_BOTH);
	dac_wait_on_ready(DAC1, DAC_CHANNEL_BOTH);
	dac_load_data_buffer_dual(DAC1, 0, 0, DAC_ALIGN_RIGHT12);

	TIM_CR1(TIM6_BASE) = 1;
	TIM_CR1(TIM7_BASE) = 1;
	delay_us(50000);
	TIM_CR1(TIM6_BASE) = 0;
	TIM_CR1(TIM7_BASE) = 0;
	results.tim_dor[0] = DAC_DOR1(DAC1);
	results.tim_dor[1] = DAC_DOR2(DAC1);
	if (within(results.tim_dor[0], 50, 1)) {
		results.ok |= 1U << OK_TIM6;
	}
	if (within(results.tim_dor[1], 100, 1)) {
		results.ok |= 1U << OK_TIM7;
	}
}

/* Noise generation, stepped by software triggers: count distinct outputs. */
static void test_noise(void)
{
	static uint16_t seen[64];
	unsigned distinct = 0;

	dac_setup(true);
	dac_disable(DAC1, DAC_CHANNEL1);
	dac_set_trigger_source(DAC1, DAC_CR_TSEL1_SW);
	dac_trigger_enable(DAC1, DAC_CHANNEL1);
	dac_set_waveform_generation(DAC1, DAC_CHANNEL1, DAC_WAVE_NOISE);
	dac_set_waveform_characteristics(DAC1, DAC_CHANNEL1, 11);
	dac_enable(DAC1, DAC_CHANNEL1);
	dac_wait_on_ready(DAC1, DAC_CHANNEL1);
	for (int i = 0; i < 64; i++) {
		dac_software_trigger(DAC1, DAC_CHANNEL1);
		delay_us(2);
		const uint16_t v = DAC_DOR1(DAC1);
		bool dup = false;

		for (unsigned j = 0; j < distinct; j++) {
			dup |= seen[j] == v;
		}
		if (!dup) {
			seen[distinct++] = v;
		}
	}
	results.noise_distinct = distinct;
	if (distinct > 48) {
		results.ok |= 1U << OK_NOISE;
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_ADC);
	rcc_periph_clock_enable(RCC_DAC1);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_mode_setup(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, GPIO4 | GPIO5);
	gpio_mode_setup(GPIOB, GPIO_MODE_INPUT, GPIO_PUPD_NONE, GPIO13);

	adc_setup();
	test_levels();
	test_formats();
	test_swtrig();
	test_timer_triggers();
	test_noise();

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
