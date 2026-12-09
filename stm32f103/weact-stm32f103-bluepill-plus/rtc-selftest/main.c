/*
 * RTC self-test for the libopencm3 STM32F1 RTC support on the STM32F103.
 * No wiring; uses the board's 32.768 kHz LSE crystal. The F1 RTC is a
 * 32-bit counter with a 20-bit prescaler, an alarm and second/overflow
 * flags; the backup registers are 10 x 16 bits.
 *
 * Runs in two phases, kept apart by a system reset:
 *  1. Reset the backup domain (rcc_backupdomain_reset()), start the RTC on
 *     the LSE (rtc_awake_from_off(), which waits for LSERDY: timed), set a
 *     1 Hz prescaler and counter 1000, fill the backup registers, mark
 *     backup register 1 and reset the chip.
 *  2. rtc_auto_awake() must take the already-running path and leave the
 *     RTC alone: RTCEN and LSE still selected, the counter at 1000-1002,
 *     the backup registers kept. Then:
 *     - LSE accuracy against the HSE-derived core clock, over 2 s.
 *     - Second interrupts (RTC_SEC, rtc_isr) for 3 s.
 *     - Alarm 2 s ahead (rtc_set_alarm_time()), by the RTC global
 *       interrupt (ALRF) and by the RTC alarm interrupt (EXTI line 17).
 *     - Counter overflow: from 0xFFFFFFFE, OWF and the wrap to 0. OWF
 *       is seen before the counter reads back 0 (the APB1 copy of CNT
 *       lags: `overflow_now` is 0xFFFFFFFF), so the count is read 10 ms
 *       later.
 *     - Clock source change: rtc_awake_from_off(RCC_LSI) without a backup
 *       domain reset can't change RTCSEL (it is write-once); recorded in
 *       `sel_locked`, expected 1.
 *     - The LSI and HSE / 128 clock sources, each after a backup domain
 *       reset, counted at full rate (prescaler 0).
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * pass and flashes quickly when anything fails. Backup register 1 is
 * cleared in phase 2, so the next run starts again at phase 1.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/scb.h>
#include <libopencm3/stm32/f1/bkp.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/rtc.h>
#include "board.h"

#define MAGIC		0x5254U		/* "RT" */
#define BKP_PATTERN(i)	(0xB000U | ((i) * 0x0101U))
#define START_COUNT	1000U

#define BKP(i)		MMIO32(BACKUP_REGS_BASE + 4U * (i))	/* DR1..DR10 */

enum {
	OK_RESET, OK_LSE_PPM, OK_SEC, OK_ALARM, OK_ALARM_EXTI, OK_OVERFLOW,
	OK_SEL_LOCKED, OK_LSI, OK_HSE, NOK
};

struct results {
	uint32_t phase2;		/* 1: phase 2 ran */
	uint32_t lse_start_ms;		/* phase 1, kept in backup register 2 */
	uint32_t reset_check;		/* bits: RTCEN+LSE, counter, backup regs */
	uint32_t reset_count;
	int32_t lse_ppm;
	uint32_t sec_count;		/* second interrupts in 3 s */
	uint32_t alarm_count, alarm_exti_count;
	uint32_t alarm_ms;		/* alarm 2 counts ahead: 1000-2000 ms */
	uint32_t overflow_now;		/* counter read as OWF is seen */
	uint32_t overflow_cnt;		/* counter 10 ms after the overflow */
	uint32_t sel_locked;		/* RTCSEL stayed LSE after rtc_awake_from_off(LSI) */
	uint32_t lsi_hz;
	int32_t hse_ppm;		/* HSE / 128 against the core clock */
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;
static volatile uint32_t sec_irqs, alarm_irqs, alarm_exti_irqs;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static uint32_t cycles_per_ms(void)
{
	return rcc_ahb_frequency / 1000U;
}

void rtc_isr(void)
{
	if (rtc_check_flag(RTC_SEC)) {
		rtc_clear_flag(RTC_SEC);
		sec_irqs++;
	}
	if (rtc_check_flag(RTC_ALR)) {
		rtc_clear_flag(RTC_ALR);
		alarm_irqs++;
	}
}

void rtc_alarm_isr(void)
{
	exti_reset_request(EXTI17);
	alarm_exti_irqs++;
}

/* Wait for the next RTC second (SECF), up to 2 s. */
static bool next_second(void)
{
	rtc_clear_flag(RTC_SEC);
	const uint32_t start = dwt_read_cycle_counter();

	while (!rtc_check_flag(RTC_SEC)) {
		if (cycles_since(start) > 2000U * cycles_per_ms()) {
			return false;
		}
	}
	return true;
}

static uint32_t rtcsel(void)
{
	return (RCC_BDCR >> 8) & 3U;
}

static void phase1(void)
{
	rcc_periph_clock_enable(RCC_PWR);
	rcc_periph_clock_enable(RCC_BKP);
	pwr_disable_backup_domain_write_protect();
	rcc_backupdomain_reset();

	const uint32_t start = dwt_read_cycle_counter();

	rtc_awake_from_off(RCC_LSE);
	BKP(2) = cycles_since(start) / cycles_per_ms();
	rtc_set_prescale_val(32767);		/* 32768 Hz / 32768: 1 Hz */
	rtc_set_counter_val(START_COUNT);
	for (unsigned i = 3; i <= 10; i++) {
		BKP(i) = BKP_PATTERN(i);
	}
	BKP(1) = MAGIC;
	scb_reset_system();
}

/* Count the RTC at prescaler 0 for 100 ms: its clock in Hz. */
static uint32_t count_rate(void)
{
	rtc_set_prescale_val(0);
	rtc_set_counter_val(0);
	const uint32_t c0 = rtc_get_counter_val();
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < 100U * cycles_per_ms()) {
		continue;
	}
	const uint32_t c1 = rtc_get_counter_val();
	const uint32_t cycles = cycles_since(start);

	return (uint32_t)((uint64_t)(c1 - c0) * rcc_ahb_frequency / cycles);
}

static void phase2(void)
{
	results.phase2 = 1;
	rtc_auto_awake(RCC_LSE, 32767);
	results.lse_start_ms = BKP(2);
	BKP(1) = 0;	/* the next run starts at phase 1 */

	/* Kept through the reset. */
	results.reset_count = rtc_get_counter_val();
	if ((RCC_BDCR & RCC_BDCR_RTCEN) && rtcsel() == 1 && (RCC_BDCR & RCC_BDCR_LSERDY)) {
		results.reset_check |= 1;
	}
	if (results.reset_count >= START_COUNT && results.reset_count <= START_COUNT + 2) {
		results.reset_check |= 2;
	}
	bool bkp_ok = true;

	for (unsigned i = 3; i <= 10; i++) {
		bkp_ok = bkp_ok && (BKP(i) & 0xFFFFU) == BKP_PATTERN(i);
	}
	if (bkp_ok) {
		results.reset_check |= 4;
	}
	if (results.reset_check == 7) {
		results.ok |= 1U << OK_RESET;
	}

	/* LSE against the core clock over 2 s. */
	if (next_second()) {
		const uint32_t start = dwt_read_cycle_counter();

		if (next_second() && next_second()) {
			const int64_t cycles = cycles_since(start);
			const int64_t nominal = 2LL * rcc_ahb_frequency;

			results.lse_ppm = (int32_t)((nominal - cycles) * 1000000LL / cycles);
			if (results.lse_ppm > -500 && results.lse_ppm < 500) {
				results.ok |= 1U << OK_LSE_PPM;
			}
		}
	}

	/* Second interrupts for 3 s. */
	rtc_clear_flag(RTC_SEC);
	nvic_enable_irq(NVIC_RTC_IRQ);
	rtc_interrupt_enable(RTC_SEC);
	uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < 3000U * cycles_per_ms()) {
		continue;
	}
	rtc_interrupt_disable(RTC_SEC);
	results.sec_count = sec_irqs;
	if (sec_irqs >= 2 && sec_irqs <= 4) {
		results.ok |= 1U << OK_SEC;
	}

	/* Alarm two counts ahead, through both interrupts. */
	exti_set_trigger(EXTI17, EXTI_TRIGGER_RISING);
	exti_enable_request(EXTI17);
	nvic_enable_irq(NVIC_RTC_ALARM_IRQ);
	rtc_clear_flag(RTC_ALR);
	rtc_set_alarm_time(rtc_get_counter_val() + 2);
	rtc_interrupt_enable(RTC_ALR);
	start = dwt_read_cycle_counter();
	while (!alarm_irqs && cycles_since(start) < 3000U * cycles_per_ms()) {
		continue;
	}
	results.alarm_ms = cycles_since(start) / cycles_per_ms();
	while (cycles_since(start) < 3500U * cycles_per_ms()) {	/* any repeat? */
		continue;
	}
	rtc_interrupt_disable(RTC_ALR);
	results.alarm_count = alarm_irqs;
	results.alarm_exti_count = alarm_exti_irqs;
	if (alarm_irqs == 1 && results.alarm_ms >= 1000 && results.alarm_ms <= 2050) {
		results.ok |= 1U << OK_ALARM;
	}
	if (alarm_exti_irqs == 1) {
		results.ok |= 1U << OK_ALARM_EXTI;
	}
	nvic_disable_irq(NVIC_RTC_IRQ);
	nvic_disable_irq(NVIC_RTC_ALARM_IRQ);

	/* Overflow: 0xFFFFFFFE -> 0xFFFFFFFF -> 0 with OWF. */
	rtc_clear_flag(RTC_OW);
	rtc_set_counter_val(0xFFFFFFFEU);
	start = dwt_read_cycle_counter();
	while (!rtc_check_flag(RTC_OW) && cycles_since(start) < 3000U * cycles_per_ms()) {
		continue;
	}
	results.overflow_now = rtc_get_counter_val();
	const bool owf = rtc_check_flag(RTC_OW);
	const uint32_t t_ow = dwt_read_cycle_counter();

	while (cycles_since(t_ow) < 10U * cycles_per_ms()) {
		continue;
	}
	results.overflow_cnt = rtc_get_counter_val();
	if (owf && results.overflow_cnt == 0) {
		results.ok |= 1U << OK_OVERFLOW;
	}

	/* RTCSEL is write-once: no switch to LSI without a backup domain reset. */
	rtc_awake_from_off(RCC_LSI);
	results.sel_locked = rtcsel() == 1;
	if (results.sel_locked) {
		results.ok |= 1U << OK_SEL_LOCKED;
	}

	/* LSI (about 40 kHz) after a backup domain reset. */
	rcc_backupdomain_reset();
	rtc_awake_from_off(RCC_LSI);
	results.lsi_hz = count_rate();
	if (rtcsel() == 2 && results.lsi_hz > 30000 && results.lsi_hz < 60000) {
		results.ok |= 1U << OK_LSI;
	}

	/* HSE / 128 = 62500 Hz, from the same crystal as the core clock. */
	rcc_backupdomain_reset();
	rtc_awake_from_off(RCC_HSE);
	const uint32_t hse = count_rate();

	results.hse_ppm = (int32_t)(((int64_t)hse - 62500) * 1000000 / 62500);
	if (rtcsel() == 3 && results.hse_ppm > -200 && results.hse_ppm < 200) {
		results.ok |= 1U << OK_HSE;
	}
	rcc_backupdomain_reset();
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_AFIO);
	rcc_periph_clock_enable(RCC_PWR);
	rcc_periph_clock_enable(RCC_BKP);
	led_off();
	led_setup();

	if ((BKP(1) & 0xFFFFU) != MAGIC) {
		phase1();
	}
	phase2();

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
