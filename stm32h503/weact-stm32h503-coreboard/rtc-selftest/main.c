/*
 * RTC self-test for the libopencm3 STM32H5 RTC support. No wiring; uses the
 * board's 32.768 kHz LSE crystal.
 *
 * Runs in two phases, kept apart by a system reset:
 *  1. Reset the backup domain, start LSE, set the calendar to
 *     2026-12-09 12:00:00, fill the 32 backup registers, mark backup
 *     register 0 and reset the chip.
 *  2. Check the calendar kept running through the reset without being set
 *     again (INITS, clock selection, time 12:00:00-12:00:02) and the backup
 *     registers kept their values. Then:
 *     - LSE accuracy against the HSE-derived core clock, over 2 s.
 *     - Calendar rollovers: year end, 30-day month, leap and non-leap
 *       February, with the weekday.
 *     - The single-field setters (year, month, day, weekday, hour, minute,
 *       second) each leaving the other fields alone.
 *     - 12-hour format: 11:59:59 AM -> 12:00:00 PM, 11:59:59 PM ->
 *       12:00:00 AM and the next day.
 *     - Wakeup timer at RTC/16, 205 counts (100.1 ms), by interrupt.
 *     - Alarm A on a seconds match and alarm B every second, by interrupt.
 *     - The LSI and HSE / 50 clock sources (after a backup domain reset).
 *
 * A backup domain reset also erases SRAM2, where the stack is, so it's only
 * done from main().
 *
 * Results are in `results` for the debugger; the LED stays on when all
 * pass and flashes quickly when anything fails. Backup register 0 is
 * cleared in phase 2, so the next run starts again at phase 1.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/scb.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/pwr.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/rtc.h>
#include "board.h"

#define MAGIC		0x52544331U	/* "RTC1" */
#define BKP_PATTERN(i)	(0xB0000000U | ((i) * 0x01010101U))

enum {
	OK_RESET, OK_LSE_PPM, OK_YEAR, OK_MONTH30, OK_LEAP, OK_NONLEAP, OK_12H_NOON,
	OK_12H_MIDNIGHT, OK_WAKEUP, OK_ALARM_A, OK_ALARM_B, OK_LSI, OK_HSE, OK_FIELDS, NOK
};

struct results {
	uint32_t phase2;		/* 1: phase 2 ran */
	uint32_t lse_start_ms;		/* phase 1, kept in a backup register */
	uint32_t reset_check;		/* bits: INITS, RTCSEL/RTCEN, time, date, backup regs */
	uint32_t reset_tr, reset_dr;
	int32_t lse_ppm;
	uint32_t roll_tr[6], roll_dr[6];	/* after: year, month30, leap, nonleap, noon, midnight */
	uint32_t wakeup_count, wakeup_us_x10;	/* mean period, 0.1 us */
	uint32_t alarm_a_count, alarm_a_sec, alarm_a_ms;	/* second it fired at; ms after set */
	uint32_t alarm_b_count;		/* in 3.5 s */
	uint32_t lsi_hz;
	int32_t hse_ppm;
	uint32_t fields_tr, fields_dr;	/* after the single-field setters */
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static volatile uint32_t wakeups, wakeup_first, wakeup_last;
static volatile uint32_t alarm_a, alarm_a_tr, alarm_a_at, alarm_b;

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

static unsigned bcd(unsigned v)
{
	return (v >> 4) * 10 + (v & 0xF);
}

/* Read the calendar: TR first, which holds DR until it's read. */
static void read_cal(uint32_t *tr, uint32_t *dr)
{
	*tr = RTC_TR;
	*dr = RTC_DR;
}

static uint32_t tr_seconds(uint32_t tr)
{
	return bcd((tr >> 16) & 0x3F) * 3600 + bcd((tr >> 8) & 0x7F) * 60 + bcd(tr & 0x7F);
}

/* Wait for the seconds to change; returns the cycle counter then, 0 on timeout. */
static uint32_t wait_second_edge(void)
{
	uint32_t tr, dr, now;

	read_cal(&tr, &dr);
	const uint32_t first = tr;
	const uint32_t start = dwt_read_cycle_counter();

	do {
		now = dwt_read_cycle_counter();
		read_cal(&tr, &dr);
		if (now - start > 2100000U * cycles_per_us()) {
			return 0;
		}
	} while (tr == first);
	return now | 1U;
}

static bool wait_bit(volatile uint32_t *reg, uint32_t bit, uint32_t timeout_us)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (!(*reg & bit)) {
		if (dwt_read_cycle_counter() - start > timeout_us * cycles_per_us()) {
			return false;
		}
	}
	return true;
}

/* Initialization mode around a calendar change, then resynchronize. */
static bool init_enter(void)
{
	rtc_unlock();
	rtc_set_init_flag();
	return wait_bit(&RTC_ICSR, RTC_ICSR_INITF, 10000);
}

static void init_leave(void)
{
	rtc_clear_init_flag();
	rtc_lock();
	rtc_wait_for_synchro();
}

/*
 * Reset the backup domain. This also erases SRAM2, where the stack is, so
 * it's only called from main(), which never returns and keeps nothing on
 * the stack; everything the test keeps is in SRAM1.
 */
static void domain_reset(void)
{
	pwr_disable_backup_domain_write_protect();
	rcc_backupdomain_reset();
}

/* RTC on `clk` with the given prescalers, after domain_reset(). */
static bool rtc_start(enum rcc_osc clk, uint32_t sync, uint32_t async)
{
	bool ok = true;

	pwr_disable_backup_domain_write_protect();
	if (clk == RCC_LSE || clk == RCC_LSI) {
		/* This board's LSE crystal doesn't start at the reset (low) drive. */
		if (clk == RCC_LSE) {
			rcc_set_lse_drive(RCC_BDCR_LSEDRV_MEDHIGH);
		}
		rcc_osc_on(clk);
		const uint32_t start = dwt_read_cycle_counter();

		while (!rcc_is_osc_ready(clk)) {
			if (dwt_read_cycle_counter() - start > 4000000U * cycles_per_us()) {
				return false;
			}
		}
		if (clk == RCC_LSE) {
			results.lse_start_ms = (dwt_read_cycle_counter() - start) /
					       (1000U * cycles_per_us());
		}
	}
	rcc_set_rtc_clock_source(clk);
	rcc_enable_rtc_clock();
	ok &= init_enter();
	rtc_set_prescaler(sync, async);
	rtc_set_am_format();
	rtc_calendar_set_date(26, 12, 9, RTC_DR_WDU_WED);
	rtc_time_set_time(12, 0, 0, true);
	init_leave();
	return ok;
}

/*
 * Count core cycles over `secs` RTC seconds and give the RTC clock's error
 * in ppm relative to its nominal rate.
 */
static int32_t measure_ppm(unsigned secs)
{
	const uint32_t a = wait_second_edge();
	uint32_t b = 0;

	for (unsigned i = 0; i < secs; i++) {
		b = wait_second_edge();
	}
	if (!a || !b) {
		return 1000000;
	}
	const int64_t nominal = (int64_t)secs * rcc_ahb_frequency;
	const int64_t got = (int64_t)(uint32_t)(b - a);
	/* The RTC runs fast when its seconds take fewer core cycles. */
	return (int32_t)((nominal - got) * 1000000 / got);
}

static void phase1(void)
{
	rtc_start(RCC_LSE, 255, 127);
	for (unsigned i = 1; i < RTC_BKP_COUNT; i++) {
		RTC_BKPXR(i) = BKP_PATTERN(i);
	}
	RTC_BKPXR(1) = results.lse_start_ms;
	RTC_BKPXR(0) = MAGIC;
	scb_reset_system();
}

static void check_reset(void)
{
	uint32_t bits = 0;
	const uint32_t sel = (RCC_BDCR >> RCC_BDCR_RTCSEL_SHIFT) & RCC_BDCR_RTCSEL_MASK;

	results.lse_start_ms = RTC_BKPXR(1);
	rtc_wait_for_synchro();
	read_cal((uint32_t *)&results.reset_tr, (uint32_t *)&results.reset_dr);
	bits |= rtc_is_initialized() ? 1U : 0;
	bits |= (sel == RCC_BDCR_RTCSEL_LSE && (RCC_BDCR & RCC_BDCR_RTCEN)) ? 2U : 0;
	const uint32_t t = tr_seconds(results.reset_tr);
	bits |= (t >= 12 * 3600 && t <= 12 * 3600 + 2) ? 4U : 0;
	bits |= (results.reset_dr == 0x267209U) ? 8U : 0;	/* 26-12-09, Wednesday */
	bool bkp = true;

	for (unsigned i = 2; i < RTC_BKP_COUNT; i++) {
		bkp &= RTC_BKPXR(i) == BKP_PATTERN(i);
	}
	bits |= bkp ? 16U : 0;
	results.reset_check = bits;
	if (bits == 0x1F) {
		results.ok |= 1U << OK_RESET;
	}
}

/* Set a date and time 1 s before a rollover; wait for it; record the result. */
static void rollover(unsigned idx, uint8_t y, uint8_t mo, uint8_t d, enum rtc_weekday wd,
		     uint8_t h, bool am, uint32_t want_tr, uint32_t want_dr, unsigned ok_bit)
{
	init_enter();
	rtc_calendar_set_date(y, mo, d, wd);
	rtc_time_set_time(h, 59, 59, am);
	init_leave();
	wait_second_edge();
	delay_us(10000);
	read_cal((uint32_t *)&results.roll_tr[idx], (uint32_t *)&results.roll_dr[idx]);
	if (results.roll_tr[idx] == want_tr && results.roll_dr[idx] == want_dr) {
		results.ok |= 1U << ok_bit;
	}
}

/* Each single-field setter, on top of a full date and time. */
static void test_fields(void)
{
	init_enter();
	rtc_calendar_set_date(26, 12, 9, RTC_DR_WDU_WED);
	rtc_time_set_time(12, 0, 0, true);
	rtc_calendar_set_year(25);
	rtc_calendar_set_month(7);
	rtc_calendar_set_day(31);
	rtc_calendar_set_weekday(RTC_DR_WDU_THU);
	rtc_time_set_hour(8, true);
	rtc_time_set_minute(34);
	rtc_time_set_second(56);
	init_leave();
	read_cal((uint32_t *)&results.fields_tr, (uint32_t *)&results.fields_dr);
	/* 2025-07-31 Thursday 08:34:56 */
	if (results.fields_tr == 0x083456 && results.fields_dr == 0x258731) {
		results.ok |= 1U << OK_FIELDS;
	}
}

static void test_calendar(void)
{
	test_fields();

	/* 2026-12-31 Thu 23:59:59 -> 2027-01-01 Fri 00:00:00 */
	rollover(0, 26, 12, 31, RTC_DR_WDU_THU, 23, true, 0x000000, 0x27A101, OK_YEAR);
	/* 2026-04-30 Thu -> 05-01 Fri */
	rollover(1, 26, 4, 30, RTC_DR_WDU_THU, 23, true, 0x000000, 0x26A501, OK_MONTH30);
	/* 2028-02-28 Mon -> 02-29 Tue */
	rollover(2, 28, 2, 28, RTC_DR_WDU_MON, 23, true, 0x000000, 0x284229, OK_LEAP);
	/* 2027-02-28 Sun -> 03-01 Mon */
	rollover(3, 27, 2, 28, RTC_DR_WDU_SUN, 23, true, 0x000000, 0x272301, OK_NONLEAP);

	/* 12-hour format */
	init_enter();
	rtc_set_pm_format();
	init_leave();
	/* 2026-12-09 Wed 11:59:59 AM -> 12:00:00 PM */
	rollover(4, 26, 12, 9, RTC_DR_WDU_WED, 11, true, RTC_TR_PM | 0x120000, 0x267209,
		 OK_12H_NOON);
	/* 11:59:59 PM -> 12:00:00 AM on Thursday the 10th */
	rollover(5, 26, 12, 9, RTC_DR_WDU_WED, 11, false, 0x120000, 0x269210, OK_12H_MIDNIGHT);
	init_enter();
	rtc_set_am_format();
	init_leave();
}

void rtc_isr(void)
{
	const uint32_t now = dwt_read_cycle_counter();
	const uint32_t sr = RTC_SR;

	if (sr & RTC_SR_WUTF) {
		if (wakeups == 0) {
			wakeup_first = now;
		}
		wakeup_last = now;
		wakeups++;
	}
	if (sr & RTC_SR_ALRAF) {
		uint32_t tr, dr;

		read_cal(&tr, &dr);
		alarm_a_tr = tr;
		alarm_a_at = now;
		alarm_a++;
	}
	if (sr & RTC_SR_ALRBF) {
		alarm_b++;
	}
	rtc_clear_flags(sr & (RTC_SCR_CWUTF | RTC_SCR_CALRAF | RTC_SCR_CALRBF));
}

/* RTC / 16 = 2048 Hz; WUT 204: a wakeup every 205 counts, 100.098 ms. */
static void test_wakeup(void)
{
	nvic_enable_irq(NVIC_RTC_IRQ);
	rtc_unlock();
	rtc_set_wakeup_time(204, RTC_CR_WUCLKSEL_RTC_DIV16);
	rtc_clear_wakeup_flag();
	RTC_CR |= RTC_CR_WUTIE;
	rtc_lock();
	delay_us(560000);
	rtc_unlock();
	RTC_CR &= ~(RTC_CR_WUTIE | RTC_CR_WUTE);
	rtc_lock();
	results.wakeup_count = wakeups;
	if (wakeups >= 2) {
		results.wakeup_us_x10 = (uint32_t)((uint64_t)(wakeup_last - wakeup_first) * 10 /
						   cycles_per_us() / (wakeups - 1));
	}
	/* 1000976 x 0.1 us, within 0.1 % */
	if (wakeups == 5 && results.wakeup_us_x10 > 999976 && results.wakeup_us_x10 < 1001976) {
		results.ok |= 1U << OK_WAKEUP;
	}
}

static void test_alarms(void)
{
	uint32_t tr, dr;

	/* Alarm A: the seconds two ahead; date, hours and minutes masked. */
	wait_second_edge();
	read_cal(&tr, &dr);
	const unsigned target = (bcd(tr & 0x7F) + 2) % 60;
	const uint32_t set_at = dwt_read_cycle_counter();

	rtc_unlock();
	RTC_CR &= ~(RTC_CR_ALRAE | RTC_CR_ALRBE);
	RTC_ALRMAR = RTC_ALRMXR_MSK4 | RTC_ALRMXR_MSK3 | RTC_ALRMXR_MSK2 |
		     ((target / 10) << RTC_ALRMXR_ST_SHIFT) | (target % 10);
	RTC_ALRMASSR = 0;	/* sub-seconds not compared */
	/* Alarm B: everything masked, so every second. */
	RTC_ALRMBR = RTC_ALRMXR_MSK4 | RTC_ALRMXR_MSK3 | RTC_ALRMXR_MSK2 | RTC_ALRMXR_MSK1;
	RTC_ALRMBSSR = 0;
	rtc_clear_flags(RTC_SCR_CALRAF | RTC_SCR_CALRBF);
	RTC_CR |= RTC_CR_ALRAE | RTC_CR_ALRAIE | RTC_CR_ALRBE | RTC_CR_ALRBIE;
	rtc_lock();
	delay_us(3500000);
	rtc_unlock();
	RTC_CR &= ~(RTC_CR_ALRAE | RTC_CR_ALRAIE | RTC_CR_ALRBE | RTC_CR_ALRBIE);
	rtc_lock();
	nvic_disable_irq(NVIC_RTC_IRQ);

	results.alarm_a_count = alarm_a;
	results.alarm_a_sec = bcd(alarm_a_tr & 0x7F);
	results.alarm_a_ms = (alarm_a_at - set_at) / (1000U * cycles_per_us());
	results.alarm_b_count = alarm_b;
	if (alarm_a == 1 && results.alarm_a_sec == target && results.alarm_a_ms >= 1990 &&
	    results.alarm_a_ms <= 2010) {
		results.ok |= 1U << OK_ALARM_A;
	}
	if (alarm_b == 3) {
		results.ok |= 1U << OK_ALARM_B;
	}
}

static void phase2(void)
{
	results.phase2 = 1;
	pwr_disable_backup_domain_write_protect();
	RTC_BKPXR(0) = 0;	/* the next run starts at phase 1 */
	check_reset();

	results.lse_ppm = measure_ppm(2);
	if (results.lse_ppm > -200 && results.lse_ppm < 200) {
		results.ok |= 1U << OK_LSE_PPM;
	}
	test_calendar();
	test_wakeup();
	test_alarms();
}

/* LSI, nominally 32 kHz: prescalers for 32000 Hz, measure 1 s. */
static void test_lsi(void)
{
	if (rtc_start(RCC_LSI, 249, 127)) {
		const int32_t ppm = measure_ppm(1);

		results.lsi_hz = (uint32_t)(32000 + (int64_t)32000 * ppm / 1000000);
		if (results.lsi_hz > 30400 && results.lsi_hz < 33600) {
			results.ok |= 1U << OK_LSI;
		}
	}
}

/* HSE / 50 = 160 kHz: the core clock's own crystal, so ~0 ppm. */
static void test_hse(void)
{
	rcc_osc_off(RCC_LSI);
	rcc_set_rtc_hse_divider(50);
	if (rtc_start(RCC_HSE, 1249, 127)) {
		results.hse_ppm = measure_ppm(2);
		if (results.hse_ppm > -3 && results.hse_ppm < 3) {
			results.ok |= 1U << OK_HSE;
		}
	}
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_250mhz);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_RTCAPB);
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	if (RTC_BKPXR(0) != MAGIC) {
		domain_reset();
		phase1();
	}
	phase2();
	domain_reset();
	test_lsi();
	domain_reset();
	test_hse();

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
