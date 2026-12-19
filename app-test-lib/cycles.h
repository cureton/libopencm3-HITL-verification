/*
 * A free-running 32-bit core cycle counter for timing checks, on any core.
 *
 * Cortex-M3/M4/M7/M33 have the DWT cycle counter (CYCCNT). Cortex-M0/M0+
 * have none, so there the counter is built from SysTick: its 24-bit counter
 * runs from the core clock and reloads at 0xFFFFFF, and its interrupt
 * counts the reloads. Both count core cycles and wrap at 2^32 (67 s at
 * 64 MHz), so `cycles_now() - start` works the same on either.
 *
 * On the M0+ this owns SysTick (a test using it must not also use SysTick
 * itself), and the count only advances past a reload while the SysTick
 * exception can run: with interrupts masked, or inside a handler of the
 * same or higher priority, time it in pieces shorter than 2^24 cycles
 * (262 ms at 64 MHz). cycles_enable() gives SysTick the highest priority so
 * other handlers don't hold it off.
 *
 * Call cycles_enable() after setting the clock.
 */
#ifndef CYCLES_H
#define CYCLES_H

#include <stdint.h>

#if defined(__ARM_ARCH_6M__)

#include <libopencm3/cm3/systick.h>
#include <libopencm3/cm3/scb.h>
#include <libopencm3/cm3/nvic.h>

static volatile uint32_t cycles_wraps;

void sys_tick_handler(void)
{
	cycles_wraps++;
}

static inline void cycles_enable(void)
{
	/* SysTick priority (SHPR3 bits 31:24) to 0, the highest */
	SCB_SHPR32(2) &= 0x00FFFFFFU;
	systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
	systick_set_reload(0x00FFFFFFU);
	STK_CVR = 0U;
	cycles_wraps = 0U;
	systick_interrupt_enable();
	systick_counter_enable();
}

static inline uint32_t cycles_now(void)
{
	uint32_t wraps = cycles_wraps;
	uint32_t count = STK_CVR;

	/* A reload between the two reads: read the counter again after it */
	if (cycles_wraps != wraps) {
		wraps = cycles_wraps;
		count = STK_CVR;
	}
	return (wraps << 24) + (0x00FFFFFFU - count);
}

#else

#include <libopencm3/cm3/dwt.h>

static inline void cycles_enable(void)
{
	dwt_enable_cycle_counter();
}

static inline uint32_t cycles_now(void)
{
	return dwt_read_cycle_counter();
}

#endif

#endif
