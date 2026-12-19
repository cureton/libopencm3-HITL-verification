/*
 * Blink for the WeAct STM32G030F6 core board: the LED (PA4) flashes at
 * 2 Hz, timed by SysTick at 64 MHz. The board's only key is on PA14
 * (SWCLK/BOOT0), so there is no rate control. `ticks` counts milliseconds
 * since start: `make results RESULTS=ticks` twice shows the clock running.
 */
#include <libopencm3/cm3/systick.h>
#include <libopencm3/cm3/nvic.h>
#include "board.h"

volatile uint32_t ticks;

void sys_tick_handler(void)
{
	ticks++;
	if (ticks % 250U == 0U) {
		led_toggle();
	}
}

int main(void)
{
	board_clock_setup();
	led_setup();

	systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
	systick_set_reload(rcc_ahb_frequency / 1000U - 1U);
	systick_counter_enable();
	systick_interrupt_enable();

	/* No WFI: a sleeping core can make attaching the debugger unreliable */
	for (;;) {
		continue;
	}
}
