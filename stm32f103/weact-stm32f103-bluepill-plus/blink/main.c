/*
 * Blink: flash the LED on PB2; each press of KEY (PA0) steps the rate
 * slow -> medium -> fast -> slow. Holding KEY keeps the LED on.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/systick.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

static volatile uint32_t ticks_ms;

void sys_tick_handler(void)
{
	ticks_ms++;
}

static void board_init(void)
{
	/* 72 MHz from the 8 MHz crystal (48 MHz for USB). */
	rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);

	led_off();
	led_setup();
	/* KEY pulls PA0 high: input with the pull-down (ODR bit clear). */
	gpio_clear(KEY_PORT, KEY_PIN);
	gpio_set_mode(KEY_PORT, GPIO_MODE_INPUT, GPIO_CNF_INPUT_PULL_UPDOWN, KEY_PIN);

	systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
	systick_set_reload(rcc_ahb_frequency / 1000 - 1);
	systick_clear();
	systick_interrupt_enable();
	systick_counter_enable();
}

static bool key_down(void)
{
	return gpio_get(KEY_PORT, KEY_PIN);
}

int main(void)
{
	static const uint32_t half_period_ms[] = { 500, 200, 80 };
	unsigned rate = 0;
	bool led = false, pressed = false;
	uint32_t last_toggle = 0, last_change = 0;

	board_init();

	for (;;) {
		uint32_t now = ticks_ms;

		/* Debounce: accept a new key state once it has been stable 20 ms. */
		bool down = key_down();
		if (down != pressed) {
			if (now - last_change >= 20) {
				pressed = down;
				last_change = now;
				if (pressed)
					rate = (rate + 1) % 3;
			}
		} else {
			last_change = now;
		}

		if (pressed) {
			led_on();
			led = true;
			last_toggle = now;
			continue;
		}
		if (now - last_toggle >= half_period_ms[rate]) {
			last_toggle = now;
			led = !led;
			if (led)
				led_on();
			else
				led_off();
		}
	}
}
