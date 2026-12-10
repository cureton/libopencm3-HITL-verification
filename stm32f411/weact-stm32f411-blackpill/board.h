/*
 * WeAct Studio STM32F411CEU6 "Black Pill" (MiniF4) core board V3.1.
 * LED on PC13, lit when LOW (to 3.3 V through 1.5k). KEY on PA0, to ground
 * when pressed, so it needs the internal pull-up and reads low when pressed.
 * 25 MHz HSE crystal and 32.768 kHz LSE crystal. USB is on PA11 (D-) /
 * PA12 (D+). PB2 is BOOT1 (10k to ground).
 *
 * USB needs PA9 (OTG_FS_VBUS, 5 V tolerant) tied to the board's +5 V: the
 * board doesn't connect it, and libopencm3's otgfs driver turns VBUS sensing
 * on, so without +5 V on PA9 the core never connects D+ and the device never
 * enumerates (usb-vbus-selftest checks this). So PA9 is never driven here.
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

#define LED_PORT GPIOC
#define LED_PIN  GPIO13
#define KEY_PORT GPIOA
#define KEY_PIN  GPIO0

static inline void led_on(void)
{
	gpio_clear(LED_PORT, LED_PIN);
}

static inline void led_off(void)
{
	gpio_set(LED_PORT, LED_PIN);
}

static inline void led_toggle(void)
{
	gpio_toggle(LED_PORT, LED_PIN);
}

/* 96 MHz from the 25 MHz crystal: USB 48 MHz. */
static inline void board_clock_setup(void)
{
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);
}

#endif
