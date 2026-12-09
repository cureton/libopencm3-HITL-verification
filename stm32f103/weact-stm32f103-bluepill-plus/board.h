/*
 * WeAct Studio BluePill Plus core board V1.1, STM32F103C8T6.
 * LED on PB2, lit when HIGH (to ground through 1.5k); PB2 is also BOOT1
 * (10k to ground). KEY on PA0, to 3.3 V through 330R when pressed, so it
 * needs the internal pull-down and reads high when pressed. 8 MHz HSE
 * crystal and 32.768 kHz LSE crystal. USB is on PA11 (D-) / PA12 (D+), with
 * a fixed 1.5k pull-up on D+ (the F103's USB has no VBUS sensing and no
 * internal pull-up).
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>

#define LED_PORT GPIOB
#define LED_PIN  GPIO2
#define KEY_PORT GPIOA
#define KEY_PIN  GPIO0

static inline void led_on(void)
{
	gpio_set(LED_PORT, LED_PIN);
}

static inline void led_off(void)
{
	gpio_clear(LED_PORT, LED_PIN);
}

static inline void led_toggle(void)
{
	gpio_toggle(LED_PORT, LED_PIN);
}

/* LED pin as a 2 MHz push-pull output (F1 GPIO configuration). */
static inline void led_setup(void)
{
	gpio_set_mode(LED_PORT, GPIO_MODE_OUTPUT_2_MHZ, GPIO_CNF_OUTPUT_PUSHPULL, LED_PIN);
}

#endif
