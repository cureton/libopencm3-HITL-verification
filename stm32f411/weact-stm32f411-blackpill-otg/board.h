/*
 * WeAct Studio STM32F411CEU6 "Black Pill" (MiniF4) core board V3.1,
 * MODIFIED for USB host use, and used for nothing else:
 *  - Solder bridge SB1 (open at the factory; across D4, the VBUS-to-5V
 *    diode) is closed, so the board's 5V rail feeds the USB-C VBUS.
 *  - The board is powered from the ST-LINK's 5V pin into its 5V pin; the
 *    USB-C port holds an OTG adapter and the device under test.
 *  - PA9 (OTG_FS_VBUS, 5 V tolerant) is wired to the 5V pin, as on the
 *    unmodified board, so the test can see VBUS.
 * Never plug this board's USB-C port into a PC: with the bridge closed,
 * the PC's VBUS and the ST-LINK's 5 V would be tied together.
 *
 * LED on PC13, lit when LOW (to 3.3 V through 1.5k). KEY on PA0, to ground
 * when pressed. 25 MHz HSE crystal and 32.768 kHz LSE crystal. USB is on
 * PA11 (D-) / PA12 (D+).
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>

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

#endif
