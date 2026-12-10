/*
 * WeAct Studio STM32F411CEU6 "Black Pill" (MiniF4) core board V3.1,
 * unmodified, as reference hardware: the reference mass-storage device
 * for the USB host tests. It is plugged into the host board's USB-C port
 * through an OTG adapter and powered by its VBUS. Its SWD header goes to
 * its own probe (see README.md).
 *
 * LED on PC13, lit when LOW (to 3.3 V through 1.5k). KEY on PA0, to ground
 * when pressed. 25 MHz HSE crystal and 32.768 kHz LSE crystal. USB is on
 * PA11 (D-) / PA12 (D+). No wire on PA9 (VBUS): the device turns VBUS
 * sensing off.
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

/* 96 MHz from the 25 MHz crystal: USB 48 MHz. */
static inline void board_clock_setup(void)
{
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);
}

#endif
