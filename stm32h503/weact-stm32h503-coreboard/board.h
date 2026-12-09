/*
 * WeAct Studio STM32H503CB core board.
 * LED on PC13, lit when high. KEY on PA0, to ground when pressed, so it
 * needs the internal pull-up and reads low when pressed. 8 MHz HSE crystal
 * and 32.768 kHz LSE crystal. USB is on PA11 (D-) / PA12 (D+).
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>

#define LED_PORT GPIOC
#define LED_PIN  GPIO13
#define KEY_PORT GPIOA
#define KEY_PIN  GPIO0

#endif
