/*
 * WeAct Studio STM32F4 64-pin core board V1.1 with an STM32F446RET6
 * (schematic: WeAct's STM32F4_64Pin_CoreBoard repository, Hardware/):
 *  - LED D1 (blue) on PB2, lit when HIGH (PB2 is also BOOT1, 10k to GND).
 *  - KEY (K2) on PC13, to 3.3 V through 330R: high when pressed. No
 *    pull-down on the board: turn on the internal one.
 *  - HSE: 8 MHz crystal (X2). LSE: 32.768 kHz crystal (X1) on PC14/PC15.
 *  - USB-C: PA11/PA12 straight to the connector, 5.1k CC pull-downs
 *    (device). VBUS reaches VCC through diode D4 (SB3 bridges it, open)
 *    and is not wired to PA9: tie PA9 to VCC for VBUS sensing.
 *  - SWD header P5: 3V3, SWDIO, SWCLK, GND, NRST, PA9/PA10 (USART1).
 *  - BOOT0 button K3; microSD socket on SDIO (PC8-PC12, PD2).
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

#define LED_PORT GPIOB
#define LED_PIN  GPIO2		/* D1 blue */
#define KEY_PORT GPIOC
#define KEY_PIN  GPIO13		/* K2 KEY */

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

/*
 * 168 MHz from the 8 MHz crystal: AHB 168 MHz, APB1 42 MHz, APB2 84 MHz,
 * USB 48 MHz. (The Nucleo's HSE is bypass from the ST-LINK; this one is a
 * real crystal, libopencm3's default.)
 */
static inline void board_clock_setup(void)
{
	rcc_clock_setup_pll(&rcc_hse_8mhz_3v3[RCC_CLOCK_3V3_168MHZ]);
}

#endif
