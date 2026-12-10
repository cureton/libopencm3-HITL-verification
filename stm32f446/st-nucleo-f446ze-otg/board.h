/*
 * ST NUCLEO-F446ZE (Nucleo-144, MB1137), STM32F446ZET6, in the USB OTG
 * (host) setup; the same board and definitions as ../st-nucleo-f446ze.
 * Default solder bridges (UM1974):
 *  - LEDs, lit when HIGH: LD1 green PB0, LD2 blue PB7, LD3 red PB14. The
 *    tests use LD1 for pass/fail (LED_*); LD3 is free for tests to use.
 *  - B1 USER on PC13, high when pressed (pull-down on the board).
 *  - HSE: 8 MHz from the ST-LINK's MCO into PH0 (no crystal: HSE bypass).
 *  - LSE: 32.768 kHz crystal X2 on PC14/PC15.
 *  - USB OTG FS on CN13 (micro-AB): PA11/PA12, VBUS to PA9, ID to PA10,
 *    VBUS power switch enable PG6, overcurrent PG7. CN13 can't power the
 *    board: plug the ST-LINK USB (CN1) in first.
 *  - ST-LINK virtual COM port: USART3 on PD8 (TX) / PD9 (RX).
 *  - SWO: PB3 to the ST-LINK.
 *  - No Ethernet PHY on the F446ZE variant.
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

#define LED_PORT GPIOB
#define LED_PIN  GPIO0		/* LD1 green */
#define LED2_PIN GPIO7		/* LD2 blue */
#define LED3_PIN GPIO14		/* LD3 red */
#define KEY_PORT GPIOC
#define KEY_PIN  GPIO13		/* B1 USER */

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
 * 168 MHz from the ST-LINK's 8 MHz MCO (HSE bypass): APB1 42 MHz, APB2
 * 84 MHz, USB 48 MHz. rcc_clock_setup_pll() doesn't set HSEBYP, so set it
 * first (it can only be written while HSE is off, as it is from reset).
 */
static inline void board_clock_setup(void)
{
	rcc_osc_bypass_enable(RCC_HSE);
	rcc_clock_setup_pll(&rcc_hse_8mhz_3v3[RCC_CLOCK_3V3_168MHZ]);
}

#endif
