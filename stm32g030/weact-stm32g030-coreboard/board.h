/*
 * WeAct Studio STM32G0xxC0xx core board V1.0 with an STM32G030F6P6 (TSSOP20,
 * 32 KB flash, 8 KB RAM). From the board's schematic:
 *
 * LED D1 (blue) on PA4, lit when LOW (to 3.3 V through 10k, so it is dim).
 * KEY (SW2) is on PA14, which is also SWCLK and BOOT0: pressing it pulls
 * PA14 to 3.3 V through 330R (10k pull-down otherwise). The tests don't use
 * it: PA14 stays SWCLK. SW1 resets (PF2-NRST).
 * No HSE crystal: clocks come from HSI16 (64 MHz through the PLL). A
 * 32.768 kHz LSE crystal is on PC14/PC15 (solder bridges SB1/SB2 join those
 * pins to the header instead). No USB (the G030 has none); the board is
 * powered at 5 V through its regulator or at 3.3 V on the headers.
 */
#ifndef BOARD_H
#define BOARD_H

#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>

#define LED_PORT GPIOA
#define LED_PIN  GPIO4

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

static inline void led_setup(void)
{
	rcc_periph_clock_enable(RCC_GPIOA);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
}

/* 64 MHz from HSI16 through the PLL (AHB and APB 64 MHz). */
static inline void board_clock_setup(void)
{
	rcc_clock_setup(&rcc_clock_config[RCC_CLOCK_CONFIG_HSI_PLL_64MHZ]);
}

#endif
