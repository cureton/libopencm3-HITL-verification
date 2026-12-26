# STM32G030: weact-stm32g030-coreboard

Hardware-in-the-loop tests of the libopencm3 STM32G0 support on a WeAct
Studio STM32G0 core board with an STM32G030F6P6 (TSSOP20, 32 KB flash,
8 KB RAM; `BOARD = weact-stm32g030-coreboard` in [`board.mk`](board.mk)).
Part of [libopencm3-HITL-verification](../../README.md).

The G030 is a Cortex-M0+: it has no DWT cycle counter, so the tests time
things with [`app-test-lib/cycles.h`](../../app-test-lib/cycles.h), which
builds a 32-bit cycle count from SysTick (24-bit, reloading at 0xFFFFFF)
and its wrap interrupt. It has no USB and no LPUART, and libopencm3 has no
G0 RTC driver, so there is no RTC or USB test.

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PA4, active low) at 2 Hz from a 1 kHz SysTick. |
| `adc-selftest/` | Tests the ADC with no wiring: ADC clock from each source (async SYSCLK, PLL P, HSI16 through the prescaler, down to /256; sync PCLK/2, PCLK/4) from the conversion rate, calibration, VDDA from VREFINT and the temperature against the factory calibration (taken at 3.0 V on the G0), 12/10/8/6-bit resolution, left alignment, channel sequences in both scan directions, 16x oversampling, and TIM3-triggered conversions. |
| `crc-selftest/` | Tests the programmable CRC unit with no wiring: the same checks as the H503 (generated from one template): reset value, vectors, chaining, `crc_calculate_block()`, random buffers, reset part-way, IDR, speed, the `crc_v2` setters, reset defaults, and standard CRCs of "123456789" at 32, 16, 8 and 7 bits. |
| `dma-selftest/` | Tests DMA1 (5 channels) and the DMAMUX with no wiring: memory-to-memory copies on every channel with TC/HT flags, data width conversion, TC interrupts through the shared vectors, the TIM3_UP request routed to channel 3 and then to channel 5 (the other channel stays idle), stopping a running channel, and the ADC to memory in circular mode. |
| `timer-selftest/` | Tests TIM1, TIM3, TIM14, TIM16 and TIM17 with no wiring: count rates under four APB prescaler settings, the prescaler, 1 kHz update interrupts, and 8 kHz 30% PWM on each timer's channel 1. TIM1 and TIM3 capture their own output on channel 2; the single-channel timers are checked by sampling the pin against CNT. Uses PA6, PA7 and PA8. |
| `usart-selftest/` | Tests USART1 and USART2 with no wiring (single-wire half-duplex, so each byte echoes back): every byte value, the baud rate timed against the cycle count, parity, 2 stop bits, 8x oversampling up to 8 Mbaud, and USART1's four kernel clocks (PCLK, SYSCLK, HSI16, and the LSE crystal at 2048 baud). Uses PB6 and PA2. |

Each self-test lights the LED if it passes and flashes it fast if not; the
details are in its `results` variables (`make results`). All run the core
at 64 MHz from HSI16 through the PLL (`board_clock_setup()`); the board
has no HSE crystal.

## Test harness

![Test harness: host PC, ST-LINK on the SWD header (also powering the board), and the planned jumper wires](docs/test-harness.svg)

References:

- Board: WeAct Studio's STM32G0xx/C0xx core board V1.0 schematic.
- Chip: ST's [STM32G030x6/x8 datasheet (DS12991)](https://www.st.com/resource/en/datasheet/stm32g030c6.pdf),
  the STM32G0x0 reference manual (RM0454) and the STM32G030 errata
  (ES0486).

Board facts (from the schematic):

- LED D1 on PA4, active low. KEY on PA14 (SWCLK/BOOT0). SW1 is NRST.
- No HSE. A 32.768 kHz crystal on PC14/PC15 (solder bridges SB1/SB2 take
  them to the header instead); it starts at the reset drive.
- An ME6216 regulator from the 5V pin; no USB connector.
- On the TSSOP20 several GPIOs share a pad: PB7/PB8, PB9/PC14,
  PB0/PB1/PB2/PA8, PB3/PB4/PB5/PB6, PA14/PA15, and PA11 and PA12 carry PA9
  and PA10 only through the SYSCFG remap. The tests leave the pins they
  don't use in their reset (analog) mode.

Wiring:

- **ST-LINK/V2-1** to the 4-pin SWD header (P1): 3V3, SWDIO, SWCLK and
  GND.
- No jumper wires yet. The SPI, I2C and harness self-tests are still to
  come; the planned wires are PA5–PA0, PA6–PA3 and PA7–PB7 (SPI1 ↔ SPI2),
  and PB6–PA11 and PB7–PA12 (I2C1 ↔ I2C2), sharing PB7.

## Findings

- **libopencm3 link failures, fixed in the fork:** the G0 headers declared
  the programmable CRC calls (`common/crc_v2.h`) but the library didn't
  build `crc_v2.c` (branch `g0-crc-v2`); and `g0/timer.h` had no
  `timer_ic_set_polarity()`, which the F0/F3/F4/G4 have (branch
  `g0-timer-ic-polarity`).
- **Silicon erratum:** TIM16 and TIM17 run from SYSCLK whatever the APB
  prescaler ("TIM16 and TIM17 are unduly clocked by SYSCLK", ES0486
  2.6.5): with APB /4 and /16 they count at 64 MHz while TIM3 and TIM14
  count at 32 and 8 MHz. `rcc_get_timer_clk_freq()` doesn't know of it;
  `timer-selftest` checks TIM16/17 against SYSCLK and records the cases in
  `erratum_seen`.
- **Not in libopencm3 for the G0:** ADC oversampling and external trigger
  calls, and `rcc_get_adc_clk_freq()` (`adc-selftest` sets those registers
  itself).
- `rcc_clock_setup()` with the 64 MHz preset sets a PLL P divider but leaves
  the P output off: selecting PLL P as the ADC clock without
  `rcc_enable_pllp(true)` leaves the ADC unclocked, and `adc_calibrate()`
  never returns.
- With 8x oversampling the USART drops USARTDIV bit 0, so the divider is
  always even; `usart_set_baudrate()` rounds before losing the bit and can
  land a whole step off (115200 from 64 MHz: 115315 rather than 115108).
  `usart_get_baudrate()` reports the rate actually set.
