# STM32F103: weact-stm32f103-bluepill-plus

Hardware-in-the-loop tests of the libopencm3 STM32F1 support on a WeAct
Studio STM32F103C8T6 "BluePill Plus" core board V1.1
(`BOARD = weact-stm32f103-bluepill-plus` in [`board.mk`](board.mk)). Part
of [libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PB2, lit when high). Each press of KEY (PA0) steps the rate slow → medium → fast; holding KEY keeps the LED on. |
| `adc-selftest/` | Tests ADC1 with no wiring: ADC clock prescalers from the conversion rate, calibration, VDDA from VREFINT, the temperature sensor (typical V25 and slope), left alignment, a scan sequence read by DMA, injected conversions with an offset, the analog watchdog, TIM3 TRGO-triggered conversions, and that a software start only converts with EXTSEL = SWSTART. With the SPI self-test wires it also reads PA5/PA6/PA7 driven from PB13/PB14/PB15. |
| `crc-selftest/` | Tests the CRC unit with no wiring against a software model and constants worked out off-target: the reset value, single-word vectors (including "12345678" as CRC-32/MPEG-2), word-by-word chaining, `crc_calculate_block()`, 64 random buffers, a reset part-way through, the free data register (IDR, 8 bits) across a reset, and the speed against software. |
| `dma-selftest/` | Tests DMA1 with no wiring: memory-to-memory copies on all 7 channels with TC/HT flags, 8- to 32-bit width conversion, TC interrupts on every vector, TIM3_UP (channel 3) pacing writes to TIM3, stopping a running channel, and ADC1 into a circular buffer (channel 1). |
| `harness-selftest/` | Checks the test harness before the self-tests: the five jumper wires. Drives each wire end high and low against both pulls; the other end must follow, and no other harness pin or pin to leave free may (a short or a misplaced wire). `report` says it in words, e.g. `PA5-PB13 ok; ... PASS`, or `OPEN`/`WEAK`/`SHORT` with the pins. Runs on the reset clock. |
| `i2c-selftest/` | Tests I2C1 (PB6 SCL, PB7 SDA) as master. The F1 can't pull up an open-drain pin and the board has no I2C pull-ups, so the bus needs either the wires (PB6–PB10, PB7–PB11: PB10/PB11's input pull-ups then pull the bus up) or external pull-ups. Part 1: addresses an absent device at 100 and 400 kHz with several APB1 clocks, checking the NACK and timing SCL. Part 2 (wires and external pull-ups): writes to I2C2 as an interrupt-driven slave at 0x3C and reads back through a register index with a repeated start. `bus` reports what was found. |
| `rtc-selftest/` | Tests the counter RTC on the 32.768 kHz LSE crystal, in two phases around a system reset: `rtc_auto_awake()` leaves a running RTC alone, and the counter and backup registers survive the reset; LSE accuracy against the HSE crystal; second, alarm (RTC and EXTI 17 vectors) and overflow flags; RTCSEL being write-once; LSI and HSE/128 clock sources. |
| `spi-selftest/` | Tests SPI1 and SPI2 with no wiring: SCK rate for several prescalers on APB2 and APB1 (DMA-fed, up to 18 MHz), that each library call sends exactly one frame, and the receive path with MISO pulled up and down. With three wires, PA5–PB13, PA6–PB14 and PA7–PB15, SPI1 also exchanges frames with SPI2 as slave in all four modes, 8/16-bit, MSB and LSB first, and with hardware CRC (matching and mismatched polynomials). |
| `timer-selftest/` | Tests TIM1-4 with no wiring: count rate against the cycle counter under four APB prescaler settings, prescaler, 1 kHz update interrupts on every timer, and 8 kHz 30% PWM measured by capturing both edges of the same pin (the F1 has no both-edge capture, so the polarity flips after each one). |
| `usart-selftest/` | Tests USART1, 2 and 3 with no wiring (single-wire half-duplex, so each byte echoes back): every byte value, baud rate timed with the cycle counter up to 4.5 Mbaud, parity and 2 stop bits. |
| `usb-cdc-loopback/` | USB CDC-ACM serial port (VID:PID 1209:0001, pid.codes test ID) that echoes everything back. LED on when configured, blinks off on traffic, slow blink when unconfigured. Holds D+ (PA12) low for 20 ms at start, so the host sees it again after a reflash despite the board's fixed D+ pull-up. |

Each self-test lights the LED if it passes and flashes it fast if not; the
details are in its `results` variables (see [Results](#results)). All run
the core at 72 MHz from the 8 MHz crystal
(`rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]`: APB1 36 MHz, APB2 72 MHz, USB
48 MHz), except where a test changes the APB prescalers.

## Test harness

![Test harness: host PC, ST-LINK/V2 on the SWD header, USB-C, and the jumper wires](docs/test-harness.svg)

References:

- Board (schematic, pinout): WeAct Studio's
  [BluePill-Plus repository](https://github.com/WeActStudio/BluePill-Plus).
- Chip: ST's [STM32F103x8/B datasheet](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf),
  [reference manual (RM0008)](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
  and [errata (ES096)](https://www.st.com/resource/en/errata_sheet/es096-stm32f101x8b-stm32f102x8b-and-stm32f103x8b-mediumdensity-device-limitations-stmicroelectronics.pdf).
  The board is also sold with GD32, CH32 and APM32 parts; these tests are
  for a genuine STM32F103C8T6 (the one used reads IDCODE 0x20036410).

Wiring:

- **ST-LINK/V2** to the board's 4-pin SWD header P3 (3V3, DIO, CLK,
  GND): SWDIO to DIO (PA13), SWCLK to CLK (PA14), and GND. No NRST or 3.3V
  wire: the board is powered from USB-C.
- **USB-C** to the host powers the board and carries the USB test. The
  F103's USB has no VBUS sensing and the board has a fixed 1.5k D+
  pull-up, so no VBUS wire is needed.
- Leave free during the tests: PA0 (KEY: don't press it during
  `timer-selftest`), PA2, PA4, PA8 and PA9. The W25Q32 flash footprint U3
  (PA4–PA7) must be unfitted, as SPI1's pins carry jumpers.

Jumper wires (all optional; each test detects its own wires and skips
the part that needs them):

| Wire | Signal | Used by |
|---|---|---|
| PB6–PB10 | I2C SCL (I2C1 ↔ I2C2) | `i2c-selftest` |
| PB7–PB11 | I2C SDA (I2C1 ↔ I2C2) | `i2c-selftest` |
| 4.7k PB10–3V3, PB11–3V3 | I2C pull-ups | `i2c-selftest` part 2 |
| PA5–PB13 | SPI SCK (SPI1 ↔ SPI2) | `spi-selftest`, `adc-selftest` (wired part) |
| PA6–PB14 | SPI MISO | `spi-selftest`, `adc-selftest` (wired part) |
| PA7–PB15 | SPI MOSI | `spi-selftest`, `adc-selftest` (wired part) |

To check the harness, run `make -C harness-selftest flash results` after fitting the wires: `report` ends in `PASS` when every wire is there and nothing is shorted, and names any wire that is open, weak or on the wrong pin.

`timer-selftest` drives PWM on PA6 and PB6 and `usart-selftest` uses
PB10, all with the jumpers in place.

## Build

From this directory, after `git submodule update --init` at the top:

```sh
make -C blink                 # builds libopencm3 (stm32/f1) the first time
make -C usb-cdc-loopback
```

Needs `arm-none-eabi-gcc` and Python 3. The linker script is generated by
libopencm3 for `DEVICE=stm32f103c8t6` (64 KB flash, 20 KB RAM).

## Flash

```sh
make -C blink flash
```

`../tools/flash.sh` programs the `.bin` with OpenOCD 0.12 (its stock
`stm32f1x` target), through an ST-LINK in HLA mode or, with
`PROBE=cmsis-dap` (on the command line or in `mk/rig.mk`), a CMSIS-DAP
probe; this board has run every test through a WCH-Link in ARM mode.
The SWD clock defaults to 1000 kHz; set `SWD_KHZ=` to change it
(`../tools/stm32f103.cfg` keeps it through resets).

## Results

```sh
make -C rtc-selftest results
```

attaches gdb through OpenOCD, prints the test's result variables and
detaches, leaving the test running. `rtc-selftest` takes about 15 s.

## Findings

In the libopencm3 STM32F1 support, left unfixed in the library (the tests
work around them where an application would have to):

- `rcc_get_spi_clk_freq()` is declared in the F1 `rcc.h` but not defined
  in the F1 library, so calling it fails to link.
- `rcc_set_ppre1()`/`rcc_set_ppre2()` don't update
  `rcc_apb1_frequency`/`rcc_apb2_frequency`.
- `adc_start_conversion_regular()` returns once SWSTART clears, but on the
  F1 no conversion happens unless the external trigger is enabled with
  EXTSEL = SWSTART (`adc_enable_external_trigger_regular()`); nothing in
  the library sets this up.
- `i2c_transfer7()` waits forever on a NACK, and `rtc_awake_from_off()`
  waits forever for LSERDY (no timeouts).
- `rtc_awake_from_off()` can't change the RTC clock source once one is
  selected (RCC_BDCR RTCSEL is write-once until a backup domain reset with
  `rcc_backupdomain_reset()`); it returns without an error.
- No call for USART half-duplex (CR3 HDSEL) on the F1; the test writes the
  register.

Chip behaviour the tests allow for:

- After injected conversions, a stale EOC (an injected conversion sets it
  too) keeps the analog watchdog flag from being raised by the next
  regular conversion. `adc-selftest` clears EOC/JEOC/JSTRT first.
- The RTC overflow flag (OWF) is seen before the counter reads back as 0;
  10 ms later it does.
