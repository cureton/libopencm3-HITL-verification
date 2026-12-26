# STM32F405: weact-stm32f405-coreboard

Hardware-in-the-loop tests of the libopencm3 STM32F4 support on a WeAct
Studio STM32F4 64-pin core board V1.1 with an STM32F405RGT6 (1 MB flash,
128 KB RAM + 64 KB CCM; `BOARD = weact-stm32f405-coreboard` in
[`board.mk`](board.mk)). The same board as the
[WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md), with
the original F4 (F40x) silicon: 168 MHz, no over-drive, the older OTG FS
core (as on the F411), CAN1/CAN2 and the DAC. The tests are the
[NUCLEO-F446ZE](../../stm32f446/st-nucleo-f446ze/README.md)'s with the
same five jumper wires, moved to the pins this 64-pin board has, and the
F411's USB tests. Part of [libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `blink/` | Flashes D1 (blue, PB2). Each press of KEY (PC13) steps the rate slow → medium → fast; holding KEY keeps D1 on. |
| `harness-selftest/` | Checks the harness: the five jumper wires and the PA9–VCC jumper. `report` says it in words, e.g. `PB8-PB10 ok; ... PA9 VBUS ok; PASS`. |
| `rcc-selftest/` | Runs the libopencm3 F4 presets for the 8 MHz HSE crystal and for the HSI up to 168 MHz (84, 96, 168), measuring the core clock against the LSE crystal, and checks the 48 MHz clock and that over-drive (absent here) never shows. The 180 MHz presets are skipped (see Findings). |
| `adc-selftest/` | ADC1 clock at PCLK2/4, 6, 8; VDDA from VREFINT, temperature (channel 16 on the F40x), VBAT/2 (channel 18; the F40x divides by 2); resolution, alignment, a scan sequence, injected conversions with offsets, the analog watchdog, TIM3-triggered conversions. With the SPI wires: PA5/PA6/PA7 driven from PB13/PC2/PB15. |
| `can-selftest/` | CAN1 and CAN2 in silent loopback: bit rates, filters (32-bit mask, extended, 16-bit list), FIFO interrupt and overrun, busy mailboxes, CAN2's filter bank. |
| `crc-selftest/` | The fixed CRC unit (generated with the other boards' CRC tests). |
| `dac-selftest/` | Both DAC channels read back by ADC1 on PA4/PA5: levels, formats, software trigger, triangle and noise, TIM6-triggered DMA, underrun; plus two library checks. |
| `dma-selftest/` | Memory-to-memory on all 8 DMA2 streams, width conversion, interrupts on every DMA2 stream vector, TIM3_UP requests on DMA1, ADC1 to memory in double-buffer mode, stopping a stream. |
| `i2c-selftest/` | I2C1 as master to an absent device at 100/400 kHz; with PB8–PB10 and PB9–PB11, to I2C2 as slave. |
| `rtc-selftest/` | The RTC on the LSE crystal, in two phases around a reset (about 40 s): reset survival, LSE accuracy, rollovers, 12-hour format, setters, wakeup, alarms A/B, LSI and HSE/8. |
| `spi-selftest/` | SCK rates of SPI1–SPI3, one frame per call, MISO pulled up and down; with the three SPI wires, SPI1 ↔ SPI2 in all modes and sizes. |
| `timer-selftest/` | TIM1–TIM14: count rates under APB prescalers, interrupts, PWM captured on the same pin. |
| `usart-selftest/` | All six U(S)ARTs in single-wire half-duplex: every byte, baud rate timed, 16x/8x oversampling up to 10.5 Mbaud, parity, 2 stop bits. |
| `usb-vbus-selftest/` | The F411's test: PA9 (VBUS) before USB, then enumeration with VBUS sensing on and off. |
| `usb-cdc-loopback/` | USB CDC-ACM serial port (VID:PID 1209:0001) that echoes everything back. |

Each self-test lights D1 if it passes and flashes it fast if not; the
details are in its `results` variables (`make results`). All run the
core at 168 MHz from the 8 MHz crystal (`board_clock_setup()`: APB1
42 MHz, APB2 84 MHz, USB 48 MHz).

## Test harness

![Test harness: host PC, ST-LINK on the SWD header, USB-C, the PA9 jumper and the jumper wires](docs/test-harness.svg)

References: WeAct's
[STM32F4_64Pin_CoreBoard repository](https://github.com/WeActStudio/WeActStudio.STM32F4_64Pin_CoreBoard)
(schematic `Hardware/WeAct-STM32F4_64PIN-CoreBoard_V11 SchDoc.pdf`), and
ST's STM32F405xx/407xx datasheet (DS8626) and reference manual (RM0090).

Board facts (schematic V1.1): LED D1 on PB2, lit when high (PB2 is also
BOOT1, 10 kΩ to GND); KEY on PC13, high when pressed, no pull-down on the
board; 8 MHz HSE crystal and 32.768 kHz LSE crystal; BOOT0 button; USB-C
on PA11/PA12 with VBUS not wired to PA9; microSD socket on SDIO
(PC8–PC12, PD2).

Wiring:

- **ST-LINK** to the SWD header (P5): SWDIO, SWCLK and GND.
- **USB-C** to the host: power, and the USB tests.
- **PA9 to VCC** (VBUS after diode D4, about 4.7 V; PA9 is 5 V tolerant),
  for the USB tests and `harness-selftest`.
- Leave free: PA0, PA2, PA4, PA8, PB6, PB12, PC6, PC10, PC12 (outputs and
  CAN RX of the tests). PC10 and PC12 also go to the microSD socket: leave
  it empty.

Jumper wires (all optional; each test detects its own wires and skips the
part that needs them), the Nucleo's:

| Wire | Signal | Used by |
|---|---|---|
| PB8–PB10 | I2C SCL (I2C1 ↔ I2C2) | `i2c-selftest` part 2 (PB8 is also CAN1_RX, pulled up, in `can-selftest`) |
| PB9–PB11 | I2C SDA | `i2c-selftest` part 2 |
| PB13–PA5 | SPI SCK (SPI2 ↔ SPI1) | `spi-selftest`, `adc-selftest` (wired part) |
| PA6–PC2 | SPI MISO | `spi-selftest`, `adc-selftest` (wired part) |
| PB15–PA7 | SPI MOSI | `spi-selftest`, `adc-selftest` (wired part) |

Pins moved from the Nucleo (the 64-pin package has no ports D-G beyond
PD2): CAN1_RX PD0 → PB8 (AF9), USART6_TX PG14 → PC6 (AF8).

## Status

All with no wires and no PA9 jumper (first run, 2026-12-19):

- **Pass:** `crc` (8 checks), `adc` (VDDA 3.30 V, 37.5 °C, VBAT 3.29 V),
  `can` (12 checks), `dma`, `timer`, `usart` (16 cases, 6 U(S)ARTs),
  `rcc` (HSE presets within 40 ppm of the LSE, HSI 0.4% fast), `i2c` and
  `spi` (no-wire parts).
- **`dac`:** every hardware check passes; `OK_TRIGSEL` and `OK_BOTH_WAVE`
  fail, the two libopencm3 bugs found on the
  [Nucleo](../../stm32f446/st-nucleo-f446ze/README.md#findings).
- **`rtc`:** everything passes (LSE −48 ppm) except `OK_SHADOW`, the
  libopencm3 setter bug found on the Nucleo and the F411.
- **`usb-vbus-selftest`:** USB enumerates with VBUS sensing off (325 ms;
  OTG core ID 0x1200), and correctly not with it on while PA9 floats:
  `usb_ok = 1`, `pass = 0` until the PA9 jumper is fitted.
  `usb-cdc-loopback` likewise waits for the jumper.
- **`harness-selftest`:** all five wires OPEN and no shorts, as expected
  with nothing fitted.
- Still to run: the wired parts (`i2c`, `spi`, `adc`) and the USB tests
  with the PA9 jumper.

## Findings

- `rcc_clock_setup_pll()` with a 180 MHz preset (`rcc_hse_8mhz_3v3[]`,
  `rcc_hsi_configs[]`) hangs on the F405: the fork's over-drive support
  turns over-drive on above 168 MHz and waits for PWR_CSR ODRDY, which
  the F40x doesn't have. 180 MHz is out of spec for the F405 anyway, but
  the library could refuse rather than hang.
- Porting note, not a bug: the temperature sensor is channel 16 on the
  F40x (libopencm3's `ADC_CHANNEL_TEMP_F40`) but 18 on the F446
  (`ADC_CHANNEL_TEMP_F42`, shared with VBAT), and VBAT is divided by 2 on
  the F40x, by 4 on the F446; `adc-selftest` uses the F40x values.
