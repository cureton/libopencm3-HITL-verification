# STM32F446: st-nucleo-f446ze

Hardware-in-the-loop tests of the libopencm3 STM32F4 support on an ST
NUCLEO-F446ZE (Nucleo-144, MB1137) with an STM32F446ZET6
(`BOARD = st-nucleo-f446ze` in [`board.mk`](board.mk)). The USB host
(OTG) test needs a different rig and is in
[`st-nucleo-f446ze-otg`](../st-nucleo-f446ze-otg/README.md). Part of
[libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `blink/` | Flashes LD1 (green, PB0). Each press of B1 USER (PC13) steps the rate slow → medium → fast; holding B1 keeps LD1 on. |
| `adc-selftest/` | Tests ADC1 with no wiring: ADC clock prescalers from the conversion rate, VDDA from VREFINT, temperature against TS_CAL1/TS_CAL2, VBAT/4, resolution, left alignment, a scan sequence, injected conversions with an offset, the analog watchdog, and TIM3 TRGO-triggered conversions. With the SPI self-test wires it also reads PA5/PA6/PA7 driven from PB13/PC2/PB15. |
| `can-selftest/` | Tests CAN1 and CAN2 in silent loopback (no transceiver): `can_init()` at 1 M/500 k/125 kbit/s with the bit rate measured from frame times, ID/mask and ID-list filters to both FIFOs, standard/extended IDs, RTR, DLC 0–8, filter match index, dropped IDs, the FIFO 0 interrupt, FIFO overrun, all mailboxes busy, and CAN2's own filter bank. |
| `crc-selftest/` | Tests the CRC unit with no wiring against a software model and constants worked out off-target: the reset value, single-word vectors (including "12345678" as CRC-32/MPEG-2), word-by-word chaining, `crc_calculate_block()`, 64 random buffers, a reset part-way through, the free data register (IDR, 8 bits) across a reset, and the speed against software. |
| `dac-selftest/` | Tests both DAC channels with no wiring, read back by ADC1 on the same pins (PA4/PA5): levels buffered and unbuffered, the 12-bit right/left and 8-bit data formats and the dual register, software trigger, triangle and noise generation, TIM6-triggered DMA from a ramp table in circular mode, DMA underrun and its interrupt; plus two library checks (below). |
| `dma-selftest/` | Tests DMA1/DMA2 with no wiring: memory-to-memory copies on all 8 DMA2 streams with TC/HT flags, 8- to 32-bit packing through the FIFO, FIFO bursts, TC interrupts on every vector, TIM3_UP (DMA1 stream 2 channel 5) pacing writes to TIM3, stopping a running stream, and ADC1 into a double buffer. |
| `harness-selftest/` | Checks the test harness before the self-tests: the five jumper wires and CN13's VBUS on PA9. Drives each wire end high and low against both pulls; the other end must follow, and no other harness pin or pin to leave free may (a short or a misplaced wire). `report` says it in words, e.g. `PA5-PB13 ok; ... PASS`, or `OPEN`/`WEAK`/`SHORT` with the pins. Runs on the reset clock. |
| `i2c-selftest/` | Tests I2C1 (PB8 SCL, PB9 SDA) as master: with no wiring, addresses an absent device at 100 and 400 kHz with several APB1 clocks, checking the NACK and STOP and timing SCL. With two wires, PB8–PB10 and PB9–PB11, also writes to I2C2 as an interrupt-driven slave at 0x3C and reads back through a register index with a repeated start. |
| `rcc-selftest/` | Runs every libopencm3 F4 clock preset for an 8 MHz HSE and for the HSI (84, 96, 168, 180 MHz) and measures the core clock against the LSE crystal; checks the 48 MHz clock (48 MHz up to 168 MHz; at 180 MHz it can only be 45) and that over-drive is on above 168 MHz and off below. |
| `rtc-selftest/` | Tests the RTC on the 32.768 kHz LSE crystal, in two phases around a system reset: the calendar and the 20 backup registers survive the reset; LSE accuracy; year-end, 30-day month and leap/non-leap February rollovers; 12-hour format; the single-field calendar setters; wakeup timer and alarm A/B interrupts; LSI and HSE/8 clock sources. |
| `spi-selftest/` | Tests SPI1-4 with no wiring: SCK rate for several prescalers on APB1 and APB2, that each library call sends exactly one frame, and the receive path with MISO pulled up and down. With three wires, PA5–PB13, PA6–PC2 and PA7–PB15, SPI1 also exchanges frames with SPI2 as slave in all four modes, 8/16-bit, MSB and LSB first, and with hardware CRC. |
| `timer-selftest/` | Tests all 14 timers (TIM1-14) with no wiring: count rate against the cycle counter under five APB prescaler/TIMPRE settings, prescaler, the 32-bit counters of TIM2 and TIM5, 1 kHz update interrupts on every timer (including the shared vectors), and 8 kHz 30% PWM on TIM1-5, 8, 9 and 12 measured by capturing both edges of the same pin. |
| `usart-selftest/` | Tests all six U(S)ARTs with no wiring (single-wire half-duplex, so each byte echoes back): every byte value, baud rate timed with the cycle counter, 8x/16x oversampling up to 10.5 Mbaud, parity and 2 stop bits. |
| `usb-vbus-selftest/` | Checks VBUS on PA9 (wired to CN13 here) before any USB, then USB enumeration with the OTG core's VBUS sensing on (VBDEN on this newer core) and with it overridden off. |
| `usb-cdc-loopback/` | USB CDC-ACM serial port (VID:PID 1209:0001) that echoes everything back, on CN13. |

Each self-test lights LD1 if it passes and flashes it fast if not; the
details are in its `results` variables (see [Results](#results)). All run
the core at 168 MHz from the ST-LINK's 8 MHz MCO in HSE bypass mode
(`board_clock_setup()` in [`board.h`](board.h):
`rcc_hse_8mhz_3v3[RCC_CLOCK_3V3_168MHZ]`, APB1 42 MHz, APB2 84 MHz, USB
48 MHz).

## Test harness

![Test harness: host PC on the ST-LINK USB (CN1) and the user USB (CN13), and the jumper wires on CN7/CN10](docs/test-harness.svg)

References:

- Board: ST's [NUCLEO-F446ZE](https://www.st.com/en/evaluation-tools/nucleo-f446ze.html)
  and its user manual
  [UM1974](https://www.st.com/resource/en/user_manual/um1974-stm32-nucleo144-boards-mb1137-stmicroelectronics.pdf)
  (pin assignments: Table 18).
- Chip: ST's [STM32F446xC/E datasheet](https://www.st.com/resource/en/datasheet/stm32f446re.pdf),
  [reference manual (RM0390)](https://www.st.com/resource/en/reference_manual/rm0390-stm32f446xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
  and [errata (ES0298)](https://www.st.com/resource/en/errata_sheet/es0298-stm32f446xcxe-device-errata-stmicroelectronics.pdf).

Wiring:

- **CN1** (the ST-LINK/V2-1's USB) to the host: power, flashing and
  `make results`. No separate debugger: the on-board ST-LINK does SWD and
  feeds the F446's HSE with its 8 MHz MCO.
- **CN13** (user USB, OTG FS) to the PC, plugged in after CN1 (UM1974:
  CN13 can't power the board), for `usb-vbus-selftest` and
  `usb-cdc-loopback`. The board wires VBUS to PA9 (SB127).
  `harness-selftest` checks VBUS there, and says so if it finds the OTG
  rig's adapter instead (ID, PA10, low).
- Default solder bridges. The F446ZE variant has no Ethernet PHY, so the
  RMII pins are free.
- Leave free during the tests: PA0, PA2, PA4, PA8, PB6, PB12, PC6,
  PC10, PC12, PD0 and PG14 (outputs and CAN RX pins of the tests; see the
  [pin map](#pin-map)). LD3 (PB14) lights during `timer-selftest`: it is
  TIM12's PWM pin.

Jumper wires (all optional; each test detects its own wires and skips
the part that needs them), all on the Zio headers CN7 and CN10. No
external I2C pull-ups: `i2c-selftest` turns on the internal ones at both
ends of each wire (one pair, ~40 kΩ, is too weak for 400 kHz with the
wires fitted).

| From | To | Pins | Signal | Used by |
|---|---|---|---|---|
| CN7-2 (D15) | CN10-32 (D36) | PB8–PB10 | I2C SCL (I2C1 ↔ I2C2) | `i2c-selftest` part 2 |
| CN7-3 (D17) | CN7-14 (D11) | PB15–PA7 | SPI MOSI (SPI2 ↔ SPI1) | `spi-selftest`, `adc-selftest` (wired part) |
| CN7-4 (D14) | CN10-34 (D35) | PB9–PB11 | I2C SDA (I2C1 ↔ I2C2) | `i2c-selftest` part 2 |
| CN7-5 (D18) | CN7-10 (D13) | PB13–PA5 | SPI SCK (SPI2 ↔ SPI1) | `spi-selftest`, `adc-selftest` (wired part) |
| CN7-12 (D12) | CN10-9 (A7) | PA6–PC2 | SPI MISO (SPI1 ↔ SPI2) | `spi-selftest`, `adc-selftest` (wired part) |

To check the harness, run `make -C harness-selftest flash results` after fitting the wires: `report` ends in `PASS` when every wire is there and nothing is shorted, and names any wire that is open, weak or on the wrong pin.

## Pin map

Every pin the tests use. Header positions are from UM1974 Table 18 (Zio:
CN7–CN10) and Table 21 (ST morpho: CN11/CN12); "Wire to" is a jumper from
the table above, "—" means leave the pin unconnected.

| Pin | Zio | Morpho | Board use | Test: function (AF) | Wire to |
|---|---|---|---|---|---|
| PA0 | CN10-29 | CN11-28 | — | `timer`: TIM5_CH1 PWM (AF2); `usart`: UART4_TX (AF8) | — |
| PA2 | — | CN12-35 | — | `timer`: TIM9_CH1 PWM (AF3); `usart`: USART2_TX (AF7) | — |
| PA4 | CN7-17 | CN11-32 | — | `dac`: DAC_OUT1, read back on ADC1 ch 4 | — |
| PA5 | CN7-10 | CN12-11 | — | `spi`: SPI1_SCK (AF5); `adc`: ADC1 ch 5; `dac`: DAC_OUT2, ADC1 ch 5; `timer`: TIM2_CH1 PWM (AF1) | PB13 |
| PA6 | CN7-12 | CN12-13 | — | `spi`: SPI1_MISO (AF5); `adc`: ADC1 ch 6; `timer`: TIM3_CH1 PWM (AF2) | PC2 |
| PA7 | CN7-14 | CN12-15 | — | `spi`: SPI1_MOSI (AF5); `adc`: ADC1 ch 7 | PB15 |
| PA8 | — | CN12-23 | — | `timer`: TIM1_CH1 PWM (AF1) | — |
| PA9 | — | CN12-21 | CN13 VBUS (SB127) | `usb-*`: VBUS sense, input only | — |
| PA10 | — | CN12-33 | CN13 ID (SB125) | `harness`: OTG adapter detect, input | — |
| PA11 | — | CN12-14 | CN13 D− | `usb-*`: OTG_FS_DM (AF10) | — |
| PA12 | — | CN12-12 | CN13 D+ | `usb-*`: OTG_FS_DP (AF10) | — |
| PB0 | CN10-31 | CN11-34 | LD1 green | all: pass/fail LED | — |
| PB6 | CN10-13 | CN12-17 | — | `usart`: USART1_TX (AF7) | — |
| PB8 | CN7-2 | CN12-3 | — | `i2c`: I2C1_SCL (AF4); `timer`: TIM4_CH3 PWM (AF2) | PB10 |
| PB9 | CN7-4 | CN12-5 | — | `i2c`: I2C1_SDA (AF4) | PB11 |
| PB10 | CN10-32 | CN12-25 | — | `i2c`: I2C2_SCL (AF4) | PB8 |
| PB11 | CN10-34 | CN12-18 | — | `i2c`: I2C2_SDA (AF4) | PB9 |
| PB12 | CN7-7 | CN12-16 | — | `can`: CAN2_RX (AF9), pull-up | — |
| PB13 | CN7-5 | CN12-30 | — | `spi`: SPI2_SCK (AF5); `adc`: drives PA5 | PA5 |
| PB14 | — | CN12-28 | LD3 red | `timer`: TIM12_CH1 PWM (AF9) | — |
| PB15 | CN7-3 | CN12-26 | — | `spi`: SPI2_MOSI (AF5); `adc`: drives PA7 | PA7 |
| PC2 | CN10-9 | CN11-35 | — | `spi`: SPI2_MISO (AF5); `adc`: drives PA6 | PA6 |
| PC6 | CN7-1 | CN12-4 | — | `timer`: TIM8_CH1 PWM (AF3) | — |
| PC10 | CN8-6 | CN11-1 | — | `usart`: USART3_TX (AF7) | — |
| PC12 | CN8-10 | CN11-3 | — | `usart`: UART5_TX (AF8) | — |
| PC13 | — | CN11-23 | B1 USER | `blink`: button | — |
| PC14, PC15 | — | CN11-25, CN11-27 | LSE crystal X2 | `rtc`, `rcc`: 32.768 kHz reference | — |
| PD0 | CN9-25 | CN11-57 | — | `can`: CAN1_RX (AF9), pull-up | — |
| PG14 | CN10-14 | CN12-61 | — | `usart`: USART6_TX (AF8) | — |
| PH0 | — | CN11-29 | ST-LINK 8 MHz MCO | all: HSE bypass clock | — |

`harness-selftest` drives every pin with a "Wire to" entry, reads PA9
(never driving it), and senses the pins marked "—" that tests drive.
Not used by the tests: PA13/PA14 (SWD), PB3 (SWO), PD8/PD9 (ST-LINK
virtual COM port), PB7 (LD2). The `can`,
`dma` and `rcc` tests need no other pins; CAN runs in silent loopback, so
CAN1_TX/CAN2_TX are not mapped.

## Build

From this directory, after `git submodule update --init` at the top:

```sh
make -C blink                 # builds libopencm3 (stm32/f4) the first time
make -C can-selftest
```

Needs `arm-none-eabi-gcc` and Python 3. The linker script is generated by
libopencm3 for `DEVICE=stm32f446zet6`.

## Flash

```sh
make -C blink flash
```

`../tools/flash.sh` programs the `.bin` with OpenOCD 0.12 through the
on-board ST-LINK/V2-1 (stock `stm32f4x` target, HLA mode). The SWD clock
defaults to 1000 kHz; set `SWD_KHZ=` to change it (`../tools/stm32f446.cfg`
keeps it through resets).

## Results

```sh
make -C rtc-selftest results
```

attaches gdb through OpenOCD, prints the test's result variables and
detaches, leaving the test running. `rtc-selftest` takes about 40 s.

Expected on this board, with or without the jumpers: `adc`, `can`,
`crc`, `dma`, `i2c`, `spi` and `usart` pass (`crc`: the unit takes 10.1
core cycles a word at 168 MHz, software 232), and so do `usb-vbus`
(configured in about 391 ms, VBUS sensing on and off),
`usb-cdc-loopback` (64 KiB echoed intact, about 368 KiB/s each way) and
`rcc` (over-drive on at 180 MHz only), with the fixes below. `dac`, `rtc`
and `timer` fail only on the findings below. Rerun on 2026-12-10, after
`usb-core-fixes` and the build changes: the same, with every harness
wire found and `usb-cdc-loopback` at 434 KiB/s each way.

## Findings

In the libopencm3 STM32F4 support, left unfixed in the library (the tests
work around them where an application would have to):

- `rcc_clock_setup_pll()` doesn't set HSE bypass; for the ST-LINK's MCO,
  call `rcc_osc_bypass_enable(RCC_HSE)` first (`board_clock_setup()`).
- `rcc_get_timer_clk_freq()` ignores RCC_DCKCFGR TIMPRE (as on the F411):
  `timer-selftest`'s two TIMPRE cases fail.
- The RTC date/time setters read-modify-write RTC_DR/RTC_TR and in init
  mode read stale shadow registers (as on the F411): `rtc-selftest`'s
  `OK_SHADOW` check fails.
- `dac_set_trigger_source()` only ORs TSEL in, so the trigger source can't
  be changed once set (software, then TIM6, leaves software).
  `dac_set_waveform_generation()` and `dac_set_waveform_characteristics()`
  with `DAC_CHANNEL_BOTH` clear nothing (`~a | ~b` of disjoint masks), so
  old settings stay. `dac-selftest`'s `OK_TRIGSEL` and `OK_BOTH_WAVE` fail.
- `can_init()`'s INAK waits are fixed loop counts, and it returns 1 if the
  controller hasn't left initialization mode by then (see CAN RX below).
- `rcc_set_ppre1()`/`rcc_set_ppre2()` don't update
  `rcc_apb1_frequency`/`rcc_apb2_frequency`; `i2c_transfer7()` waits
  forever on a NACK; no calls for USART half-duplex, RTC clock selection or
  backup domain reset (as on the F411).
- USB host register findings: see
  [`st-nucleo-f446ze-otg`](../st-nucleo-f446ze-otg/README.md#findings).

Chip and board behaviour the tests allow for:

- bxCAN leaves initialization mode only after 11 recessive bits on the
  CAN_RX *pin*, even in silent loopback: with no pin mapped to CAN_RX it
  reads dominant and stays in init. `can-selftest` maps CAN1_RX (PD0) and
  CAN2_RX (PB12) with pull-ups.
- A system reset straight after a write to an RTC backup register loses
  the write (the AHB-APB bridge posts it; a DSB doesn't help). Reading the
  register back first fixes it; `rtc-selftest` does.
- Switching a pin to AF mode while it is still push-pull (setting
  open-drain after) drives the I2C bus low for a moment when that
  peripheral is off. The other I2C master sees the glitch and locks BUSY
  (ES0298, I2C BUSY-flag erratum), so every START after it times out.
  `i2c-selftest` sets open-drain and the AF number before the mode.
- After an externally triggered ADC sequence stops, the last conversion
  can still finish and leave EOC set; read DR once before the next
  software-started conversion (`adc-selftest`).
- USART1_TX is not on PA15 on the F446 (it is on the F411); the test uses
  PB6.
- This part's HSI runs about 2% fast.

### Fixed in the fork

- **USB device mode didn't enumerate on the F446** (libopencm3 branch
  `dwc-rx-fifo-size`, merged into `stm32h5-dev`). The OTG drivers'
  receive FIFO was cut to 38 words upstream (`3be9f41d` in `usb_f107.c`
  from 128, `607931e8` in `usb_f207.c` from 512, March 2026), one under
  the reference manual's minimum: (5 + 8) + (64 / 4 + 1) + (2 × 4) + 1 =
  39. The F446's Synopsys 3.20a core (CID 0x2000) then NAKs the status
  stage of the first GET_DESCRIPTOR for good, and the host gives up; the
  F411's 2.81a core copes. Measured: 38 words fails, 39 works. The fix
  puts back 128 and 512 words. Now `usb-vbus-selftest` and
  `usb-cdc-loopback` pass here, on the
  [WeAct F446 board](../weact-stm32f446-coreboard/README.md) and on the
  [F411](../../stm32f411/weact-stm32f411-blackpill/README.md). The HS
  driver isn't tested: no board here has the OTG HS port wired.
- **No over-drive at 180 MHz** (libopencm3 branch `f4-overdrive`, merged
  into `stm32h5-dev`). The F446 (and F42x, F43x, F469, F479) needs
  over-drive above 168 MHz, and nothing turned it on; the F4 `pwr.h` had
  no definitions for it. The fix adds `PWR_CR_ODEN`/`ODSWEN`,
  `PWR_CSR_ODRDY`/`ODSWRDY`, `pwr_enable_overdrive()` and
  `pwr_disable_overdrive()`; `rcc_clock_setup_pll()` turns over-drive on
  for settings above 168 MHz (after the PLL locks, before switching to it)
  and off again for slower ones. The 180 MHz presets' 45 MHz 48 MHz-clock
  (PLLQ = 8) is not a bug: their 360 MHz VCO can't give 48 MHz
  (360 / 48 = 7.5), and 45 MHz keeps SDIO and RNG within their limit.
  `rcc.h` now says so (for USB, use the 168 MHz preset), and
  `rcc-selftest` checks for it. With the fix, `rcc-selftest` passes:
  all 8 presets right, over-drive on at 180 MHz and off below.
