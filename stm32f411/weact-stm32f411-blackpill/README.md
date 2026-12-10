# STM32F411: weact-stm32f411-blackpill

Hardware-in-the-loop tests of the libopencm3 STM32F4 support on a WeAct
Studio STM32F411CEU6 "Black Pill" (MiniF4) core board V3.1
(`BOARD = weact-stm32f411-blackpill` in [`board.mk`](board.mk)). Part of
[libopencm3-HITL-verification](../../README.md).

USB host tests run on a separate, modified board kept for that:
[`weact-stm32f411-blackpill-otg`](../weact-stm32f411-blackpill-otg/README.md).
That board also drives `usb-core` below, the USB device core test: there
this board is the DUT, on the host board's USB-C port.

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PC13, lit when low). Each press of KEY (PA0) steps the rate slow → medium → fast; holding KEY keeps the LED on. |
| `adc-selftest/` | Tests ADC1 with no wiring: ADC clock prescalers from the conversion rate, VDDA from VREFINT, temperature against TS_CAL1/TS_CAL2, VBAT/4, resolution, left alignment, a scan sequence, injected conversions with an offset, the analog watchdog, and TIM3 TRGO-triggered conversions. With the SPI self-test wires it also reads PA5/PA6/PA7 driven from PB13/PB14/PB15. |
| `crc-selftest/` | Tests the CRC unit with no wiring against a software model and constants worked out off-target: the reset value, single-word vectors (including "12345678" as CRC-32/MPEG-2), word-by-word chaining, `crc_calculate_block()`, 64 random buffers, a reset part-way through, the free data register (IDR, 8 bits) across a reset, and the speed against software. |
| `dma-selftest/` | Tests DMA1/DMA2 with no wiring: memory-to-memory copies on all 8 DMA2 streams with TC/HT flags, 8- to 32-bit packing through the FIFO, FIFO bursts, TC interrupts on every vector, TIM3_UP (DMA1 stream 2 channel 5) pacing writes to TIM3, stopping a running stream, and ADC1 into a double buffer. |
| `harness-selftest/` | Checks the test harness before the self-tests: the five jumper wires and the PA9–5V wire. Drives each wire end high and low against both pulls; the other end must follow, and no other harness pin or pin to leave free may (a short or a misplaced wire). `report` says it in words, e.g. `PA5-PB13 ok; ... PASS`, or `OPEN`/`WEAK`/`SHORT` with the pins. Runs on the reset clock. |
| `i2c-selftest/` | Tests I2C1 (PB8 SCL, PB9 SDA) as master: with no wiring, addresses an absent device at 100 and 400 kHz with several APB1 clocks, checking the NACK and STOP and timing SCL. With two wires, PB8–PB10 and PB9–PB3, also writes to I2C2 as an interrupt-driven slave at 0x3C and reads back through a register index with a repeated start. |
| `rtc-selftest/` | Tests the RTC on the 32.768 kHz LSE crystal, in two phases around a system reset: the calendar and the 20 backup registers survive the reset; LSE accuracy against the HSE crystal; year-end, 30-day month and leap/non-leap February rollovers; 12-hour format; the single-field calendar setters; wakeup timer and alarm A/B interrupts; LSI and HSE/25 clock sources. |
| `spi-selftest/` | Tests SPI1-5 with no wiring: SCK rate for several prescalers on APB1 and APB2, that each library call sends exactly one frame, and the receive path with MISO pulled up and down. With three wires, PA5–PB13, PA6–PB14 and PA7–PB15, SPI1 also exchanges frames with SPI2 as slave in all four modes, 8/16-bit, MSB and LSB first, and with hardware CRC (matching and mismatched polynomials). |
| `timer-selftest/` | Tests TIM1-5 and TIM9-11 with no wiring: count rate against the cycle counter under five APB prescaler/TIMPRE settings, prescaler, the 32-bit counters of TIM2 and TIM5, 1 kHz update interrupts on every timer, and 8 kHz 30% PWM measured by capturing both edges of the same pin. |
| `usart-selftest/` | Tests USART1, 2 and 6 with no wiring (single-wire half-duplex, so each byte echoes back): every byte value, baud rate timed with the cycle counter, 8x/16x oversampling up to 12 Mbaud, parity and 2 stop bits. USART6's TX is PA11 (USB D−), so its cases are skipped while the board is on a USB host. |
| `usb-vbus-selftest/` | Checks the USB VBUS requirement (below). First, before any USB, the PA9 wire on its own: read with the pull-down and the pull-up, it must be high both times (`pa9_state`: `PA9_HIGH`, `PA9_LOW` for a wire held low, `PA9_FLOATING` for no wire; `vbus_ok`). Then USB, judged against what PA9 showed (`usb_ok`): `usbd_init()` leaves VBUS sensing on, the B-session and enumeration follow PA9, and with sensing off the device enumerates anyway. LED on: pass; 1 Hz blink: USB fine but the VBUS wire isn't at +5 V; fast flash: USB fault. |
| `usb-cdc-loopback/` | USB CDC-ACM serial port (VID:PID 1209:0001, pid.codes test ID) that echoes everything back. LED on when configured, blinks off on traffic. Needs PA9 on +5 V: it checks PA9 first (`vbus_ok`) and, without it, gives a short flash once a second instead of the slow unconfigured blink. |
| `usb-core/` | The DUT side of the USB device core test, run by [`usb-host-core-reference-hardware`](../weact-stm32f411-blackpill-otg/README.md) on the USB host board: a vendor-class device (1209:0003) that uses the rest of libopencm3's USB device API ([`usb-core.h`](usb-core/usb-core.h)): an interface association and class-specific descriptor bytes (a 111-byte configuration descriptor), bulk loopback, an interface whose alternate setting 1 has interrupt IN and isochronous IN and OUT endpoints, vendor requests (IN and OUT data of any length, a reply longer than `wLength`, counters, `usbd_ep_nak_set()` and `usbd_ep_stall_set()` on request), a BOS descriptor with a Microsoft OS 2.0 descriptor set (WinUSB), an extra string, and the reset, suspend, resume and SOF callbacks, all counted. Its serial number is the image's CRC-32. Also built for the [WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md). Wired as the [reference device](../../reference-hw/weact-stm32f411-blackpill/README.md#wiring) is: USB-C to the host board, SWD to its own probe, no PA9 wire. |

Each self-test lights the LED if it passes and flashes it fast if not; the
details are in its `results` variables (see [Results](#results)). All run
the core at 96 MHz from the 25 MHz crystal
(`rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]`: APB1 48 MHz, APB2 96 MHz, USB
48 MHz).

## Test harness

![Test harness: host PC, ST-LINK/V2 on the SWD header, USB-C, and the jumper wires](docs/test-harness.svg)

References:

- Board (schematic, pinout): WeAct Studio's
  [MiniSTM32F4x1 repository](https://github.com/WeActStudio/WeActStudio.MiniSTM32F4x1).
- Chip: ST's [STM32F411xC/E datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf),
  [reference manual (RM0383)](https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
  and [errata (ES0287)](https://www.st.com/resource/en/errata_sheet/es0287-stm32f411xc-and-stm32f411xe-device-errata-stmicroelectronics.pdf).

Wiring:

- **ST-LINK/V2** to the board's 4-pin SWD header: SWDIO to DIO (PA13),
  SWCLK to SCK (PA14), and GND. No NRST or 3.3V wire: the board is
  powered from USB-C.
- **USB-C** to the host powers the board and carries the USB tests.
- **PA9 to +5 V** (the 5V pin). The board doesn't connect VBUS to PA9
  (OTG_FS_VBUS, 5 V tolerant), and libopencm3's OTG FS driver turns VBUS
  sensing on (GCCFG VBUSBSEN; the F411's core has no VBDEN bit), so without
  it the core never connects D+ and the device never enumerates.
  `usb-vbus-selftest` checks this. Because of it, no test drives PA9.
- Leave free during the tests: PA0 (KEY: don't press it during
  `timer-selftest`), PA2, PA4, PA8 and PA15. The W25Qxx flash footprint
  (PA4–PA7) must be unfitted, as SPI1's pins carry jumpers.

Jumper wires (all optional; each test detects its own wires and skips
the part that needs them):

| Wire | Signal | Used by |
|---|---|---|
| PB8–PB10 | I2C SCL (I2C1 ↔ I2C2) | `i2c-selftest` part 2 |
| PB9–PB3 | I2C SDA (I2C1 ↔ I2C2) | `i2c-selftest` part 2 |
| PA5–PB13 | SPI SCK (SPI1 ↔ SPI2) | `spi-selftest`, `adc-selftest` (wired part) |
| PA6–PB14 | SPI MISO | `spi-selftest`, `adc-selftest` (wired part) |
| PA7–PB15 | SPI MOSI | `spi-selftest`, `adc-selftest` (wired part) |
| PA9–5V | USB VBUS sense | `usb-vbus-selftest`, `usb-cdc-loopback` |

To check the harness, run `make -C harness-selftest flash results` after fitting the wires: `report` ends in `PASS` when every wire is there and nothing is shorted, and names any wire that is open, weak or on the wrong pin.

## Build

From this directory, after `git submodule update --init` at the top:

```sh
make -C blink                 # builds libopencm3 (stm32/f4) the first time
make -C usb-cdc-loopback
```

Needs `arm-none-eabi-gcc` and Python 3. The linker script is generated by
libopencm3 for `DEVICE=stm32f411ceu6`.

## Flash

```sh
make -C blink flash
```

`../tools/flash.sh` programs the `.bin` with OpenOCD 0.12 (its stock
`stm32f4x` target, ST-Link in HLA mode). The SWD clock defaults to
1000 kHz; set `SWD_KHZ=` to change it (`../tools/stm32f411.cfg` keeps it
through resets, where the stock config would raise it to 2-8 MHz).

A board with WeAct's factory firmware may not let the debugger attach:
hold BOOT0, tap NRST, release BOOT0, then flash.

## Results

```sh
make -C rtc-selftest results
```

attaches gdb through OpenOCD, prints the test's result variables and
detaches, leaving the test running. `rtc-selftest` takes about 40 s.

USB after the OTG receive FIFO fix (libopencm3 fork, `dwc-rx-fifo-size`:
38 back to 128 words, needed by the F446's newer core; see the
[Nucleo-F446ZE findings](../../stm32f446/st-nucleo-f446ze/README.md#fixed-in-the-fork)):
re-run here with no change. `usb-vbus-selftest` passes (configured in
about 391 ms, VBUS sensing on and off); `usb-cdc-loopback` echoes 64 KiB
of random data intact at about 364 KiB/s each way.

Rerun on 2026-12-10, after `usb-core-fixes` and the build changes: the
harness passes; `crc`, `dma`, `spi`, `usart` (USART6 skipped on USB),
`usb-vbus` pass, `usb-cdc-loopback` echoes 64 KiB intact (408 KiB/s);
`rtc` and `timer` fail only on the findings below. `i2c` and `adc` failed
until two test bugs, below, were fixed; both now pass.

## Findings in the libopencm3 STM32F4 support

Found by these tests, left unfixed in the library (the tests work around
them where an application would have to):

- `rcc_get_timer_clk_freq()` ignores RCC_DCKCFGR TIMPRE: with TIMPRE set,
  the timers run at 4× PCLK when the APB prescaler is /4 or more, but the
  library reports 2×. `timer-selftest`'s two TIMPRE cases fail on this.
- The RTC date/time setters (`rtc_calendar_set_date()`,
  `rtc_time_set_time()` and the single-field ones) read-modify-write
  RTC_DR/RTC_TR. In init mode the reads return the shadow registers, which
  don't follow the writes, so only the last field written sticks.
  `rtc-selftest` sets BYPSHAD around init mode, which makes them work, and
  its `OK_SHADOW` check (the setters without BYPSHAD) fails on this.
- `rcc_set_ppre1()`/`rcc_set_ppre2()` don't update
  `rcc_apb1_frequency`/`rcc_apb2_frequency`.
- `i2c_transfer7()` waits forever on a NACK (no timeouts).
- No calls for USART half-duplex (CR3 HDSEL), RTC clock selection, backup
  domain reset, or RTC alarm setup on the F4; the tests write the registers.

Chip behaviour the tests allow for (found in the 2026-12-10 rerun; both
latent before, and seen on the F446 first):

- The I2C cell locks BUSY on a bus transition it sees while its pins are
  being switched to AF (the I2C "BUSY flag" erratum): every START then
  times out. `gpio_mode_setup()` writes the mode before the pulls, so a
  pin can be AF while still floating. `i2c-selftest` turns the pull-ups
  on with the pins as inputs, lets the wires settle (100 µs), then sets
  open-drain, the AF number and the mode.
- After an externally triggered ADC sequence stops, the last conversion
  can still finish and leave EOC set; the next software-started
  conversion then returns it. `adc-selftest` reads DR once first.
