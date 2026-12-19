# STM32H503: weact-stm32h503-coreboard

Hardware-in-the-loop tests of the libopencm3 STM32H5 support on a WeAct
Studio STM32H503CB core board V1.0 (`BOARD = weact-stm32h503-coreboard` in
[`board.mk`](board.mk)). Part of
[libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PC13). Each press of KEY (PA0) steps the rate slow → medium → fast; holding KEY keeps the LED on. |
| `adc-selftest/` | Tests ADC1 with no wiring: ADC clock from each source (async HCLK, SYSCLK, PLL2 R, HSE, HSI, CSI; sync HCLK/4) from the conversion rate, calibration, VDDA from VREFINT, temperature, VBAT and VDDCORE against the factory calibration, resolution, left alignment, a channel sequence, oversampling, and TIM6-triggered conversions. With the SPI self-test wires it also reads PA5/PA6/PA7 driven from PB13/PB14/PB15, and PA6-PA7 differentially. |
| `harness-selftest/` | Checks the test harness before the self-tests: the five jumper wires. Drives each wire end high and low against both pulls; the other end must follow, and no other harness pin or pin to leave free may (a short or a misplaced wire). `report` says it in words, e.g. `PA5-PB13 ok; ... PASS`, or `OPEN`/`WEAK`/`SHORT` with the pins. Runs on the reset clock. |
| `usart-selftest/` | Tests USART1-3 and LPUART1 with no wiring (single-wire half-duplex, so each byte echoes back): every byte value, baud rate timed with the cycle counter, parity, 2 stop bits, FIFO mode, and each kernel clock source. |
| `crc-selftest/` | Tests the programmable CRC unit with no wiring (libopencm3's H5 CRC support, added for this repo: `stm32/crc.h` with the `crc_v2` calls). The fixed-unit checks of the F1/F4 boards (reset value, vectors, chaining, `crc_calculate_block()`, random buffers, reset part-way, IDR, now 32 bits, speed), then the `crc_v2` setters against the registers, the reset defaults, `crc_set_initial()`, and standard CRCs of "123456789" against their published check values: CRC-32/MPEG-2 and CRC-32 (zlib) at 32 bits, CRC-16/CCITT-FALSE and CRC-16/ARC, CRC-8/SMBUS and CRC-7/MMC, fed a byte at a time, plus 16-bit writes against bytes. |
| `dac-selftest/` | Tests DAC1 with no wiring, measuring its outputs (PA4, PA5) with ADC1 on the same pins: buffered and unbuffered levels on both channels, 12/8-bit and dual data formats, software trigger, TIM6/TIM7 triggers driving triangle generation (which checks the H5 trigger numbering), and noise generation. |
| `dma-selftest/` | Tests GPDMA1/GPDMA2 with no wiring: memory-to-memory copies on all 16 channels with TC/HT flags, data width conversion, TC interrupts, the TIM3_UP request (number 81, above the old 6-bit mask) pacing writes to TIM3, ADC1 to memory, triggers (channel-to-channel and TIM2 TRGO), stopping a running channel, a linked list, and a source stride on 2D channel 7. |
| `i2c-selftest/` | Tests I2C1 (PB6 SCL, PB7 SDA) as master: with no wiring, addresses an absent device at 100 and 400 kHz from HSI, CSI and PLL2 R, checking the NACK and STOP and timing SCL. With two wires, PB6-PB3 and PB7-PB4, also writes to I2C2 as an interrupt-driven slave at 0x3C and reads back through a register index with a repeated start. |
| `i3c-selftest/` | Tests I3C1 as controller (PB6 SCL, PB7 SDA): with no wiring, ENTDAA, private writes with and without the arbitrable header, and a legacy I2C write find nobody and fail with the expected errors. With the I2C self-test's two wires, PB6-PB3 and PB7-PB4, I3C2 is an interrupt-driven target: dynamic address assignment (ENTDAA), GETPID/GETBCR/GETDCR, 20-byte private writes and reads at 1, 4 and 8 MHz, reads ended early by either side, an IBI with payload, RSTDAA, ENEC and a hot-join followed by a new ENTDAA; then I2C2 as a slave on the same pins for legacy I2C write and read. |
| `rtc-selftest/` | Tests the RTC with no wiring, on the board's 32.768 kHz LSE crystal, in two phases around a system reset: the calendar and the 32 backup registers survive the reset; LSE accuracy against the HSE crystal; year-end, 30-day month and leap/non-leap February rollovers; 12-hour format; the single-field calendar setters; wakeup timer and alarm A/B interrupts; LSI and HSE/50 clock sources. |
| `lptim-selftest/` | Tests LPTIM1/LPTIM2 with no wiring: count rates on PCLK, LSE, LSI and per_ck against the kernel clock frequency the library reports; ARR-match and repetition-counter update interrupts; 10 kHz PWM from LPTIM2 channel 1 (on PA4, both polarities) counted edge-for-edge by LPTIM1 through its internal input; input capture of LSE, LSI, HSE/8 and both edges of MCO1; single mode started by a GPDMA transfer-complete trigger; COUNTRST. LPTIM2's HSI/1024, CSI/128 and HSI/8 capture inputs are recorded only: they give no edges on this part. |
| `spi-selftest/` | Tests SPI1-3 with no wiring: SCK rate from each kernel clock source (PLL1 Q, PLL2 P, per_ck from HSI/CSI/HSE) timed with the cycle counter, that each 8/16-bit library call sends exactly one frame, and the receive path with MISO pulled up and down. With three wires, PA5-PB13, PA6-PB14 and PA7-PB15, SPI1 also exchanges frames with SPI2 as slave in all four modes, 4/8/12/16/32-bit frames, MSB and LSB first, and with a fixed transfer size. |
| `timer-selftest/` | Tests TIM1/2/3/6/7 with no wiring: count rate against the cycle counter under five APB prescaler/TIMPRE settings, prescaler, TIM2's 32-bit counter, 1 kHz update interrupts, and 10 kHz 30% PWM on channel 1 measured by channel 2 capturing both edges of the same pin. Uses PA8, PA5 and PA6. |
| `usb-cdc-loopback/` | USB CDC-ACM serial port (VID:PID 1209:0001, pid.codes test ID) that echoes everything back. LED on when configured, blinks off on traffic. |

Each self-test lights the LED if it passes and flashes it fast if not; the
details are in its `results` variables (see [Results](#results)). All run
the core at 250 MHz from the 8 MHz crystal (`rcc_hse_8mhz_250mhz`).
USB runs from HSI48, trimmed to the host's start-of-frame by the CRS.

## Test harness

![Test harness: host PC, ST-LINK/V2 on the SWD header, USB-C, and the jumper wires](docs/test-harness.svg)

References:

- Board (schematic, outline): WeAct Studio's
  [STM32H503CoreBoard repository](https://github.com/WeActStudio/WeActStudio.STM32H503CoreBoard).
- Chip: ST's [STM32H503CB datasheet (DS14053)](https://www.st.com/resource/en/datasheet/stm32h503cb.pdf)
  and [STM32H503 reference manual (RM0492)](https://www.st.com/resource/en/reference_manual/rm0492-stm32h503-line-armbased-32bit-mcus-stmicroelectronics.pdf).

Wiring:

- **ST-LINK/V2** to the board's 4-pin SWD header: SWDIO to DIO (PA13),
  SWCLK to SCK (PA14), and GND. No NRST or 3.3V wire: the board is
  powered from USB-C.
- **USB-C** to the host powers the board and carries `usb-cdc-loopback`.
- Leave free during the tests: PA2, PA3, PA4, PA8, PA9 and PB10. The
  W25Qxx flash footprint (U3, PA4–PA7) must be unfitted, as SPI1's pins
  carry jumpers.

Jumper wires (all optional; each test detects its own wires and skips
the part that needs them):

| Wire | Signal | Used by |
|---|---|---|
| PB6–PB3 | I2C/I3C SCL (I2C1/I3C1 ↔ I2C2/I3C2) | `i2c-selftest` part 2, `i3c-selftest` target part |
| PB7–PB4 | I2C/I3C SDA | `i2c-selftest` part 2, `i3c-selftest` target part |
| PA5–PB13 | SPI SCK (SPI1 ↔ SPI2) | `spi-selftest`, `adc-selftest` (wired part) |
| PA6–PB14 | SPI MISO | `spi-selftest`, `adc-selftest` (wired part, differential) |
| PA7–PB15 | SPI MOSI | `spi-selftest`, `adc-selftest` (wired part, differential) |

To check the harness, run `make -C harness-selftest flash results` after fitting the wires: `report` ends in `PASS` when every wire is there and nothing is shorted, and names any wire that is open, weak or on the wrong pin.

## Build

From this directory, after `git submodule update --init` at the top:

```sh
make -C blink                 # builds libopencm3 (stm32/h5) the first time
make -C usb-cdc-loopback
```

Needs `arm-none-eabi-gcc` and Python 3. The linker script is generated by
libopencm3 for `DEVICE=stm32h503cbt6` (override `DEVICE=` for other H5 parts).

## Flash

```sh
make -C blink flash
```

`../tools/flash.sh` programs the `.bin` with OpenOCD 0.12 and an ST-Link.
OpenOCD 0.12 has no STM32H5 support, so:

- `../tools/stm32h503.cfg` uses the ST-Link in DAP mode (`stlink-dap`) and puts
  the target on access port 1, where the H5's Cortex-M33 sits (HLA mode only
  reaches AP0 and fails with "init mode failed").
- `../tools/h5flash.tcl` erases and programs the flash through the flash
  controller registers, then verifies.
- The SWD clock defaults to 25 kHz, which is what worked on the bench
  wiring; set `SWD_KHZ=1000 make flash` with short leads.

If the board's existing firmware puts the chip into a low-power mode, the
debugger can't attach: hold BOOT0, press reset, flash, then reset.

## Results

```sh
make -C adc-selftest results
```

attaches gdb through OpenOCD, prints the test's result variables and
detaches, leaving the test running.

## Testing the loopback

Open `/dev/ttyACM0` in any terminal (e.g. `screen /dev/ttyACM0`) and type.
Writes of every size come back unchanged; a full 64-byte packet is followed
by a zero-length packet so the host's read completes. Measured ~360 KiB/s.

## libopencm3 STM32H5 support

On the `stm32h5-dev` branch of the submodule (`cureton/libopencm3-h5-support`):

- `stm32/h5` family: memory map, IRQ table (134 vectors, all H5 parts),
  RCC (oscillators, PLL1-3, bus prescalers, `rcc_clock_setup_pll()` with
  250 MHz presets from HSI and an 8 MHz HSE), PWR (voltage scaling,
  backup domain, VDDUSB), FLASH (wait states, sector/bank erase,
  quad-word programming), GPIO, CRS, device signature.
- `st_usbfs_v3`: USB device driver for the DRD USB block (32-bit packet
  memory). Also the block in the G0B1, U535/U545 and C0, which could reuse it.
- `ld/devices.data` entries for STM32H503/523/533/562/563/573 and meson
  build support.
- CRC: `stm32/crc.h` for H5 (`h5/crc.h`), built from the existing
  `crc_common_all.c` and `crc_v2.c` (the programmable unit: polynomial,
  7/8/16/32-bit size, initial value, input/output bit reversal).
