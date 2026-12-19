# libopencm3-HITL-verification

A hardware-in-the-loop (HITL) verification framework for
[libopencm3](https://github.com/libopencm3/libopencm3). Each self-test runs
on a real microcontroller board, exercises one peripheral driver against the
hardware, and leaves its results in RAM for the host to read back over SWD.
A few jumper wires let peripherals talk to each other on the same chip; each
test detects its own wires and skips that part without them. A test lights
the board LED steadily when everything passes and flashes it quickly when
anything fails.

## Targets

One directory per processor, with one directory per board under it, named
after `BOARD` in that board's `board.mk`: these hold what is **under
test**. A board directory is one setup of board, harness and attached
hardware that all its tests share; a suffix says what a board is set up
for (`-otg`: modified or wired as a USB host), and a stock board has
none. Test equipment that happens to run on a spare board is kept apart,
in [`reference-hw/`](reference-hw/README.md); code the tests share is
in `app-test-lib/`, and drivers libopencm3 doesn't have yet (the USB
host) are in [`oot-drivers/`](oot-drivers/README.md).

### Regression (standard harness)

The board, its debugger, a few jumper wires and, for the USB device
tests, a cable to the PC.

| Processor | Board | Tests |
|---|---|---|
| STM32F103 | [`stm32f103/weact-stm32f103-bluepill-plus`](stm32f103/weact-stm32f103-bluepill-plus/README.md) | RCC/USB, ADC, CRC, DMA, I2C, RTC, SPI, timers, USART |
| STM32F405 | [`stm32f405/weact-stm32f405-coreboard`](stm32f405/weact-stm32f405-coreboard/README.md) | The Nucleo F446's tests on the original F40x silicon: RCC (crystal), ADC, CAN, CRC, DAC, DMA, I2C, RTC, SPI, timers, USART (all six), USB device (incl. VBUS sensing, older OTG core); wired parts and USB with the PA9 jumper still to run |
| STM32F411 | [`stm32f411/weact-stm32f411-blackpill`](stm32f411/weact-stm32f411-blackpill/README.md) | RCC/USB (incl. VBUS sensing), ADC, CRC, DMA, I2C, RTC, SPI, timers, USART; the USB device core as the DUT for the USB host board (below) |
| STM32F446 | [`stm32f446/st-nucleo-f446ze`](stm32f446/st-nucleo-f446ze/README.md) | RCC (all F4 presets), USB device (incl. VBUS sensing), ADC, CAN, CRC, DAC, DMA, I2C, RTC, SPI, timers (TIM1-14), USART (all six) |
| STM32F446 | [`stm32f446/weact-stm32f446-coreboard`](stm32f446/weact-stm32f446-coreboard/README.md) | RCC with a real HSE crystal, USB device (incl. VBUS sensing), and the USB device core as the DUT for the F411 USB host board (the newer OTG core): a second F446 board |
| STM32G030 | [`stm32g030/weact-stm32g030-coreboard`](stm32g030/weact-stm32g030-coreboard/README.md) | ADC, CRC (programmable), DMA/DMAMUX, timers (TIM1/3/14/16/17), USART; SPI, I2C and the harness check to come (wires not fitted yet) |
| STM32H503 | [`stm32h503/weact-stm32h503-coreboard`](stm32h503/weact-stm32h503-coreboard/README.md) | RCC/USB, ADC, CRC (programmable), DAC, DMA, I2C, I3C, LPTIM, RTC, SPI, timers, USART |

#### Gaps: what isn't tested, and what libopencm3 doesn't support

Each chip's peripherals (from its reference manual) against the tests
above and the libopencm3 this repo builds (the `stm32h5-dev` branch of
the [fork](https://github.com/cureton/libopencm3-h5-support)). "Register definitions
only" means libopencm3 has a header with the registers but no driver
functions: an application can program the peripheral, but nothing in the
library is there to test.

| Processor | Has a libopencm3 driver, not tested | Not supported by libopencm3 |
|---|---|---|
| STM32F103 (C8) | ADC2, CAN, IWDG, EXTI on GPIO pins (only the RTC alarm line is tested), flash erase/program, PWR low-power modes | WWDG (register definitions only) |
| STM32F405 | ADC2, ADC3 (and dual/triple modes), I2C3, USB OTG HS (no connector), SDIO (microSD socket fitted but no test), IWDG, EXTI on GPIO pins, flash erase/program, PWR low-power modes | I2S (on SPI2/3) and WWDG (register definitions only); USB host mode |
| STM32F411 | I2C3, IWDG, EXTI on GPIO pins, flash erase/program, PWR low-power modes | SDIO, I2S (on SPI1-5) and WWDG (register definitions only); USB host mode (the host tests use this repo's [`oot-drivers/dwc-host`](oot-drivers/README.md)) |
| STM32F446 | ADC2, ADC3 (and dual/triple ADC modes), I2C3, USB OTG HS, QUADSPI, FMC, DCMI, IWDG, EXTI on GPIO pins, flash erase/program, PWR low-power modes (over-drive is tested) | SAI1/2, FMPI2C1 (base address only), SPDIFRX, HDMI-CEC (libopencm3's CEC is F0 only); SDIO, I2S (on SPI1-3) and WWDG (register definitions only); USB host mode |
| STM32G030 (F6) | SPI1/2 and I2C1/2 (tests waiting for wires), IWDG, EXTI, flash erase/program, PWR low-power modes; ADC oversampling and external triggers (no calls: tested by register) | RTC (no G0 driver), I2S1 (on SPI1), WWDG; `rcc_get_adc_clk_freq()`; `rcc_get_timer_clk_freq()` ignores the TIM16/17 SYSCLK erratum |
| STM32H503 | flash erase/program (checked by hand while porting, no self-test), PWR low-power modes | **No H5 support upstream at all**: everything here is in the fork. Not in the fork either: EXTI, IWDG, FDCAN1, RNG, HASH, COMP, OPAMP, DTS (temperature sensor), SBS, I2S (on SPI1-3), TAMP beyond its backup registers; WWDG (register definitions only); ICACHE (declared, but not built for H5); USB host mode |

GPIO, RCC, CRC and DMA are covered on every processor. Peripherals the
boards can't reach are listed anyway: the Nucleo-F446ZE wires only OTG FS
to a connector, and none of the boards has external memory for FMC or
QUADSPI.

### USB host (separate setup)

The OTG FS core as a USB host: an OTG adapter on the board's USB port, a
VBUS supply, and a USB device on the other end, each with its own debug
probe. No PC on that port. The device is one of:

- a shop USB stick;
- the **reference mass-storage device**
  ([`reference-hw`](reference-hw/README.md)): libopencm3 firmware with a
  disk generated the same way every run, so nothing is preloaded and
  every byte is checked;
- a **DUT** running `usb-core` (an F411 Black Pill or the WeAct F446),
  when the host board drives the USB device core test.

| Processor | Board | Setup | Tests |
|---|---|---|---|
| STM32F411 | [`stm32f411/weact-stm32f411-blackpill-otg`](stm32f411/weact-stm32f411-blackpill-otg/README.md) | A Black Pill **modified** for host use only (VBUS from the 5V rail), kept separate | USB host: mass storage (stick, reference device); through the reference device, libopencm3's MSC device class, incl. error handling and write protection; driving a DUT, libopencm3's USB device core (control transfers, halt/NAK, alternate settings, interrupt and isochronous, BOS/Microsoft OS 2.0, callbacks) |
| STM32F446 | [`stm32f446/st-nucleo-f446ze-otg`](stm32f446/st-nucleo-f446ze-otg/README.md) | The regression NUCLEO-F446ZE, CN13 switched to an OTG adapter (on-board VBUS switch) | USB host: mass storage (stick) |

## libopencm3 fixes

The submodule is the `stm32h5-dev` branch of `cureton/libopencm3-h5-support`: the
STM32H5 port (see the
[H503 README](stm32h503/weact-stm32h503-coreboard/README.md#libopencm3-stm32h5-support))
plus fixes for bugs these tests found. Each fix is also on its own
branch off upstream `master` (`3f5ef9cc`; the G0 fixes off `a3977e14`), merged into `stm32h5-dev`.

| Branch | Fix | Tested on |
|---|---|---|
| `dwc-rx-fifo-size` | OTG FS/HS device drivers: receive FIFO back to 128/512 words; 38 (upstream since March 2026) is under the minimum, and the F446's 3.20a core never enumerates ([details](stm32f446/st-nucleo-f446ze/README.md#fixed-in-the-fork)) | NUCLEO-F446ZE, WeAct F446, F411 (HS driver untested) |
| `f4-overdrive` | F4 `rcc_clock_setup_pll()` turns over-drive on above 168 MHz (new `pwr_enable_overdrive()`/`pwr_disable_overdrive()`); `rcc.h` documents the 180 MHz presets' 45 MHz USB clock ([details](stm32f446/st-nucleo-f446ze/README.md#fixed-in-the-fork)) | NUCLEO-F446ZE, WeAct F446 |
| `usb-msc-errors` | `usb_msc`: range checks, `read_block()`/`write_block()` errors reported, write protection (NULL `write_block`), recovery after a USB reset ([details](stm32f411/weact-stm32f411-blackpill-otg/README.md#status)) | F411 reference MSC device, F411 host and Linux |
| `usb-core-fixes` | USB device core and DWC driver: EP0 STALL on the OUT side too, replies cut to `wLength` and descriptors built within the control buffer, isochronous even/odd frames, no TX FIFO leak on SET_INTERFACE, configuration index and unconfigured GET/SET_INTERFACE range checks, no lost IN completions ([details](stm32f411/weact-stm32f411-blackpill-otg/README.md#status)) | F411 and WeAct F446 as the device, F411 host (other DWC parts build only) |
| `stm32h5-crc` | H5 CRC support (`stm32/crc.h`, programmable unit) | WeAct H503 |
| `g0-crc-v2` | G0: build `crc_v2.c`, whose calls `g0/crc.h` already declared (programs using them failed to link) | WeAct G030 |
| `g0-timer-ic-polarity` | G0: `timer_ic_set_polarity()` and `enum tim_ic_pol`, from the F0/G4 timer code | WeAct G030 |

## Layout

```
libopencm3/                 submodule: cureton/libopencm3-h5-support, stm32h5-dev branch
mk/rules.mk                 shared build rules
mk/probe.tcl                debug probe setup for OpenOCD (ST-LINK or CMSIS-DAP)
mk/rig.mk                   the regression bench's probes (see rig.mk.example)
app-test-lib/               code the tests and reference hardware share
oot-drivers/                out-of-tree drivers, candidates for libopencm3
    dwc-host/               USB host for the DWC OTG FS core
reference-hw/               test equipment (see its README)
    <board>/                as below; board.mk points at the processor's tools/
<processor>/
    tools/                  flashing and debugger setup for the processor
    <board>/
        board.mk            BOARD, DEVICE, OPENCM3_TARGET, FLASH_CMD, OPENOCD_ARGS
        board.h             LED and button pins
        README.md           wiring, references, test list
        <test>/Makefile     PROJECT, SRCS, include ../board.mk
```

## Build and flash

```sh
git submodule update --init
make -C stm32h503/weact-stm32h503-coreboard/blink          # builds libopencm3 the first time
make -C stm32h503/weact-stm32h503-coreboard/blink flash
make -C stm32h503/weact-stm32h503-coreboard/adc-selftest flash
make -C stm32h503/weact-stm32h503-coreboard/adc-selftest results   # once it has run
```

`make results` attaches gdb to the running test through OpenOCD, prints
its result variables (`results` unless the test's Makefile sets
`RESULTS`) and detaches, leaving it running.

The debug probe is an ST-LINK unless [`mk/rig.mk`](mk/rig.mk), the
regression bench's probe map (settings explained in
[`mk/rig.mk.example`](mk/rig.mk.example); another bench edits it for its
own wiring), says otherwise: `<board path>_PROBE := cmsis-dap` (or `PROBE=cmsis-dap` on the
command line) uses any CMSIS-DAP probe instead, such as a WCH-Link in ARM
mode. With several probes plugged in, `<board path>_PROBE_SERIAL` (or
`PROBE_SERIAL=`) names the probe wired to each board by its USB serial
number, and OpenOCD opens that one or none. ST-LINK clones without a
usable serial number are told apart by USB product ID instead
(`<board path>_STLINK_PID` or `STLINK_PID=`); with more than one ST-LINK
plugged in and neither set, `make flash` and `make results` refuse to
run. Both also read the chip's device ID first and stop if it is the
wrong chip. The probe setup for OpenOCD is in
[`mk/probe.tcl`](mk/probe.tcl), shared by every `<processor>/tools/*.cfg`.

Needs `arm-none-eabi-gcc`, Python 3, OpenOCD and `gdb-multiarch` (set
`GDB=` for another gdb). See each board's README for the debugger wiring
and flashing details.

## Adding a board

1. Create `<processor>/<board>/` and a `board.mk` with `BOARD` set to the
   directory name (the build checks it), `DEVICE` (the libopencm3 genlink
   device name), `OPENCM3_TARGET` (e.g. `stm32/f4`), `FLASH_CMD` (a
   script taking the `.bin`) and `OPENOCD_ARGS` (how OpenOCD reaches the
   target, for `make results`), ending with `include $(CHIP_DIR)/../mk/rules.mk`.
2. Add `board.h` with the board's LED and button pins.
3. Each test is a directory with `main.c` and a three-line Makefile:
   `PROJECT`, `SRCS`, `include ../board.mk`.

## Addendum: processor coverage and hardware to order

The most used libopencm3 families, roughly in order (a judgement from the
library's own support and examples, well-known projects such as Black
Magic Probe, and recent commit activity; nobody publishes usage numbers),
and whether this repo has a board for them.

**To do: order boards for the families marked "Order".** Board
suggestions are examples; check that each one exposes USB and SWD.

| Rank | Family | Typical parts | Use | Board here | Hardware |
|---|---|---|---|---|---|
| 1 | STM32F1 | F103C8/CB | Most used: original target, Blue Pill boards, Black Magic Probe | [`weact-stm32f103-bluepill-plus`](stm32f103/weact-stm32f103-bluepill-plus/README.md) | Have |
| 2 | STM32F4 | F401, F411, F405/F407, F446 | Very common: Black Pill, Discovery and Nucleo boards | [`weact-stm32f411-blackpill`](stm32f411/weact-stm32f411-blackpill/README.md), [`st-nucleo-f446ze`](stm32f446/st-nucleo-f446ze/README.md), [`weact-stm32f405-coreboard`](stm32f405/weact-stm32f405-coreboard/README.md) | Have |
| 3 | STM32F0 | F042, F072 | Common for crystal-less USB devices | — | **Order** (e.g. Nucleo-F072RB) |
| 4 | STM32L4 | L432, L476 | Common in low-power designs | — | **Order** (e.g. Nucleo-L476RG) |
| 5 | STM32L0 | L053, L073 | Low-power, smaller user base | — | Order later (e.g. Nucleo-L053R8) |
| 6 | STM32G4 | G431, G474 | Less common; actively changing upstream | — | **Order** (e.g. WeAct G431 core board) |
| 7 | STM32H7 | H743, H750 | Less common; actively changing upstream | — | Order later (e.g. WeAct H743/H750 core board) |
| 8 | STM32G0 | G030, G071, G0B1 | Less common | [`weact-stm32g030-coreboard`](stm32g030/weact-stm32g030-coreboard/README.md) | Have (G030: no USB; a USB part such as the G0B1 later) |
| 9 | STM32F3, F7 | F303, F746 | Supported, few users | — | Optional |
| 10 | STM32U5 | U575 | New, actively changing upstream | — | Optional (e.g. Nucleo-U575ZI-Q) |
| — | STM32H5 | H503 | New port (our `stm32h5-dev` fork) | [`weact-stm32h503-coreboard`](stm32h503/weact-stm32h503-coreboard/README.md) | Have |
| — | Other vendors | NXP LPC, Microchip SAM, EFM32, TI LM4F/MSP432E4, nRF51/52, GD32 | Small user bases, little recent activity | — | Not planned |
