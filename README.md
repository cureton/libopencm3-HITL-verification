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
after `BOARD` in that board's `board.mk`:

| Processor | Board | Tests |
|---|---|---|
| STM32H503 | [`stm32h503/weact-stm32h503-coreboard`](stm32h503/weact-stm32h503-coreboard/README.md) | RCC/USB, ADC, DAC, DMA, I2C, I3C, LPTIM, RTC, SPI, timers, USART |
| STM32F411 | [`stm32f411/weact-stm32f411-blackpill`](stm32f411/weact-stm32f411-blackpill/README.md) | RCC/USB (incl. VBUS sensing), ADC, DMA, I2C, RTC, SPI, timers, USART |
| STM32F103 | [`stm32f103/weact-stm32f103-bluepill-plus`](stm32f103/weact-stm32f103-bluepill-plus/README.md) | RCC/USB, ADC, DMA, I2C, RTC, SPI, timers, USART |

## Layout

```
libopencm3/                 submodule: cureton/libopencm3, stm32h5-dev branch
mk/rules.mk                 shared build rules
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
