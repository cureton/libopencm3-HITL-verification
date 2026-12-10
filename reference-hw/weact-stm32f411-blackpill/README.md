# reference-hw: weact-stm32f411-blackpill

An unmodified WeAct Studio STM32F411CEU6 "Black Pill" core board V3.1 as
reference hardware (`BOARD = weact-stm32f411-blackpill` in
[`board.mk`](board.mk)): the **reference USB mass-storage device** that
the USB host tests read. Part of [reference-hw](../README.md).

| Project | What it is | Used by |
|---|---|---|
| `usb-msc/` | A libopencm3 USB mass-storage device (1209:0002, pid.codes test PID), read-only and write protected: 16384 512-byte blocks, block 0 an MBR, every other word generated from its block and position ([`usb-msc.h`](usb-msc/usb-msc.h)), so the host checks every byte without anything preloaded. | [`usb-host-msc-reference-hardware`](../../stm32f411/weact-stm32f411-blackpill-otg/README.md) |

It runs libopencm3's own MSC class (`usb_msc_init()`), so the host test
also exercises that class's error handling, write protection and reset
recovery (the `usb_msc` fixes in the fork were found this way).

The serial number string is the CRC-32 of the image as it sits in flash
([`app-test-lib/image-id.h`](../../app-test-lib/image-id.h)), so the host
test shows which build it read. The LED is on while configured.

## Wiring

- **USB-C** to the USB host board's USB-C port through its OTG adapter
  (USB-A to USB-C cable). The device is powered by the host's VBUS;
  nothing else powers it.
- **SWD** to its own debug probe, so it can be flashed and reset without
  moving cables while the host board keeps its probe. Any SWD probe will
  do; for example a Nucleo's on-board ST-LINK through its SWD connector
  CN6, with the CN4 jumpers removed (which disconnects the Nucleo's own
  processor from it):

  | Nucleo CN6 pin | Signal | Black Pill |
  |---|---|---|
  | 1 | VDD_TARGET (voltage sense only) | 3V3 (optional) |
  | 2 | SWCLK | SWCLK (PA14) |
  | 3 | GND | GND |
  | 4 | SWDIO | SWDIO (PA13) |
  | 5 | NRST | not connected (on a NUCLEO-F446ZE, SB111 ties it to the Nucleo's own reset) |
  | 6 | SWO | not connected |

No PA9 wire: the firmware turns VBUS sensing off.

With more than one ST-LINK plugged in, name this board's in your
`mk/rig.mk` (see [`mk/rig.mk.example`](../../mk/rig.mk.example)) as
`reference-hw/weact-stm32f411-blackpill_STLINK_PID`. `make flash` reads
the chip's device ID first and stops if it isn't an STM32F411.

## Build, flash

```sh
make -C usb-msc flash
```

It is linked at 0x08000000: WeAct's HID bootloader isn't kept. The same
physical board can run the USB device core test
([`stm32f411/weact-stm32f411-blackpill/usb-core`](../../stm32f411/weact-stm32f411-blackpill/README.md))
between runs; flash whichever the host test needs.

If a test leaves the device wedged (USB not answering, even after the
host's port reset), reset it through its probe:

```sh
openocd -c "set STLINK_PID <its probe's product ID>" -f ../../stm32f411/tools/stm32f411.cfg \
        -c init -c check_chip -c "reset run" -c shutdown
```
