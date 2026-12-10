# STM32F411: weact-stm32f411-blackpill-article

The **USB device test article** for the F411 OTG rig
([`weact-stm32f411-blackpill-otg`](../weact-stm32f411-blackpill-otg/README.md)):
an unmodified WeAct Studio STM32F411CEU6 "Black Pill" core board V3.1
running libopencm3 USB device firmware, so the rig's host tests have
libopencm3 at both ends of the cable, with no PC
(`BOARD = weact-stm32f411-blackpill-article` in [`board.mk`](board.mk)).
Part of [libopencm3-HITL-verification](../../README.md).

The projects here are device firmware (fixtures), not tests: each is
flashed to the article, and the test that uses it runs on the rig.

| Project | What it is | Tested by |
|---|---|---|
| `usb-msc-article/` | A libopencm3 USB mass-storage device (1209:0002, pid.codes test PID), read-only and write protected, 16384 generated 512-byte blocks ([`article.h`](article.h)). | [`usb-host-article-selftest`](../weact-stm32f411-blackpill-otg/README.md) |
| `usb-core-article/` | A vendor-class device (1209:0003) that uses the rest of libopencm3's USB device API ([`core-article.h`](core-article.h)): an interface association and class-specific descriptor bytes (a 111-byte configuration descriptor), bulk loopback, an interface whose alternate setting 1 has interrupt IN and isochronous IN and OUT endpoints, vendor requests (IN and OUT data of any length, counters, `usbd_ep_nak_set()` and `usbd_ep_stall_set()` on request), a BOS descriptor with a Microsoft OS 2.0 descriptor set (WinUSB), an extra string, and the reset, suspend, resume and SOF callbacks, all counted. Also built for the [WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md) (`board_clock_setup()` from each board's `board.h`; VBUS sensing off on either OTG core). | [`usb-host-core-selftest`](../weact-stm32f411-blackpill-otg/README.md) |

Each article's serial number string is the CRC-32 of its image as it sits
in flash, so the host test shows which build it talked to. The LED is on
while the device is configured.

## Wiring

- **USB-C** to the rig's USB-C port through the rig's OTG adapter (USB-A
  to USB-C cable). The article is powered by the rig's VBUS; nothing
  else powers it.
- **SWD** to its own debug probe, so it can be flashed, reset and
  inspected without moving cables while the rig keeps its ST-LINK. On
  this bench that is the **NUCLEO-F446ZE's on-board ST-LINK/V2-1**,
  through its SWD connector CN6 with the two CN4 jumpers removed (which
  disconnects the Nucleo's own F446 from it):

  | CN6 pin | Signal | Black Pill |
  |---|---|---|
  | 1 | VDD_TARGET (voltage sense only) | 3V3 |
  | 2 | SWCLK | SWCLK (PA14) |
  | 3 | GND | GND |
  | 4 | SWDIO | SWDIO (PA13) |
  | 5 | NRST | not connected: also tied to the Nucleo's own F446 reset through SB111 |
  | 6 | SWO | not connected |

  While CN4 is open the Nucleo's own F446 can't be reached: its board
  directories (`st-nucleo-f446ze`, `-otg`) need the jumpers back.

No PA9 wire: the firmware turns VBUS sensing off.

## Probes

With two ST-LINKs plugged in, each board directory has to name its own:
the rig's clone ST-LINK/V2 is USB product ID 0x3748, the Nucleo's
ST-LINK/V2-1 is 0x374b. The bench's `mk/rig.mk` (git-ignored; copy
[`mk/rig.mk.example`](../../mk/rig.mk.example)) maps board directories to
product IDs, and `make flash` and `make results` refuse to run when more
than one ST-LINK is plugged in and the board has none. Each also reads
the chip's device ID first and stops if it isn't an STM32F411, so a probe
wired to another board never flashes it. (The rig and the article are
both F411s: their separate probes are what keep them apart.)

## Build, flash

```sh
make -C usb-core-article flash      # or usb-msc-article
```

The article runs the image until it is flashed with the other. It is
linked at 0x08000000: WeAct's HID bootloader isn't kept.

If a test leaves the article wedged (USB not answering, not even after
the rig's port reset), reset it through its probe:

```sh
openocd -c "set STLINK_PID 0x374b" -f ../tools/stm32f411.cfg -c init -c check_chip -c "reset run" -c shutdown
```

The fixtures have no `results` variable, so `make results` doesn't apply
here; gdb through the article's probe can still read its state, e.g.
`RESULTS=stats make -C usb-core-article results` prints the counters the
host test reads over USB.
