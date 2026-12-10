# STM32F411: weact-stm32f411-blackpill-otg

USB host tests of the libopencm3 STM32F4 OTG support on a **modified**
WeAct Studio STM32F411CEU6 "Black Pill" core board V3.1, kept for USB host
use only (`BOARD = weact-stm32f411-blackpill-otg` in
[`board.mk`](board.mk)). The unmodified board's tests are in
[`weact-stm32f411-blackpill`](../weact-stm32f411-blackpill/README.md).
Part of [libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PC13, lit when low). Each press of KEY (PA0) steps the rate slow → medium → fast; holding KEY keeps the LED on. |
| `usb-host-msc-selftest/` | The OTG FS core as a USB **host**, reading a USB stick on the USB-C port through an OTG adapter, read-only. The same test as on the [NUCLEO-F446ZE](../../stm32f446/st-nucleo-f446ze-otg/README.md), here on the F411's older OTG core (Synopsys 2.81a against the F446's 3.20a): VBUS present on PA9, port reset and speed, enumeration (descriptors, strings, SET_ADDRESS, SET_CONFIGURATION), bulk-only mass storage (INQUIRY, TEST UNIT READY, READ CAPACITY, sector 0's boot signature), 1 MiB read throughput, and a re-read that must match. |
| `usb-host-article-selftest/` | Host and device both libopencm3, no PC: the host tests the **test article**, a second, unmodified Black Pill on the USB-C port running `usb-msc-article`. Enumeration (it must be 1209:0002 with a mass-storage interface), then libopencm3's mass-storage class against this host: INQUIRY, TEST UNIT READY, READ CAPACITY, the MBR, 1 MiB throughput, **every byte of the 8 MiB generated disk**. Then the class's error handling: a READ(10) past the end must fail with ILLEGAL REQUEST / LBA OUT OF RANGE, MODE SENSE(6) must report write protection, a WRITE(10) must fail with DATA PROTECT and leave block 0 as it was, and after a WRITE abandoned at its CBW plus a USB reset, the device must take the next command. |
| `usb-msc-article/` | The test article's firmware, a fixture, not a test: a libopencm3 USB mass-storage device (1209:0002, pid.codes test PID), read-only, write protected, 16384 generated 512-byte blocks ([`article.h`](article.h), shared with the host test). Its serial number is its image's CRC-32. Flashed to the article through the ST-LINK, not run on this board. |

The self-tests light the LED if they pass and flash it fast if not;
the details are in `results`, and `stage` names where it stopped. It runs
the core at 96 MHz from the 25 MHz crystal (USB 48 MHz).

## The modification

The board can't supply VBUS as built: its USB-C port only takes power.
For host use:

1. **Close solder bridge SB1.** On the V3.1 schematic, the USB-C port's
   VBUS reaches the board's 5V rail through diode D4 (VBUS to 5V only),
   and SB1, open at the factory, is drawn across D4. Closed, it lets the
   5V rail feed VBUS. The schematic doesn't say which side of the PCB SB1
   is on: look near D4, by the USB-C connector, and check with a meter
   that one pad is VBUS and the other 5V before bridging. A bridge
   straight across D4 does the same.
2. **Power the board from the ST-LINK's 5V pin** into the board's 5V pin
   (not 3V3): the board's regulator still makes 3.3 V, and the same 5 V
   reaches the stick through the bridge. A stick draws about 100–200 mA.
3. **PA9 to 5V**, as on the unmodified board: the test reads VBUS there.

**Never plug this board's USB-C port into a PC.** There is no VBUS switch:
VBUS is on whenever the board is powered, so the PC's VBUS and the
ST-LINK's 5 V would be tied together, and the test can't detect it
before it happens. (The NUCLEO-F446ZE has a switch, and its test refuses
to turn VBUS on when a PC is attached; this board can't do that.) Mark
the board so it isn't mixed up with an unmodified one.

## Test harness

- **ST-LINK/V2** to the 4-pin SWD header: SWDIO to DIO (PA13), SWCLK to
  SCK (PA14), GND; and the ST-LINK's **5V** pin to the board's 5V pin.
- **PA9 to 5V.**
- **USB-C**: an OTG adapter (USB-C plug to USB-A socket) with
  - a USB stick, for `usb-host-msc-selftest` (nothing is written to it), or
  - the **test article**, for `usb-host-article-selftest`: an unmodified
    WeAct Black Pill F411 running `usb-msc-article`, on a USB-A to USB-C
    cable. It is powered by VBUS and needs nothing else.

No jumper wires, so no `harness-selftest`: the host tests stop at
`stage = ST_NO_VBUS` if the 5 V wire or the PA9 wire is missing.

## Build, flash, results

```sh
make -C usb-host-msc-selftest flash results
make -C usb-host-article-selftest flash results
```

### Loading the test article

Done once, outside the tests, like any other image: wire the ST-LINK to
the article's SWD header (SWDIO, SWCLK, GND; power it from its USB-C or
the ST-LINK's 3.3 V) and run `make -C usb-msc-article flash`. It is
linked at 0x08000000, so this erases WeAct's HID bootloader, which the
article doesn't keep.

As for the unmodified board: OpenOCD 0.12 through the ST-LINK (HLA, stock
`stm32f4x` target, `../tools/stm32f411.cfg`), `make results` prints the
result variables through gdb. The linker script is generated by
libopencm3 for `DEVICE=stm32f411ceu6`.

## Status

**`usb-host-article-selftest`: passes** (`ok = 0x3fff`, `pass = 1`),
with the `usb_msc` fixes below. The F411's 2.81a OTG core as host,
libopencm3's device stack and MSC class as the article (serial
66AD0474): INQUIRY "HITL" / "MSC article", ready on the first TEST UNIT
READY, READ CAPACITY 16384 × 512, the MBR exact, 997 KiB/s over 1 MiB,
all 16384 blocks (8 MiB) match the pattern; READ(10) past the end fails
with sense 05/21/00; MODE SENSE(6) device-specific byte 0x80; WRITE(10)
fails with sense 07/27/00 and block 0 still reads back as the MBR; after
an abandoned WRITE and a USB reset, INQUIRY answers. On a PC the article
is now read-only (`/sys/block/sdX/ro` = 1, writes refused) and reads back
all 8 MiB correctly (988 KiB/s).

`usb_msc` fixes in the fork (libopencm3 branch `usb-msc-errors`, merged
into `stm32h5-dev`), found with the article:

- **No range check, errors ignored:** READ/WRITE(6/10) past the last
  block ran ("TODO: Check the lba & block_count for range"), and the
  application's `read_block()`/`write_block()` return values were
  ignored (`/* Error */`), so a refused read sent a stale buffer and a
  refused write was reported as written. Now they fail with ILLEGAL
  REQUEST / LBA OUT OF RANGE, or MEDIUM ERROR (unrecovered read error,
  write error); the data phase still completes (zeros in, data out
  discarded) so the pipes stay in step. For writes the CSW was queued
  after the *first* data packet, before any block was written; it now
  goes after the last, so it can carry a write error. A stray
  `write_block()` one block past the request is gone.
- **No write protection:** MODE SENSE(6) always said writable, and
  `usb_msc_init()` had no way to ask: a PC "formatted" the article and
  every write was silently lost. Now a NULL `write_block` makes the
  medium write protected: MODE SENSE reports it (WP 0x80) and
  WRITE/FORMAT UNIT fail with DATA PROTECT / WRITE PROTECTED.
- **No recovery from a USB reset:** the transfer state survived a reset,
  re-enumeration and Bulk-Only Mass Storage Reset (a no-op), so after a
  host abandoned a command the device took the next CBW as data. Now
  SET_CONFIGURATION and Bulk-Only Mass Storage Reset return it to
  waiting for a CBW (`unlock()` called if `lock()` was).
- Smaller: READ(6) ignored the top 5 LBA bits and took a transfer length
  of 0 as 0 blocks (256); FORMAT UNIT skipped the last block; MODE SENSE
  sent one uninitialised byte.

Not tested on hardware: the MEDIUM ERROR paths (the article never fails
a block) and FORMAT UNIT.

**`usb-host-msc-selftest`: passes against the test article** (`pass =
1`): full speed, READ CAPACITY 8 MiB, boot signature 0xAA55, partition
type 0xDA, 998 KiB/s, re-read CRC match. **It also passes against a USB
stick**: a SanDisk Cruzer Blade 16 GB (0781:5567) at full speed, 15264
MiB, partition type 0x0C, 1050 KiB/s, re-read CRC match. The same stick
gives 1111 KiB/s on the F446, likely its 168 MHz against the F411's
96 MHz, as the test moves the data by polling (not measured). The host-register
findings so far are in the
[F446 OTG README](../../stm32f446/st-nucleo-f446ze-otg/README.md#findings).

- **Forced host mode takes 61 ms** on this core (`host_mode_ms`): the
  reference manual says "at least 25 ms"; a fixed 50 ms wait failed. The
  host tests poll GINTSTS.CMOD for up to 200 ms.
