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
| `usb-host-article-selftest/` | Host and device both libopencm3, no PC: the host tests the **test article**, a second, unmodified Black Pill on the USB-C port running `usb-msc-article`. Enumeration (it must be 1209:0002 with a mass-storage interface), then libopencm3's mass-storage class against this host: INQUIRY, TEST UNIT READY, READ CAPACITY, the MBR, 1 MiB throughput, **every byte of the 8 MiB generated disk**, and a READ(10) past the end, which must fail. |
| `usb-msc-article/` | The test article's firmware, a fixture, not a test: a libopencm3 USB mass-storage device (1209:0002, pid.codes test PID), read-only, 16384 generated 512-byte blocks ([`article.h`](article.h), shared with the host test). Its serial number is its image's CRC-32. Linked at 0x08004000, behind the article's WeAct HID bootloader ([`app-0x08004000.ld`](usb-msc-article/app-0x08004000.ld)). Not run on this board. |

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

Done once, outside the tests. `usb-msc-article` keeps the article's WeAct
HID bootloader (0x08000000–0x08003FFF) and sits behind it. Build it with
`make -C usb-msc-article`, then either:

- **from a PC**: plug the article in with KEY held (its LED flashes fast
  in the bootloader), and run WeAct's `WeAct_HID_Flash-CLI
  build/usb-msc-article.bin` (from `Soft/WeAct_HID_FW_Bootloader` in
  WeAct's [MiniSTM32F4x1 repository](https://github.com/WeActStudio/WeActStudio.MiniSTM32F4x1)); or
- **through the ST-LINK**: wire it to the article's SWD header and run
  `make -C usb-msc-article flash` (it writes at 0x08004000:
  `FLASH_ADDR` in `../tools/flash.sh`).

As for the unmodified board: OpenOCD 0.12 through the ST-LINK (HLA, stock
`stm32f4x` target, `../tools/stm32f411.cfg`), `make results` prints the
result variables through gdb. The linker script is generated by
libopencm3 for `DEVICE=stm32f411ceu6`.

## Status

**`usb-host-article-selftest`: runs, all checks pass except one library
finding.** The F411's 2.81a OTG core as host, libopencm3's device stack
and MSC class as the article: INQUIRY "HITL" / "MSC article", ready on
the first TEST UNIT READY, READ CAPACITY 16384 × 512, the MBR exact, 998
KiB/s over 1 MiB, all 16384 blocks (8 MiB) match the pattern. `ok =
0x1ff`, `pass = 0` (everything but `OK_RANGE`):

- **READ(10) past the end succeeds** (`range_passed = 1`):
  `lib/usb/usb_msc.c` has no range check for READ/WRITE(6/10) ("TODO:
  Check the lba & block_count for range"), and ignores the return value
  of the application's `read_block()`/`write_block()` (`/* Error */`): the
  article's `read_block()` refuses LBA 16384, and the host still gets 512
  bytes of stale buffer and a CSW with status *passed*. Writes are the
  same, so a refused write is reported as written. Left as found.
- **A read-only device can't say so**: `scsi_mode_sense_6()` in
  `lib/usb/usb_msc.c` answers MODE SENSE(6) with a fixed header whose
  device-specific parameter is 0, so the write-protect bit (0x80) is
  never set, and `usb_msc_init()` has no way to ask for it. Seen with
  the article on a PC: it mounts as a writable disk, formatting it
  "succeeds" (each refused write reported as done, above), and the PC
  then reads back the generated MBR and pattern, so no filesystem ever
  appears. Left as found, to fix later: a write-protect option for
  `usb_msc_init()` reported in MODE SENSE, and `read_block()`/
  `write_block()` errors (and out-of-range LBAs) failing the command
  with sense data.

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
