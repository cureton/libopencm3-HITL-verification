# STM32F411: weact-stm32f411-blackpill-otg

USB host tests of the libopencm3 STM32F4 OTG support on a **modified**
WeAct Studio STM32F411CEU6 "Black Pill" core board V3.1, kept for USB host
use only (`BOARD = weact-stm32f411-blackpill-otg` in
[`board.mk`](board.mk)). The unmodified board's tests are in
[`weact-stm32f411-blackpill`](../weact-stm32f411-blackpill/README.md).
Part of [libopencm3-HITL-verification](../../README.md).

libopencm3 has no USB host stack: every host test here uses the
out-of-tree [DWC host driver](../../oot-drivers/README.md), and the mass
storage ones `app-test-lib/usb-host-msc` (bulk-only transport, SCSI).

| Project | What it does |
|---|---|
| `blink/` | Flashes the LED (PC13, lit when low). Each press of KEY (PA0) steps the rate slow → medium → fast; holding KEY keeps the LED on. |
| `usb-host-msc-commercial-hardware/` | The OTG FS core as a USB **host**, reading a USB stick on the USB-C port through an OTG adapter, read-only. The same test as on the [NUCLEO-F446ZE](../../stm32f446/st-nucleo-f446ze-otg/README.md), here on the F411's older OTG core (Synopsys 2.81a against the F446's 3.20a): VBUS present on PA9, port reset and speed, enumeration (descriptors, strings, SET_ADDRESS, SET_CONFIGURATION), bulk-only mass storage (INQUIRY, TEST UNIT READY, READ CAPACITY, sector 0's boot signature), 1 MiB read throughput, and a re-read that must match. |
| `usb-host-msc-reference-hardware/` | Host and device both libopencm3, no PC: the host reads the **reference mass-storage device** ([`reference-hw/weact-stm32f411-blackpill`](../../reference-hw/weact-stm32f411-blackpill/README.md)), an unmodified Black Pill on the USB-C port running `usb-msc`, whose disk is generated the same way every run. Enumeration (it must be 1209:0002 with a mass-storage interface), then libopencm3's mass-storage class against this host: INQUIRY, TEST UNIT READY, READ CAPACITY, the MBR, 1 MiB throughput, **every byte of the 8 MiB generated disk**. Then the class's error handling: a READ(10) past the end must fail with ILLEGAL REQUEST / LBA OUT OF RANGE, MODE SENSE(6) must report write protection, a WRITE(10) must fail with DATA PROTECT and leave block 0 as it was, and after a WRITE abandoned at its CBW plus a USB reset, the device must take the next command. |
| `usb-host-core-reference-hardware/` | Against a DUT running [`usb-core`](../weact-stm32f411-blackpill/README.md) (an unmodified F411 Black Pill, or the [WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md)) on the USB-C port: libopencm3's USB device core beyond the MSC class, in 31 named checks (`results.ok`). Enumeration and the configuration descriptor byte for byte (interface association, class-specific bytes, alternate settings); strings, the extra string, and STALLs for a bad index or LANGID; SET/GET_CONFIGURATION, GET_STATUS; vendor control transfers IN 0–256 bytes (with ZLPs) and OUT 1–256 bytes; STALLs for an over-long OUT and an unknown request; a reply longer than `wLength` cut to it; bulk loopback; endpoint halt and toggle reset, application STALL and NAK; alternate settings; interrupt IN, isochronous IN and OUT; TX FIFOs across alternate-setting changes; SOF, suspend and resume callbacks; BOS and Microsoft OS 2.0 descriptors; then unconfigured requests and a port reset. |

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
  - a USB stick, for `usb-host-msc-commercial-hardware` (nothing is written to it),
  - the **reference mass-storage device**
    ([`reference-hw/weact-stm32f411-blackpill`](../../reference-hw/weact-stm32f411-blackpill/README.md),
    running `usb-msc`) for `usb-host-msc-reference-hardware`, or
  - a **DUT** running `usb-core` for `usb-host-core-reference-hardware`: an
    unmodified F411 Black Pill
    ([`weact-stm32f411-blackpill`](../weact-stm32f411-blackpill/README.md))
    or the [WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md).
  The device is on a USB-A to USB-C cable, powered by this board's VBUS,
  with its own SWD probe.

No jumper wires, so no `harness-selftest`: the host tests stop at
`stage = ST_NO_VBUS` if the 5 V wire or the PA9 wire is missing.

## Build, flash, results

```sh
make -C usb-host-msc-commercial-hardware flash results
make -C usb-host-msc-reference-hardware flash results
make -C usb-host-core-reference-hardware flash results
```

The device on the USB-C port needs the matching image first, flashed
through its own probe: `make -C
../../reference-hw/weact-stm32f411-blackpill/usb-msc flash` for
`usb-host-msc-reference-hardware`, `make -C ../weact-stm32f411-blackpill/usb-core
flash` for `usb-host-core-reference-hardware`. With that probe also plugged in,
both boards' ST-LINKs must be named in your `mk/rig.mk` (see
[`mk/rig.mk.example`](../../mk/rig.mk.example)).

As for the unmodified board: OpenOCD 0.12 through the ST-LINK (HLA, stock
`stm32f4x` target, `../tools/stm32f411.cfg`), `make results` prints the
result variables through gdb. The linker script is generated by
libopencm3 for `DEVICE=stm32f411ceu6`.

## Status

**`usb-host-core-reference-hardware`: passes** (31 of 31 checks, `pass = 1`;
DUT serial B9F8519F, 2026-12-10), 34 runs in a row, with the fixes
below; and with the DUT code shared with the F446 (serial 91D9E2CE), 3
more; and after the move to `weact-stm32f411-blackpill/usb-core` (serial
4B5D893C), 3 more, and 3 more with the host code moved into
`oot-drivers/dwc-host`. Against `stm32h5-dev` without them, 25 of 31 pass. The same
DUT code built for the [WeAct F446](../../stm32f446/weact-stm32f446-coreboard/README.md)
(OTG core 3.20a, against the F411's 2.81a) passes too, 7 runs in a row.

| Check | Without the fixes | Cause in libopencm3 |
|---|---|---|
| `ctrl_too_long` | A control OUT longer than the 256-byte control buffer is NAKed until the host gives up (1 s), not stalled. | `usb_control.c` stalls it with `usbd_ep_stall_set(0, 1)`, and the DWC driver set STALL on EP0's IN side only. |
| `ctrl_in_wlength` | A handler that sets `*len` to the whole of its reply, more than `wLength`, has all of it sent. | `usb_control.c` sent `*len` bytes as the handler left it. (The library's own handlers that build replies in the control buffer — configuration, BOS, string and MS OS 2.0 descriptors — could also write past the buffer for a large `wLength`.) |
| `iso_in` | Data in 100 of 200 frames, a ZLP in the others. | The DWC driver never set the even/odd frame for isochronous endpoints. |
| `iso_out` | 100 of 200 packets received. | The same; and an isochronous OUT endpoint armed for the frame parity the host isn't using was never moved to the other. |
| `alt_repeat` | Each SET_INTERFACE to the setting with endpoints moves those endpoints' TX FIFOs on by their size (here 18 words: 3 changes, 54). Ten changes run past the 320-word FIFO RAM and wedge the DUT until it is reset through its probe. | The DWC driver allocated TX FIFO RAM in every `usbd_ep_setup()` and freed it only on reset or SET_CONFIGURATION. |
| `conf_index` | GET_DESCRIPTOR for configuration index 1 (there is one) answers with 0 bytes instead of a STALL. | `usb_standard.c` didn't range-check the index and read past the configuration array. |

A seventh bug shows only now and then: the DWC driver read an IN
endpoint's interrupt flags, acted on transfer complete, then cleared the
flags *read again* — a packet that went in between had its completion
cleared unseen, and the endpoint waited for ever (interrupt IN: 1 packet,
then nothing; about 1 run in 10 once the fixes changed the timing).

Fixes in the fork (libopencm3 branch `usb-core-fixes`):

- **EP0 STALL on both sides:** `usbd_ep_stall_set(0, 1)` sets STALL on
  EP0 OUT as well as IN (the core clears the OUT side at the next SETUP).
- **Replies cut to `wLength`:** `usb_control.c` sends no more than
  `wLength`, whatever a handler sets `*len` to; the configuration, BOS,
  string and MS OS 2.0 descriptor handlers build no more than the
  control buffer holds.
- **Isochronous frames:** IN and OUT isochronous endpoints are armed for
  the next frame's parity (SEVNFRM/SODDFRM); on incomplete isochronous
  OUT (`INCOMPISOOUT`, now enabled on all DWC drivers) an endpoint armed
  for the other parity is moved over.
- **TX FIFOs:** an IN endpoint set up again since the last reset keeps
  its FIFO if that is big enough (any packet still in it is dropped);
  TX FIFOs are at least 16 words, the RM's minimum.
- **Configuration index:** GET_DESCRIPTOR(CONFIGURATION) for an index
  past `bNumConfigurations` STALLs; GET/SET_INTERFACE STALL when not
  configured (they read `config[-1]`; `unconf_iface` passed by luck).
- **IN completions:** each IN endpoint's interrupt flags are read once,
  cleared, then acted on.

The host side needed one fix too: after a NAK its periodic channels are
halted before being enabled again (RM0383, interrupt IN in slave mode).
Without that, about 1 run in 15 the interrupt channel was left with a
disable request that never completed, and no more IN tokens went out.

Measured: bulk loopback 437 KiB/s each way, 54000 NAKs in 1 s,
interrupt IN 100 packets in 100 ms, isochronous IN 199–200 of 200 frames
(the first may be a ZLP) and OUT 200 of 200, TX FIFOs unchanged across
alternate-setting changes, SOF 500 callbacks in 500 ms, one suspend and
one resume, BOS and the 178-byte Microsoft OS 2.0 set exact.

Note on `make results`: it attaches gdb and halts this board. Read results
only once the test is done (`done = 1`; allow 30 s after reset); halting
it mid-test stops its clock but not the USB frames, so timing checks
(SOF, interrupt) fail.

**`usb-host-msc-reference-hardware`: passes** (`ok = 0x3fff`, `pass = 1`), with the
`usb_msc` fixes below. The F411's 2.81a OTG core as host, libopencm3's
device stack and MSC class on the reference device (serial A147BD3B,
2026-12-10; again twice with the shared host driver and
`app-test-lib/usb-host-msc`): INQUIRY "HITL" / "MSC reference", ready on the first TEST UNIT
READY, READ CAPACITY 16384 × 512, the MBR exact, 997 KiB/s over 1 MiB,
all 16384 blocks (8 MiB) match the pattern; READ(10) past the end fails
with sense 05/21/00; MODE SENSE(6) device-specific byte 0x80; WRITE(10)
fails with sense 07/27/00 and block 0 still reads back as the MBR; after
an abandoned WRITE and a USB reset, INQUIRY answers. On a PC the device
is now read-only (`/sys/block/sdX/ro` = 1, writes refused) and reads back
all 8 MiB correctly (988 KiB/s).

`usb_msc` fixes in the fork (libopencm3 branch `usb-msc-errors`, merged
into `stm32h5-dev`), found with the reference device:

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
  `usb_msc_init()` had no way to ask: a PC "formatted" the device and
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

Not tested on hardware: the MEDIUM ERROR paths (the reference device never fails
a block) and FORMAT UNIT.

**`usb-host-msc-commercial-hardware`: passes
against the reference device** (`pass = 1`): full speed, READ CAPACITY 8 MiB, boot signature 0xAA55, partition
type 0xDA, 998 KiB/s, re-read CRC match. **It also passes against a USB
stick**: a SanDisk Cruzer Blade 16 GB (0781:5567) at full speed, 15264
MiB, partition type 0x0C, 1050 KiB/s, re-read CRC match; the same again,
twice, with the shared host driver (2026-12-10). The same stick
gave 1111 KiB/s on the F446 (1070 with the shared host driver), likely its 168 MHz against the F411's
96 MHz, as the test moves the data by polling (not measured). The host-register
findings so far are in the
[F446 OTG README](../../stm32f446/st-nucleo-f446ze-otg/README.md#findings).

- **Forced host mode takes 61 ms** on this core (`host_mode_ms`): the
  reference manual says "at least 25 ms"; a fixed 50 ms wait failed. The
  host tests poll GINTSTS.CMOD for up to 200 ms.
