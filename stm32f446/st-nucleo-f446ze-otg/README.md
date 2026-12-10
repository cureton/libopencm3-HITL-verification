# STM32F446: st-nucleo-f446ze-otg

USB host tests of the libopencm3 STM32F4 OTG support on an ST
NUCLEO-F446ZE (Nucleo-144, MB1137) with an STM32F446ZET6
(`BOARD = st-nucleo-f446ze-otg` in [`board.mk`](board.mk)). The same
board as the regression tests in
[`st-nucleo-f446ze`](../st-nucleo-f446ze/README.md), but a different test
rig: CN13 has an OTG adapter and a USB device on it instead of the cable
to the PC, and no jumper wires are needed. Part of
[libopencm3-HITL-verification](../../README.md).

| Project | What it does |
|---|---|
| `usb-host-msc-commercial-hardware/` | The OTG FS core as a USB **host**, reading a USB stick on CN13 through an OTG adapter, read-only. libopencm3 has no host stack: the host is the out-of-tree [DWC host driver](../../oot-drivers/README.md), on libopencm3's OTG host register definitions. Checks it's safe to switch VBUS on (no host on CN13, ID grounded), switches it on with PG6 and watches PG7 for overcurrent; port reset and speed; enumeration (descriptors, strings, SET_ADDRESS, SET_CONFIGURATION); bulk-only mass storage: INQUIRY, TEST UNIT READY, READ CAPACITY, sector 0's boot signature; 1 MiB read throughput; and a re-read that must match. |

The self-test lights LD1 if it passes and flashes it fast if not; the
details are in `results`, and `stage` names where it stopped. It runs the
core at 168 MHz from the ST-LINK's 8 MHz MCO in HSE bypass mode (USB
48 MHz), as in the regression tests.

## Test rig

- **CN1** (the ST-LINK/V2-1's USB) to the host: power, flashing and
  `make results`.
- **CN13** (user USB, OTG FS): an OTG adapter (micro-B plug, ID grounded)
  with a USB stick, plugged in after CN1 (UM1974: CN13 can't power the
  board). Nothing is written to the stick. **Not** the PC cable: the test
  refuses to switch VBUS on if it finds VBUS already there (a host on
  CN13) or no OTG adapter.
- **JP4 ON** (default), for the overcurrent flag.
- Default solder bridges; no jumper wires (the regression harness's wires
  can stay: this test doesn't use those pins).

Pins (UM1974 Table 21, ST morpho):

| Pin | Morpho | Board use | Test: function |
|---|---|---|---|
| PA9 | CN12-21 | CN13 VBUS (SB127) | VBUS sense, input only: low before, high after switching on |
| PA10 | CN12-33 | CN13 ID (SB125) | OTG adapter detect (low), input with pull-up |
| PA11 | CN12-14 | CN13 D− | OTG_FS_DM (AF10) |
| PA12 | CN12-12 | CN13 D+ | OTG_FS_DP (AF10) |
| PG6 | CN12-70 | U12 VBUS switch enable | VBUS on (high) |
| PG7 | CN12-67 | U12 overcurrent (JP4) | overcurrent flag (low), input |
| PB0 | CN11-34 | LD1 green | pass/fail LED |
| PH0 | CN11-29 | ST-LINK 8 MHz MCO | HSE bypass clock |

The regression directory's `harness-selftest` recognises this rig (ID
low: "OTG adapter (USB host setup)") and skips its VBUS check.

## Build, flash, results

```sh
make -C usb-host-msc-commercial-hardware flash results
```

As in the regression directory: OpenOCD 0.12 through the on-board
ST-LINK/V2-1 (`../tools/flash.sh`, `../tools/stm32f446.cfg`); `make
results` prints the result variables through gdb.

## Status

`usb-host-msc-commercial-hardware` passes (`ok = 0x7ff`): a SanDisk Cruzer Blade
16 GB at full speed, 1111–1112 KiB/s, re-read CRC match; with the shared
host driver (`oot-drivers/dwc-host`), 3 runs, 1067–1070 KiB/s
(2026-12-10). The test leaves VBUS on when it ends: before running it
again, reset with VBUS off long enough to drain (a couple of seconds),
or its first check finds VBUS still there and stops. The 3.20a core
enumerates and moves data in host mode, so the device-mode failure in
the regression tests
(see [its findings](../st-nucleo-f446ze/README.md#fixed-in-the-fork)) was in
libopencm3's device driver on this core, not the chip: its receive FIFO
was too small for the 3.20a core, fixed in the fork.

## Findings

- USB host support in libopencm3 is register definitions only (no host
  stack). Of those: `OTG_HPTXSTS_PTXQTOP_TYPE_DISABLECMD` is `0x11 << 25`,
  which sets bits 25 and 29 of a 2-bit field (binary 11 was meant:
  `0x3 << 25`); HCCHAR's device address and endpoint number and HCTSIZ's
  packet count have masks but no shift or field macros; and there is no
  name for the core ID register GSNPSID (0x040).
  `usb-host-msc-commercial-hardware` defines what it needs locally.
- Forced host mode (GUSBCFG.FHMOD) takes effect after "at least 25 ms"
  (RM0390); this 3.20a core took 5 ms (`host_mode_ms`), the F411's
  older 2.81a core 61 ms. The test polls GINTSTS.CMOD for up to 200 ms.
