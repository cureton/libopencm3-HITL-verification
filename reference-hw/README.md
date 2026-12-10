# reference-hw: test equipment

Boards here are **reference hardware**: equipment the tests run against,
not things under test. Where a test needs a known device on the other end
of a cable, a spare board and our own firmware can be a better instrument
than something bought: it does the same thing every time, so a run is
repeatable and a failure isn't down to the equipment. The reference
mass-storage device, for example, stands in for a shop USB stick: its
disk is generated from the block number, so there is nothing to preload,
no data left over from a previous run, and every byte can be checked.

The processor a reference board happens to use isn't what is tested; it
was simply a capable board to hand. The tests themselves live under the
processor and board they test (`stm32f411/`, `stm32f446/`, ...).

| Board | Reference firmware | Used by |
|---|---|---|
| [`weact-stm32f411-blackpill`](weact-stm32f411-blackpill/README.md) | `usb-msc`: reference USB mass-storage device | [`usb-host-msc-reference-hardware`](../stm32f411/weact-stm32f411-blackpill-otg/README.md) (USB host on the F411 OTG board) |

Board directories here work like the rest (`board.mk`, `board.h`,
`<project>/Makefile`); `board.mk` points at the processor's `tools/`.
Part of [libopencm3-HITL-verification](../README.md).
