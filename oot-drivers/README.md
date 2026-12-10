# Out-of-tree drivers

Drivers libopencm3 doesn't have, written and tested here with the aim of
going upstream: code in libopencm3's style, built against it, licensed
LGPL-3.0 like it, and with nothing in it specific to a board or a test.
Board setup (clocks, pins, VBUS) stays with the caller.

| Driver | What | Used by |
|---|---|---|
| [`dwc-host/`](dwc-host/dwc_host.h) | A minimal USB host for the Synopsys DWC OTG FS core (STM32 OTG_FS): slave mode, polled, one full-speed device on the root port. Core reset into forced host mode (VBUS sensing off on both the older core and the newer, VBDEN, one), FIFOs, port reset; control, bulk, interrupt and isochronous transfers, with NAK retry and the periodic-channel halt after a NAK. | All the USB host tests: [F411](../stm32f411/weact-stm32f411-blackpill-otg/README.md), [F446](../stm32f446/st-nucleo-f446ze-otg/README.md) |

A test builds a driver by listing its source in `SRCS`; `mk/rules.mk`
puts `oot-drivers/` on the include path:

```make
SRCS := main.c ../../../oot-drivers/dwc-host/dwc_host.c
```

```c
#include "dwc-host/dwc_host.h"
```

Not yet done before it could go upstream: interrupts instead of polling,
more than one device (hubs), high speed (the OTG HS core), and a
libopencm3-style API (a `usbh_` driver structure like `usbd_driver`).
