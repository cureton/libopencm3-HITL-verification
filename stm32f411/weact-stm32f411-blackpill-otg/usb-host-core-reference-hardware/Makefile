PROJECT := usb-host-core-reference-hardware
SRCS    := main.c ../../../oot-drivers/dwc-host/dwc_host.c
include ../board.mk
# usb-core's protocol (usb-core.h), searched after this board's directory.
CFLAGS += -I../../weact-stm32f411-blackpill/usb-core
