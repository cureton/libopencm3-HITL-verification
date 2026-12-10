PROJECT := usb-host-msc-reference-hardware
SRCS    := main.c ../../../oot-drivers/dwc-host/dwc_host.c ../../../app-test-lib/usb-host-msc.c
include ../board.mk
# The reference device's disk (usb-msc.h), searched after this board's
# directory.
CFLAGS += -I../../../reference-hw/weact-stm32f411-blackpill/usb-msc
