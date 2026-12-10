PROJECT := usb-msc-article
SRCS    := main.c
include ../board.mk

# Linked above WeAct's HID bootloader (0x08000000-0x08003FFF), which is
# kept: load it with WeAct_HID_Flash-CLI, or `make flash` (ST-LINK) here.
LDSCRIPT = app-0x08004000.ld
FLASH_CMD := FLASH_ADDR=0x08004000 $(CHIP_DIR)/tools/flash.sh

# rules.mk's clean removes $(LDSCRIPT), meant to be the generated one.
clean: LDSCRIPT = generated.$(DEVICE).ld
