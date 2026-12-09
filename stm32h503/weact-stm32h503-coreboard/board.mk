# WeAct Studio STM32H503CB core board V1.0
# https://github.com/WeActStudio/WeActStudio.STM32H503CoreBoard
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := weact-stm32h503-coreboard
DEVICE         ?= stm32h503cbt6
OPENCM3_TARGET := stm32/h5

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CHIP_DIR  := $(abspath $(BOARD_DIR)/..)

# OpenOCD 0.12 has no STM32H5 support: flash through the ST-Link in DAP mode
# with the H5 flash script (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -c 'set SWD_KHZ 25' -f $(CHIP_DIR)/tools/stm32h503.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
