# WeAct Studio STM32F411CEU6 "Black Pill" (MiniF4) core board V3.1,
# unmodified, as reference hardware: the reference USB devices the USB
# host tests run against. It holds test equipment, not tests.
# https://github.com/WeActStudio/WeActStudio.MiniSTM32F4x1
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := weact-stm32f411-blackpill
DEVICE         ?= stm32f411ceu6
OPENCM3_TARGET := stm32/f4

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
# Not under a processor directory: the F411 tools are in stm32f411/.
CHIP_DIR  := $(abspath $(BOARD_DIR)/../../stm32f411)

# Stock OpenOCD flashing through an ST-Link (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -f $(CHIP_DIR)/tools/stm32f411.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
