# WeAct Studio BluePill Plus (STM32F103C8T6) core board V1.1
# https://github.com/WeActStudio/BluePill-Plus
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := weact-stm32f103-bluepill-plus
DEVICE         ?= stm32f103c8t6
OPENCM3_TARGET := stm32/f1

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CHIP_DIR  := $(abspath $(BOARD_DIR)/..)

# Stock OpenOCD flashing through an ST-Link (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -f $(CHIP_DIR)/tools/stm32f103.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
