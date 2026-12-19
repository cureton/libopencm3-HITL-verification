# WeAct Studio STM32G0xxC0xx core board V1.0, fitted with an STM32G030F6P6
# https://github.com/WeActStudio/WeActStudio.STM32G0xxC0xxCoreBoard
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := weact-stm32g030-coreboard
DEVICE         ?= stm32g030f6p6
OPENCM3_TARGET := stm32/g0

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CHIP_DIR  := $(abspath $(BOARD_DIR)/..)

# Stock OpenOCD flashing through an ST-LINK or CMSIS-DAP probe (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -f $(CHIP_DIR)/tools/stm32g030.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
