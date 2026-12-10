# WeAct Studio STM32F4 64-pin core board V1.1, STM32F446RET6
# https://github.com/WeActStudio/WeActStudio.STM32F4_64Pin_CoreBoard
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := weact-stm32f446-coreboard
DEVICE         ?= stm32f446ret6
OPENCM3_TARGET := stm32/f4

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CHIP_DIR  := $(abspath $(BOARD_DIR)/..)

# Stock OpenOCD flashing through an ST-LINK on the SWD header (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -f $(CHIP_DIR)/tools/stm32f446.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
