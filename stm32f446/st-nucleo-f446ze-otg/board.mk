# ST NUCLEO-F446ZE (Nucleo-144, MB1137), STM32F446ZET6, in the USB OTG
# (host) setup: an OTG adapter on CN13 instead of the PC cable. The same
# board as ../st-nucleo-f446ze, a different test rig (see README.md).
# https://www.st.com/en/evaluation-tools/nucleo-f446ze.html (user manual UM1974)
#
# A test Makefile sets PROJECT and SRCS, then includes this file. The board
# directory must be named after BOARD.

BOARD          := st-nucleo-f446ze-otg
DEVICE         ?= stm32f446zet6
OPENCM3_TARGET := stm32/f4

BOARD_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
CHIP_DIR  := $(abspath $(BOARD_DIR)/..)

# Stock OpenOCD flashing through the on-board ST-LINK/V2-1 (see ../tools).
FLASH_CMD := $(CHIP_DIR)/tools/flash.sh

# How `make results` reaches the target.
OPENOCD_ARGS := -f $(CHIP_DIR)/tools/stm32f446.cfg

ifneq ($(notdir $(BOARD_DIR)),$(BOARD))
$(error board directory $(notdir $(BOARD_DIR)) is not named after BOARD = $(BOARD))
endif

include $(CHIP_DIR)/../mk/rules.mk
