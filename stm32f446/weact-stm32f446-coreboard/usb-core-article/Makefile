# The F411 article's usb-core-article, built for this board: the F446's
# newer OTG core (3.20a) as the device usb-host-core-selftest tests on the
# F411 rig (../../../stm32f411/weact-stm32f411-blackpill-otg).
ARTICLE := ../../../stm32f411/weact-stm32f411-blackpill-article
PROJECT := usb-core-article
SRCS    := $(ARTICLE)/usb-core-article/main.c
include ../board.mk
# After board.mk, so this board's board.h comes first.
CFLAGS  += -I$(ARTICLE)
