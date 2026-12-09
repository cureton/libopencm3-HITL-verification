# Shared build rules, included by a board's board.mk, which sets BOARD,
# BOARD_DIR (holding board.h), DEVICE, OPENCM3_TARGET and FLASH_CMD. The test
# Makefile sets PROJECT and SRCS, then includes ../board.mk.

ROOT        := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
OPENCM3_DIR := $(ROOT)/libopencm3
BUILD       := build

$(foreach v,BOARD BOARD_DIR DEVICE OPENCM3_TARGET FLASH_CMD PROJECT SRCS,\
	$(if $($(v)),,$(error $(v) is not set: include the board's board.mk)))

# Build the libopencm3 library for the target first if it isn't there:
# genlink-config.mk looks for it when it is read.
ifeq (,$(wildcard $(OPENCM3_DIR)/lib/libopencm3_$(subst /,,$(OPENCM3_TARGET)).a))
$(info Building libopencm3 for $(OPENCM3_TARGET) ...)
$(shell $(MAKE) -C $(OPENCM3_DIR) TARGETS=$(OPENCM3_TARGET) >&2)
endif

PREFIX  ?= arm-none-eabi-
CC      := $(PREFIX)gcc
CPP     := $(PREFIX)cpp
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

include $(OPENCM3_DIR)/mk/genlink-config.mk

ARCH_FLAGS += -mthumb
CFLAGS  += $(ARCH_FLAGS) -Os -g3 -std=gnu11 -Wall -Wextra -Wshadow \
	   -Wstrict-prototypes -Wmissing-prototypes -ffunction-sections \
	   -fdata-sections -I$(BOARD_DIR) -I.
LDFLAGS += $(ARCH_FLAGS) -nostartfiles --specs=nano.specs -T$(LDSCRIPT) \
	   -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(PROJECT).map
LDLIBS  += -Wl,--start-group -lc -lgcc -lnosys -Wl,--end-group

OBJS := $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.o)))
vpath %.c $(sort $(dir $(SRCS)))

ELF := $(BUILD)/$(PROJECT).elf

all: $(ELF) $(BUILD)/$(PROJECT).bin
	@$(SIZE) $(ELF)

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@

$(ELF): $(OBJS) $(LDSCRIPT) $(LIBDEPS)
	$(CC) $(LDFLAGS) $(OBJS) $(LDLIBS) -o $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD):
	mkdir -p $@

flash: $(BUILD)/$(PROJECT).bin
	$(FLASH_CMD) $<

clean:
	rm -rf $(BUILD) $(LDSCRIPT)

.PHONY: all flash clean
include $(OPENCM3_DIR)/mk/genlink-rules.mk
-include $(OBJS:.o=.d)
