# Shared build rules. A project Makefile sets PROJECT and SRCS, then includes this.

ROOT        := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
OPENCM3_DIR := $(ROOT)/libopencm3
COMMON      := $(ROOT)/common
BUILD       := build
DEVICE      ?= stm32h503cbt6

# Build libopencm3's H5 library first if it isn't there: genlink-config.mk
# looks for it when it is read.
ifeq (,$(wildcard $(OPENCM3_DIR)/lib/libopencm3_stm32h5.a))
$(info Building libopencm3 for stm32/h5 ...)
$(shell $(MAKE) -C $(OPENCM3_DIR) TARGETS=stm32/h5 >&2)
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
	   -fdata-sections -I$(COMMON) -I.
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
	$(ROOT)/tools/flash.sh $<

clean:
	rm -rf $(BUILD) $(LDSCRIPT)

.PHONY: all flash clean
include $(OPENCM3_DIR)/mk/genlink-rules.mk
-include $(OBJS:.o=.d)
