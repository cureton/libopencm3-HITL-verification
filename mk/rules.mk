# Shared build rules, included by a board's board.mk, which sets BOARD,
# BOARD_DIR (holding board.h), DEVICE, OPENCM3_TARGET, FLASH_CMD and
# OPENOCD_ARGS. The test Makefile sets PROJECT and SRCS (and RESULTS, the
# variables `make results` prints, if not just `results`), then includes
# ../board.mk.

ROOT        := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
OPENCM3_DIR := $(ROOT)/libopencm3
BUILD       := build

$(foreach v,BOARD BOARD_DIR DEVICE OPENCM3_TARGET FLASH_CMD OPENOCD_ARGS PROJECT SRCS,\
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
	   -fdata-sections -I$(BOARD_DIR) -I. -I$(ROOT)/app-test-lib -I$(ROOT)/oot-drivers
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

# Which debug probe reaches this board. The bench's mk/rig.mk (git-ignored;
# see rig.mk.example) can set, per board, by <board path> (the board
# directory from the top, e.g. stm32f411/weact-stm32f411-blackpill: the
# same board can be in more than one place) or by <board> name:
#   <board path>_PROBE       stlink (the default) or cmsis-dap
#   <board path>_PROBE_SERIAL  the probe's USB serial number, when more
#                            than one probe of the kind is plugged in
#   <board path>_STLINK_PID  which ST-LINK, by USB product ID: for clones
#                            whose serial numbers are unreadable or shared
# PROBE=..., PROBE_SERIAL=... and STLINK_PID=0x... on the command line
# override them. With two or more ST-LINKs and neither a serial nor a
# product ID chosen, flash and results refuse to run rather than reach
# whichever board OpenOCD finds first.
-include $(ROOT)/mk/rig.mk
BOARD_PATH := $(patsubst $(ROOT)/%,%,$(BOARD_DIR))
PROBE      ?= $(or $($(BOARD_PATH)_PROBE),$($(BOARD)_PROBE),stlink)
STLINK_PID ?= $(or $($(BOARD_PATH)_STLINK_PID),$($(BOARD)_STLINK_PID))
PROBE_SERIAL ?= $(or $($(BOARD_PATH)_PROBE_SERIAL),$($(BOARD)_PROBE_SERIAL))

ifeq (,$(filter stlink cmsis-dap,$(PROBE)))
$(error PROBE=$(PROBE): use stlink or cmsis-dap)
endif

probe-check:
ifeq ($(PROBE),stlink)
	@if [ -z "$(STLINK_PID)$(PROBE_SERIAL)" ] && [ "$$(lsusb -d 0483: 2>/dev/null | grep -ci st-link)" -gt 1 ]; then \
		echo "More than one ST-LINK is plugged in: set $(BOARD_PATH)_PROBE_SERIAL or" \
		     "$(BOARD_PATH)_STLINK_PID in mk/rig.mk (or PROBE_SERIAL=/STLINK_PID= on the" \
		     "command line)." >&2; exit 1; fi
endif

flash: $(BUILD)/$(PROJECT).bin probe-check
	PROBE=$(PROBE) PROBE_SERIAL='$(PROBE_SERIAL)' STLINK_PID=$(STLINK_PID) $(FLASH_CMD) $<

# Print the test's results from the running target: gdb attaches through
# OpenOCD (halting the core briefly), prints them and detaches. The commands
# run as a script, so a failed connection stops it with an error.
RESULTS ?= results
GDB     ?= gdb-multiarch

OPENOCD_PROBE := -c 'set PROBE $(PROBE)' -c 'set PROBE_SERIAL {$(PROBE_SERIAL)}' \
		 -c 'set STLINK_PID {$(STLINK_PID)}' $(OPENOCD_ARGS)

results: $(ELF) probe-check
	@openocd $(OPENOCD_PROBE) -c init -c check_chip -c shutdown > $(BUILD)/check.log 2>&1 || \
		{ grep -i 'error\|wrong chip' $(BUILD)/check.log >&2; exit 1; }
	@printf '%s\n' "target extended-remote | openocd -c 'gdb_port pipe; log_output /dev/null' $(OPENOCD_PROBE) -c '[target current] configure -event gdb-detach resume'" \
		"set print pretty on" $(foreach r,$(RESULTS),"print $(r)") detach > $(BUILD)/results.gdb
	@$(GDB) -q -batch -nx -x $(BUILD)/results.gdb $(ELF)

clean:
	rm -rf $(BUILD) $(LDSCRIPT)

.PHONY: all flash results clean probe-check
include $(OPENCM3_DIR)/mk/genlink-rules.mk
-include $(OBJS:.o=.d)
