#!/bin/sh
# Flash a .bin to the STM32H503 at 0x08000000 with OpenOCD 0.12 and an ST-LINK
# or a CMSIS-DAP probe (PROBE=cmsis-dap).
# Usage: tools/flash.sh build/blink.bin      (SWD_KHZ=1000 to go faster)
set -e
here=$(cd "$(dirname "$0")" && pwd)
bin=${1:?usage: flash.sh file.bin}
tmp=$(mktemp --suffix=.bin)
trap 'rm -f "$tmp"' EXIT

# Pad to a whole 16-byte flash word with 0xFF.
cp "$bin" "$tmp"
pad=$(( (16 - $(stat -c %s "$tmp") % 16) % 16 ))
[ "$pad" -gt 0 ] && head -c "$pad" /dev/zero | tr '\0' '\377' >> "$tmp"

exec openocd -c "set SWD_KHZ ${SWD_KHZ:-25}" -c "set PROBE ${PROBE:-stlink}" \
	-c "set PROBE_SERIAL {${PROBE_SERIAL:-}}" -c "set STLINK_PID {${STLINK_PID:-}}" \
	-f "$here/stm32h503.cfg" -c init -c check_chip \
	-f "$here/h5flash.tcl" -c "h5_program $tmp" -c shutdown
