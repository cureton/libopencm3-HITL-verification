#!/bin/sh
# Flash a .bin to the STM32F103 at 0x08000000 with OpenOCD and an
# ST-LINK or a CMSIS-DAP probe (PROBE=cmsis-dap), then run it.
# Usage: tools/flash.sh build/blink.bin   (SWD_KHZ=100 to slow down)
set -e
here=$(cd "$(dirname "$0")" && pwd)
bin=${1:?usage: flash.sh file.bin}

exec openocd -c "set SWD_KHZ ${SWD_KHZ:-1000}" -c "set PROBE ${PROBE:-stlink}" \
	-c "set PROBE_SERIAL {${PROBE_SERIAL:-}}" -c "set STLINK_PID {${STLINK_PID:-}}" \
	-f "$here/stm32f103.cfg" -c init -c check_chip \
	-c "program $bin 0x08000000 verify reset exit"
