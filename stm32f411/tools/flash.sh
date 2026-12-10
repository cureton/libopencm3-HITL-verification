#!/bin/sh
# Flash a .bin to the STM32F411 at 0x08000000 with OpenOCD and an ST-Link,
# then run it. Usage: tools/flash.sh build/blink.bin   (SWD_KHZ=100 to slow down;
# FLASH_ADDR=0x08004000 for an image behind a bootloader)
set -e
here=$(cd "$(dirname "$0")" && pwd)
bin=${1:?usage: flash.sh file.bin}

exec openocd -c "set SWD_KHZ ${SWD_KHZ:-1000}" -f "$here/stm32f411.cfg" \
	-c "program $bin ${FLASH_ADDR:-0x08000000} verify reset exit"
