#!/bin/sh
# Flash a .bin to the STM32F103 at 0x08000000 with OpenOCD and an ST-Link,
# then run it. Usage: tools/flash.sh build/blink.bin   (SWD_KHZ=100 to slow down)
set -e
here=$(cd "$(dirname "$0")" && pwd)
bin=${1:?usage: flash.sh file.bin}

exec openocd -c "set SWD_KHZ ${SWD_KHZ:-1000}" -f "$here/stm32f103.cfg" \
	-c "program $bin 0x08000000 verify reset exit"
