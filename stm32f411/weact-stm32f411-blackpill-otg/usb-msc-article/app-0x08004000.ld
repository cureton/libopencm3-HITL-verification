/*
 * STM32F411CE application behind WeAct's 16 KiB HID bootloader: flash from
 * 0x08004000 (512 KiB - 16 KiB), all 128 KiB of RAM.
 */
MEMORY
{
	rom (rx) : ORIGIN = 0x08004000, LENGTH = 496K
	ram (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

INCLUDE cortex-m-generic.ld
