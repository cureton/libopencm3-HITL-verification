# Program the STM32H503 flash (128 KB, 2 banks x 8 sectors x 8 KB) through
# the non-secure flash controller registers. For OpenOCD 0.12, which has no
# stm32h5x flash driver. Usage: h5_program <file.bin>   (written at 0x08000000)

set H5_FLASH_BASE  0x08000000
set H5_FLASH_SIZE  0x20000
set H5_BANK_SIZE   0x10000
set H5_SECTOR_SIZE 0x2000

set H5_NSKEYR 0x40022004
set H5_NSSR   0x40022020
set H5_NSCR   0x40022028
set H5_NSCCR  0x40022030

proc h5_rd {addr} { return [lindex [read_memory $addr 32 1] 0] }
proc h5_wr {addr val} { write_memory $addr 32 [list $val] }

proc h5_wait {} {
	global H5_NSSR
	for {set i 0} {$i < 2000} {incr i} {
		set sr [h5_rd $H5_NSSR]
		# BSY | WBNE | DBNE
		if {($sr & 0xB) == 0} {
			if {$sr & 0x009E0000} {
				error [format "flash error, NSSR=0x%08x" $sr]
			}
			return
		}
		sleep 1
	}
	error "flash busy timeout"
}

proc h5_unlock {} {
	global H5_NSCR H5_NSKEYR H5_NSCCR
	if {[h5_rd $H5_NSCR] & 1} {
		h5_wr $H5_NSKEYR 0x45670123
		h5_wr $H5_NSKEYR 0xCDEF89AB
	}
	if {[h5_rd $H5_NSCR] & 1} { error "flash did not unlock" }
	# Clear EOP and error flags.
	h5_wr $H5_NSCCR 0x009F0000
}

proc h5_erase {start len} {
	global H5_FLASH_BASE H5_BANK_SIZE H5_SECTOR_SIZE H5_NSCR
	set first [expr {($start - $H5_FLASH_BASE) / $H5_SECTOR_SIZE}]
	set last  [expr {($start + $len - 1 - $H5_FLASH_BASE) / $H5_SECTOR_SIZE}]
	set per_bank [expr {$H5_BANK_SIZE / $H5_SECTOR_SIZE}]
	for {set s $first} {$s <= $last} {incr s} {
		set bank [expr {$s / $per_bank}]
		set snb  [expr {$s % $per_bank}]
		# SER | SNB | BKSEL, then STRT
		set cr [expr {(1 << 2) | ($snb << 6) | ($bank << 31)}]
		h5_wr $H5_NSCR $cr
		h5_wr $H5_NSCR [expr {$cr | (1 << 5)}]
		h5_wait
		echo [format "erased bank %d sector %d" $bank $snb]
	}
	h5_wr $H5_NSCR 0
}

proc h5_program {file} {
	global H5_FLASH_BASE H5_FLASH_SIZE H5_NSCR
	set len [file size $file]
	if {$len == 0 || $len > $H5_FLASH_SIZE} { error "bad image size $len" }
	if {$len % 16} { error "image must be a multiple of 16 bytes (flash.sh pads it)" }

	init
	reset halt
	h5_unlock
	h5_erase $H5_FLASH_BASE $len

	# PG: the flash takes 128-bit quad-words; the AHB write stalls while busy.
	h5_wr $H5_NSCR 0x2
	load_image $file $H5_FLASH_BASE bin
	h5_wait
	h5_wr $H5_NSCR 0
	# Lock again.
	h5_wr $H5_NSCR 1

	echo [verify_image $file $H5_FLASH_BASE bin]
	reset run
}
