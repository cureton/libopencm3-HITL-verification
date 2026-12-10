/*
 * The reference mass-storage device (usb-msc), shared with the host tests
 * that read it (usb-host-msc-reference-hardware): IDs, and the generated disk's
 * layout and contents. The data is computed from the block number, not
 * stored, so every run reads the same disk and nothing is preloaded.
 */
#ifndef USB_MSC_H
#define USB_MSC_H

#include <stdint.h>
#include <string.h>

#define MSC_VID	0x1209	/* pid.codes */
#define MSC_PID	0x0002	/* pid.codes test PID */
#define MSC_BLOCKS	16384U	/* 8 MiB of 512-byte blocks */
#define MSC_PART	0xDA	/* MBR partition type: non-FS data */

/* Word i (0..127) of block lba (> 0): distinct for every word on the disk. */
static inline uint32_t msc_word(uint32_t lba, uint32_t i)
{
	uint32_t x = lba * 128U + i;

	x ^= x >> 16;
	x *= 0x7FEB352DU;
	x ^= x >> 15;
	x *= 0x846CA68BU;
	x ^= x >> 16;
	return x;
}

/* Block 0: one partition over blocks 1..MSC_BLOCKS-1, then 0x55AA. */
static inline void msc_mbr(uint8_t *b)
{
	const uint32_t first = 1, count = MSC_BLOCKS - 1;

	memset(b, 0, 512);
	b[446 + 4] = MSC_PART;
	memcpy(&b[446 + 8], &first, 4);
	memcpy(&b[446 + 12], &count, 4);
	b[510] = 0x55;
	b[511] = 0xAA;
}

#endif
