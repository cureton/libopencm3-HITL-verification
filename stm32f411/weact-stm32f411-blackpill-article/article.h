/*
 * Shared by the USB mass-storage test article (usb-msc-article) and the
 * host test that loads and tests it (usb-host-article-selftest): IDs, the
 * generated disk's layout and contents, and the image CRC.
 */
#ifndef ARTICLE_H
#define ARTICLE_H

#include <stdint.h>
#include <string.h>

#define ARTICLE_VID	0x1209	/* pid.codes */
#define ARTICLE_PID	0x0002	/* pid.codes test PID */
#define ARTICLE_BLOCKS	16384U	/* 8 MiB of 512-byte blocks */
#define ARTICLE_PART	0xDA	/* MBR partition type: non-FS data */

/* Word i (0..127) of block lba (> 0): distinct for every word on the disk. */
static inline uint32_t article_word(uint32_t lba, uint32_t i)
{
	uint32_t x = lba * 128U + i;

	x ^= x >> 16;
	x *= 0x7FEB352DU;
	x ^= x >> 15;
	x *= 0x846CA68BU;
	x ^= x >> 16;
	return x;
}

/* Block 0: one partition over blocks 1..ARTICLE_BLOCKS-1, then 0x55AA. */
static inline void article_mbr(uint8_t *b)
{
	const uint32_t first = 1, count = ARTICLE_BLOCKS - 1;

	memset(b, 0, 512);
	b[446 + 4] = ARTICLE_PART;
	memcpy(&b[446 + 8], &first, 4);
	memcpy(&b[446 + 12], &count, 4);
	b[510] = 0x55;
	b[511] = 0xAA;
}

static inline uint32_t article_crc32(const uint8_t *p, uint32_t n)
{
	uint32_t c = 0xFFFFFFFFU;

	while (n--) {
		c ^= *p++;
		for (unsigned k = 0; k < 8; k++) {
			c = (c >> 1) ^ (0xEDB88320U & -(c & 1U));
		}
	}
	return ~c;
}

/* 8 upper-case hex digits and a NUL. */
static inline void article_hex(uint32_t v, char *out)
{
	for (int i = 7; i >= 0; i--) {
		const uint32_t d = v & 0xFU;

		out[i] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
		v >>= 4;
	}
	out[8] = '\0';
}

#endif
