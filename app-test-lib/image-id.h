/*
 * Identifying a firmware image: the CRC-32 of the image as it sits in
 * flash (the same as the CRC-32 of its .bin, e.g. Python's
 * zlib.crc32()), and 8 hex digits for it. The USB device firmware here
 * reports it as its serial number, so a test can say which build it ran
 * against; the host tests use the CRC for data checks too.
 */
#ifndef IMAGE_ID_H
#define IMAGE_ID_H

#include <stdint.h>

static inline uint32_t image_crc32(const uint8_t *p, uint32_t n)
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
static inline void hex32(uint32_t v, char *out)
{
	for (int i = 7; i >= 0; i--) {
		const uint32_t d = v & 0xFU;

		out[i] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
		v >>= 4;
	}
	out[8] = '\0';
}

#endif
