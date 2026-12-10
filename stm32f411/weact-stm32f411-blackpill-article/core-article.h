/*
 * Shared by the USB core test article (usb-core-article) and the host
 * test that tests it (usb-host-core-selftest): IDs, the vendor requests,
 * the statistics block the article reports, and the data patterns.
 *
 * The article is a vendor-class device that uses the parts of
 * libopencm3's USB device API the mass-storage article doesn't: alternate
 * settings, interrupt and isochronous endpoints, endpoint halt and NAK
 * control, multi-packet control transfers in both directions, BOS and
 * Microsoft OS 2.0 descriptors, an interface association, class-specific
 * descriptor bytes, an extra string, and the reset, suspend, resume and
 * SOF callbacks.
 */
#ifndef CORE_ARTICLE_H
#define CORE_ARTICLE_H

#include <stdint.h>

#define CORE_VID		0x1209	/* pid.codes */
#define CORE_PID		0x0003	/* pid.codes test PID */
#define CORE_MAGIC		0x45524F43U	/* "CORE" */

/* Endpoints. Interface 0: bulk loopback. Interface 1 alt 1: periodic. */
#define CORE_EP_BULK_OUT	0x01
#define CORE_EP_BULK_IN		0x81
#define CORE_EP_INT_IN		0x82
#define CORE_EP_ISO_IN		0x83
#define CORE_EP_ISO_OUT		0x03
#define CORE_BULK_MPS		64
#define CORE_INT_MPS		8
#define CORE_ISO_MPS		64

#define CORE_CTRL_BUF		256	/* the article's control buffer */

/* String indices. */
#define CORE_STR_LOOPBACK	4
#define CORE_STR_PERIODIC	5
#define CORE_STR_EXTRA		0x42	/* usbd_register_extra_string() */
#define CORE_EXTRA_TEXT		"Extra string"

/* Class-specific (vendor) descriptor after interface 0: 32 bytes. */
#define CORE_VDESC_TYPE		0x41
#define CORE_VDESC_LEN		32

/*
 * Vendor requests, recipient device. bmRequestType 0xC0 (IN) or 0x40
 * (OUT).
 */
enum core_req {
	/* IN: min(wValue, wLength) bytes of core_pattern(i, wIndex). */
	CORE_REQ_PATTERN = 0x01,
	/* OUT: wLength bytes; the article keeps their length and CRC-32. */
	CORE_REQ_SINK = 0x02,
	/* IN: struct core_stats. */
	CORE_REQ_STATS = 0x03,
	/* OUT, no data: usbd_ep_nak_set(wIndex, wValue). */
	CORE_REQ_NAK = 0x04,
	/* OUT, no data: usbd_ep_stall_set(wIndex, wValue). */
	CORE_REQ_STALL = 0x05,
	/*
	 * IN: wValue bytes of core_pattern(i, wIndex), *len set to wValue
	 * whatever wLength is, as handlers that return a whole descriptor do:
	 * the library must send no more than wLength.
	 */
	CORE_REQ_OVERSIZE = 0x06,
};

/* bMS_VendorCode in the BOS: the Microsoft OS 2.0 descriptor set request. */
#define CORE_MS_VENDOR_CODE	0x20
/* The descriptor set's total length, and the configuration descriptor's. */
#define CORE_MS_SET_LEN		178
#define CORE_CONF_LEN		111

/*
 * The article's counters, all little-endian 32-bit words. Counting starts
 * at power-up; the host compares before and after.
 */
struct core_stats {
	uint32_t magic;			/* CORE_MAGIC */
	uint32_t resets;		/* reset callback */
	uint32_t set_configs;		/* set-config callback */
	uint32_t last_config;		/* its wValue */
	uint32_t altsettings;		/* set-altsetting callback */
	uint32_t last_altsetting;	/* wIndex << 8 | wValue */
	uint32_t suspends;		/* suspend callback */
	uint32_t resumes;		/* resume callback */
	uint32_t sofs;			/* SOF callback */
	uint32_t bulk_pkts;		/* bulk OUT packets echoed */
	uint32_t bulk_bytes;
	uint32_t bulk_echo_fail;	/* usbd_ep_write_packet() refused the echo */
	uint32_t sink_len;		/* last CORE_REQ_SINK: wLength */
	uint32_t sink_crc;		/* and the data's CRC-32 */
	uint32_t max_in_len;		/* largest *len a vendor IN callback got */
	uint32_t int_queued;		/* interrupt IN packets written */
	uint32_t int_done;		/* and completed */
	uint32_t iso_in_queued;		/* isochronous IN packets written */
	uint32_t iso_in_done;		/* and completed */
	uint32_t iso_in_refused;	/* usbd_ep_write_packet() returned 0 */
	uint32_t iso_out_pkts;		/* isochronous OUT packets received */
	uint32_t iso_out_bytes;
	uint32_t iso_out_bad;		/* content didn't match the pattern */
	uint32_t iso_out_last_seq;	/* sequence number of the last one */
	uint32_t txf[3];		/* OTG DIEPTXF1..3: start | depth << 16 */
};

/* Byte i of pattern seed. */
static inline uint8_t core_pattern(uint32_t i, uint32_t seed)
{
	return (uint8_t)(i * 7U + seed * 13U + (i >> 8) + 1U);
}

/*
 * Periodic packets: word 0 is a sequence number, the rest is
 * core_pattern(i, seq). Interrupt packets: seq and the SOF count.
 */

#endif
