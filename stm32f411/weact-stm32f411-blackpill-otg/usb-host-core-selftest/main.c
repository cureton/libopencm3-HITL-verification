/*
 * USB host test of libopencm3's USB device core, with no PC: this board
 * (OTG FS core as host, see board.h) tests a DUT running usb-core
 * (stm32f411/weact-stm32f411-blackpill/usb-core, see usb-core.h; also
 * built for the WeAct F446) on its USB-C port through an OTG adapter,
 * powered by its VBUS. The host side is register-level code here;
 * the device side is libopencm3's usbd core, standard requests, control
 * state machine, BOS and Microsoft OS 2.0 code and the DWC (otgfs) driver.
 *
 * Each check has its own flag in results.ok (1 = passed); `stage` names
 * where a run stopped. The checks, in order:
 *  - enumeration: 1209:0003, bcdUSB 2.01, class EF/02/01, EP0 64 bytes;
 *    the 111-byte configuration descriptor byte for byte (interface
 *    association, vendor descriptor, alternate settings, endpoints);
 *    strings 1-5, the extra string and the LANGID list, and STALLs for a
 *    string index out of range and for another LANGID;
 *  - SET/GET_CONFIGURATION and GET_STATUS (device, interface, endpoint);
 *  - control transfers: vendor IN of 0 to 256 bytes (with the ZLPs a
 *    short multiple of 64 needs), vendor OUT of 1 to 256 bytes (CRC-32
 *    checked by the DUT), a STALL for an OUT longer than the control
 *    buffer and for an unknown request, each followed by a working one,
 *    and a reply longer than wLength cut to wLength;
 *  - bulk loopback at every length 1..64, then 2000 packets;
 *  - endpoint halt: SET/CLEAR_FEATURE(ENDPOINT_HALT) on each bulk
 *    endpoint (with the data toggle back at DATA0 after), the same from
 *    the application (usbd_ep_stall_set()), and usbd_ep_nak_set() holding
 *    the OUT endpoint off and letting it go;
 *  - alternate settings: SET/GET_INTERFACE and the callback, STALLs for
 *    settings that don't exist; then interrupt IN (100 packets in
 *    sequence), isochronous IN (a packet in at least 95% of 200 frames)
 *    and OUT (200 packets, all received), and all of it again after 3
 *    changes of alternate setting, with each endpoint's TX FIFO where it
 *    was (a leak here soon runs past the FIFO RAM and wedges the DUT);
 *  - SOF callback once per frame, suspend and resume callbacks;
 *  - the BOS descriptor and the Microsoft OS 2.0 descriptor set, whole and
 *    its first 10 bytes;
 *  - SET_CONFIGURATION 0; then, unconfigured, a STALL for configuration
 *    descriptor index 1 (there is one configuration) and for GET/SET_
 *    INTERFACE; then a port reset: the reset callback, a new enumeration
 *    and a working device.
 *
 * The LED stays on when everything passes and flashes quickly when
 * anything fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include "board.h"
#include "image-id.h"
#include "usb-core.h"

/* Field shifts libopencm3 doesn't define for the host registers. */
#define HCCHAR_DAD(a)		(((uint32_t)(a) << 22) & OTG_HCCHAR_DAD_MASK)
#define HCCHAR_EPNUM(e)		(((uint32_t)(e) << 11) & OTG_HCCHAR_EPNUM_MASK)
#define HCTSIZ_PKTCNT(n)	(((uint32_t)(n) << 19) & OTG_HCTSIZ_PKTCNT_MASK)
#define HCTSIZ_DPID_SETUP	OTG_HCTSIZ_DPID_MDATA	/* "MDATA/SETUP" */
#define GNPTXSTS_FSAV(s)	((s) & 0xFFFFU)
#define GRXSTSP_CHNUM(s)	((s) & OTG_GRXSTSP_EPNUM_MASK)	/* host: channel */
#define GRXSTSP_BCNT(s)		(((s) & OTG_GRXSTSP_BCNT_MASK) >> 4)
/* HPRT bits that are cleared (or, for PENA, the port disabled) by writing 1. */
#define HPRT_W1C		(OTG_HPRT_PENA | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG | \
				 OTG_HPRT_POCCHNG)
#define HCINT_ERRORS		(OTG_HCINT_TXERR | OTG_HCINT_DTERR | OTG_HCINT_BBERR | \
				 OTG_HCINT_FRMOR)

enum {
	CH_CTRL_OUT, CH_CTRL_IN, CH_BULK_OUT, CH_BULK_IN, CH_INT_IN, CH_ISO_IN, CH_ISO_OUT
};

#define DEV_ADDR	1
#define CONF_LEN	CORE_CONF_LEN
#define BULK_PACKETS	2000
#define INT_PACKETS	100
#define ISO_FRAMES	200
#define ALT_REPEATS	3	/* few enough that a leak stays inside FIFO RAM */
#define SOF_MS		500
#define FIFO_WORDS	320	/* F411 OTG FS FIFO RAM, 1.25 KiB */
#define MS_SET_LEN	CORE_MS_SET_LEN

/* USB standard requests and features. */
#define REQ_GET_STATUS		0
#define REQ_CLEAR_FEATURE	1
#define REQ_SET_FEATURE		3
#define REQ_SET_ADDRESS		5
#define REQ_GET_DESCRIPTOR	6
#define REQ_GET_CONFIGURATION	8
#define REQ_SET_CONFIGURATION	9
#define REQ_GET_INTERFACE	10
#define REQ_SET_INTERFACE	11
#define FEAT_ENDPOINT_HALT	0

enum stage {
	ST_START, ST_NO_VBUS, ST_CORE_RESET, ST_CONNECT, ST_PORT_ENABLE, ST_DEV_DESC8,
	ST_SET_ADDRESS, ST_DEV_DESC, ST_CONF_DESC, ST_UNKNOWN_DEVICE, ST_STRINGS, ST_SET_CONFIG,
	ST_STATS, ST_GET_STATUS, ST_CTRL_IN, ST_CTRL_OUT, ST_CTRL_STALLS, ST_BULK, ST_HALT,
	ST_APP_STALL, ST_NAK, ST_ALTSETTING, ST_INTERRUPT, ST_ISO_IN, ST_ISO_OUT, ST_ALT_REPEAT,
	ST_SOF, ST_SUSPEND, ST_BOS, ST_MS_OS, ST_CONFIG0, ST_UNCONFIGURED, ST_RESET, ST_DONE
};

enum xfer { X_OK, X_STALL, X_ERROR, X_TIMEOUT };

/* 1 = passed. */
struct checks {
	uint8_t vbus;		/* PA9 sees VBUS */
	uint8_t port;		/* connected, port enabled at full speed */
	uint8_t enumerated;	/* 1209:0003, bcdUSB 2.01, class EF/02/01, EP0 64 */
	uint8_t config_descr;	/* 111 bytes as built, also read 9 and 64 at a time */
	uint8_t strings;	/* 1-5, extra, LANGIDs; bad index and LANGID stall */
	uint8_t set_config;	/* SET/GET_CONFIGURATION, set-config callback */
	uint8_t get_status;	/* device, interface, endpoint: 0 */
	uint8_t ctrl_in;	/* vendor IN 0..256 bytes, with ZLPs */
	uint8_t ctrl_out;	/* vendor OUT 1..256 bytes, CRC-32 on the DUT */
	uint8_t ctrl_too_long;	/* OUT longer than the control buffer: STALL, recovers */
	uint8_t ctrl_unknown;	/* unknown vendor request: STALL, recovers */
	uint8_t ctrl_in_wlength;	/* a reply longer than wLength is cut to it */
	uint8_t bulk;		/* loopback 1..64 bytes, then 2000 packets */
	uint8_t halt_in;	/* ENDPOINT_HALT on 0x81, toggle back to DATA0 */
	uint8_t halt_out;	/* the same on 0x01 */
	uint8_t app_stall;	/* usbd_ep_stall_set() from the application */
	uint8_t nak;		/* usbd_ep_nak_set(): OUT NAKed, then accepted */
	uint8_t altsetting;	/* SET/GET_INTERFACE, callback, bad ones stall */
	uint8_t interrupt_in;	/* 100 packets in sequence, about one per frame */
	uint8_t iso_in;		/* a packet in >= 95% of frames, content right */
	uint8_t iso_out;	/* every packet received, content right */
	uint8_t alt_repeat;	/* the same after 3 changes; TX FIFOs unmoved */
	uint8_t sof;		/* SOF callback once per frame */
	uint8_t suspend_resume;	/* suspend and resume callbacks, works after */
	uint8_t bos;		/* BOS with the Microsoft OS 2.0 platform capability */
	uint8_t ms_os;		/* the descriptor set, byte for byte */
	uint8_t ms_os_short;	/* its first 10 bytes alone */
	uint8_t config0;	/* SET_CONFIGURATION 0 */
	uint8_t conf_index;	/* unconfigured: configuration descriptor 1 stalls */
	uint8_t unconf_iface;	/* unconfigured: GET/SET_INTERFACE stall */
	uint8_t reset;		/* reset callback, enumerates again, works */
};

struct results {
	enum stage stage;
	enum stage failed_stage;	/* a stage that failed but the run went on */
	struct checks ok;
	uint32_t gsnpsid;		/* OTG core ID */
	uint32_t hprt;			/* after the port reset */
	uint32_t speed;			/* 1 full, 2 low */
	uint16_t vid, pid, bcd_usb;
	uint8_t dev_class[3];
	uint8_t mps0;
	uint32_t conf_first_diff;	/* configuration descriptor: offset + 1 */
	char manufacturer[32], product[32], serial[12];
	char str4[12], str5[12], extra[16];
	uint32_t ctrl_in_bad;		/* bit per IN case that failed */
	uint32_t ctrl_out_bad;		/* bit per OUT case that failed */
	uint32_t too_long_result;	/* enum xfer of the over-long OUT */
	uint32_t oversize_got;		/* bytes of a 200-byte reply to wLength 100 */
	uint32_t bulk_bad_len;		/* first loopback length that failed */
	uint32_t bulk_kib_s;		/* loopback, each way */
	uint32_t nak_count;		/* NAKs while the OUT endpoint was held */
	uint32_t int_got, int_seq_gaps, int_ms;
	uint32_t iso_in_data, iso_in_zero, iso_in_err, iso_in_bad, iso_in_seq_gaps;
	uint32_t iso_bad_len;		/* the first bad isochronous IN packet */
	uint8_t iso_bad[16];
	uint32_t iso_out_sent, iso_out_got, iso_out_bad;
	uint32_t repeat_int_got, repeat_iso_data;
	uint32_t txf_before[3];		/* DUT DIEPTXF1..3 before the changes */
	uint32_t txf_after[3];		/* and after: the same if nothing leaks */
	uint32_t txf_end;		/* highest TX FIFO end, in words */
	uint32_t sof_count, sof_ms;
	uint32_t suspends, resumes;
	uint32_t ms_first_diff;		/* descriptor set: offset + 1 */
	uint32_t conf_index_result;	/* enum xfer, | 0x100 * bytes if it answered */
	uint32_t get_iface_result;	/* enum xfer, | 0x100 * (1 + byte) if answered */
	uint32_t set_iface_result;	/* enum xfer */
	uint32_t naks;			/* NAKs retried (all transfers) */
	uint32_t last_hcint;		/* HCINT of the last failed transfer */
	struct core_stats dev;		/* the DUT's last counters */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint8_t buf[512] __attribute__((aligned(4)));
static uint8_t conf[CONF_LEN] __attribute__((aligned(4)));
static uint32_t pid_bulk_out, pid_bulk_in, pid_int;
static uint8_t dev_addr;	/* 0 until SET_ADDRESS succeeds */

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static uint32_t ms_since(uint32_t start)
{
	return cycles_since(start) / (rcc_ahb_frequency / 1000U);
}

static void delay_ms(uint32_t ms)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < ms * (rcc_ahb_frequency / 1000U)) {
		continue;
	}
}

static bool wait_ms(volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t ms)
{
	const uint32_t start = dwt_read_cycle_counter();

	while ((*reg & mask) != want) {
		if (cycles_since(start) > ms * (rcc_ahb_frequency / 1000U)) {
			return false;
		}
	}
	return true;
}

/* ---- Core and port ---- */

static bool core_init(void)
{
	rcc_periph_clock_enable(RCC_OTGFS);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	OTG_FS_GUSBCFG |= OTG_GUSBCFG_PHYSEL;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_AHBIDL, OTG_GRSTCTL_AHBIDL, 100)) {
		return false;
	}
	OTG_FS_GRSTCTL |= OTG_GRSTCTL_CSRST;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_CSRST, 0, 100)) {
		return false;
	}
	delay_ms(1);
	results.gsnpsid = MMIO32(USB_OTG_FS_BASE + 0x040);

	/* Transceiver on, no VBUS sensing (VBUS is ours), forced host mode. */
	OTG_FS_GCCFG = OTG_GCCFG_PWRDWN | OTG_GCCFG_NOVBUSSENS;
	OTG_FS_GUSBCFG = (OTG_FS_GUSBCFG & ~(OTG_GUSBCFG_FDMOD | OTG_GUSBCFG_FHMOD)) |
			 OTG_GUSBCFG_FHMOD;
	if (!wait_ms(&OTG_FS_GINTSTS, OTG_GINTSTS_CMOD, OTG_GINTSTS_CMOD, 200)) {
		return false;
	}
	OTG_FS_PCGCCTL = 0;

	/* Full/low-speed only, 48 MHz PHY clock, 1 ms frames. */
	OTG_FS_HCFG = OTG_HCFG_FSLSS | OTG_HCFG_FSLSPCS_48MHz;
	OTG_FS_HFIR = 48000;

	/* FIFO RAM is 320 words: RX 128, non-periodic TX 96, periodic TX 96. */
	OTG_FS_GRXFSIZ = 128;
	OTG_FS_GNPTXFSIZ = (96U << 16) | 128U;
	OTG_FS_HPTXFSIZ = (96U << 16) | 224U;
	OTG_FS_GRSTCTL = OTG_GRSTCTL_TXFFLSH | OTG_GRSTCTL_TXFNUM_ALL;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_TXFFLSH, 0, 10)) {
		return false;
	}
	OTG_FS_GRSTCTL = OTG_GRSTCTL_RXFFLSH;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_RXFFLSH, 0, 10)) {
		return false;
	}
	for (unsigned ch = 0; ch < 8; ch++) {
		OTG_FS_HCINT(ch) = 0x7FF;
		OTG_FS_HCINTMSK(ch) = 0;
	}
	OTG_FS_GINTSTS = 0xFFFFFFFF;
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PPWR;
	return true;
}

/* Wait for a device (first time), reset the port, check full speed. */
static bool port_up(void)
{
	if (!wait_ms(&OTG_FS_HPRT, OTG_HPRT_PCSTS, OTG_HPRT_PCSTS, 3000)) {
		results.stage = ST_CONNECT;
		return false;
	}
	delay_ms(200);	/* connect debounce (USB 2.0: 100 ms) */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PRST;
	delay_ms(15);
	OTG_FS_HPRT = OTG_FS_HPRT & ~(HPRT_W1C | OTG_HPRT_PRST);
	if (!wait_ms(&OTG_FS_HPRT, OTG_HPRT_PENA, OTG_HPRT_PENA, 200)) {
		results.stage = ST_PORT_ENABLE;
		results.hprt = OTG_FS_HPRT;
		return false;
	}
	results.hprt = OTG_FS_HPRT;
	results.speed = (results.hprt & OTG_HPRT_PSPD_MASK) >> 17;
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG;
	delay_ms(20);	/* reset recovery */
	dev_addr = 0;
	pid_bulk_out = pid_bulk_in = pid_int = OTG_HCTSIZ_DPID_DATA0;
	return results.speed == 1;
}

/* ---- Channels ---- */

static void drain_rx(void)
{
	const uint32_t st = OTG_FS_GRXSTSP;
	const uint32_t n = (GRXSTSP_BCNT(st) + 3) / 4;

	for (uint32_t i = 0; i < n; i++) {
		(void)*OTG_FS_FIFO(0);
	}
}

/* Halt a channel and wait for it, draining the RX FIFO meanwhile. */
static void halt(unsigned ch)
{
	OTG_FS_HCCHAR(ch) |= OTG_HCCHAR_CHDIS | OTG_HCCHAR_CHENA;
	const uint32_t start = dwt_read_cycle_counter();

	while (!(OTG_FS_HCINT(ch) & OTG_HCINT_CHH)) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			drain_rx();
		}
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			break;
		}
	}
	OTG_FS_HCINT(ch) = 0x7FF;
}

static bool periodic_type(uint32_t type)
{
	return type == OTG_HCCHAR_EPTYP_INTERRUPT || type == OTG_HCCHAR_EPTYP_ISOCHRONOUS;
}

/* Periodic channels: run in the next frame (odd if this one is even). */
static uint32_t next_frame(void)
{
	return (OTG_FS_HFNUM & 1U) ? 0 : OTG_HCCHAR_ODDFRM;
}

static void channel_start(unsigned ch, uint8_t ep, bool in, uint32_t type,
			  uint16_t mps, uint32_t size, uint32_t pkts, uint32_t pid)
{
	OTG_FS_HCINT(ch) = 0x7FF;
	OTG_FS_HCTSIZ(ch) = size | HCTSIZ_PKTCNT(pkts) | pid;
	OTG_FS_HCCHAR(ch) = mps | HCCHAR_EPNUM(ep) |
			    (in ? OTG_HCCHAR_EPDIR_IN : OTG_HCCHAR_EPDIR_OUT) |
			    type | HCCHAR_DAD(dev_addr) | OTG_HCCHAR_MCNT_1 |
			    (periodic_type(type) ? next_frame() : 0) | OTG_HCCHAR_CHENA;
}

static void channel_rearm(unsigned ch)
{
	uint32_t c = OTG_FS_HCCHAR(ch) & ~(OTG_HCCHAR_CHDIS | OTG_HCCHAR_ODDFRM);

	if (periodic_type(c & OTG_HCCHAR_EPTYP_MASK)) {
		c |= next_frame();
	}
	OTG_FS_HCCHAR(ch) = c | OTG_HCCHAR_CHENA;
}

static enum xfer status_of(uint32_t hcint)
{
	results.last_hcint = hcint;
	return (hcint & OTG_HCINT_STALL) ? X_STALL : X_ERROR;
}

static void fifo_write(unsigned ch, const void *data, uint32_t len)
{
	const uint8_t *p = data;

	for (uint32_t i = 0; i < len; i += 4) {
		uint32_t w = 0;

		memcpy(&w, p + i, len - i < 4 ? len - i : 4);
		*OTG_FS_FIFO(ch) = w;
	}
}

/*
 * One OUT packet (len <= mps) on a non-periodic channel, retried on NAK
 * for up to a second. *pid in: the PID to send; out: the next one.
 */
static enum xfer xfer_out(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
			  const void *data, uint32_t len, uint32_t *pid)
{
	const uint32_t start = dwt_read_cycle_counter();

	for (;;) {
		channel_start(ch, ep, false, type, mps, len, 1, *pid);
		if (len) {
			while (GNPTXSTS_FSAV(OTG_FS_GNPTXSTS) < (len + 3) / 4) {
				continue;
			}
			fifo_write(ch, data, len);
		}
		uint32_t hcint;

		do {
			hcint = OTG_FS_HCINT(ch);
			if (cycles_since(start) > rcc_ahb_frequency) {	/* 1 s */
				halt(ch);
				results.last_hcint = hcint;
				return X_TIMEOUT;
			}
		} while (!(hcint & (OTG_HCINT_XFRC | OTG_HCINT_NAK | OTG_HCINT_STALL |
				    HCINT_ERRORS)));
		if (hcint & OTG_HCINT_XFRC) {
			*pid = OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_DPID_MASK;
			halt(ch);
			return X_OK;
		}
		halt(ch);
		if (!(hcint & OTG_HCINT_NAK)) {
			return status_of(hcint);
		}
		results.naks++;
	}
}

/*
 * IN transfer of up to len bytes; the count received goes to *got. Ends
 * on a short packet or when len bytes have arrived. NAKs re-arm the
 * channel (periodic channels: halted first, then for the next frame).
 * Gives up after 2 s.
 */
static enum xfer xfer_in(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
			 void *data, uint32_t len, uint32_t *got, uint32_t *pid)
{
	const uint32_t pkts = len ? (len + mps - 1) / mps : 1;
	const uint32_t start = dwt_read_cycle_counter();
	uint8_t *p = data;
	uint32_t n = 0;

	channel_start(ch, ep, true, type, mps, pkts * mps, pkts, *pid);
	for (;;) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			const uint32_t st = OTG_FS_GRXSTSP;
			const uint32_t bcnt = GRXSTSP_BCNT(st);

			if ((st & OTG_GRXSTSP_PKTSTS_MASK) == OTG_GRXSTSP_PKTSTS_IN &&
			    GRXSTSP_CHNUM(st) == ch) {
				for (uint32_t i = 0; i < bcnt; i += 4) {
					const uint32_t w = *OTG_FS_FIFO(0);
					const uint32_t k = bcnt - i < 4 ? bcnt - i : 4;

					if (n + i + k <= len) {
						memcpy(p + n + i, &w, k);
					}
				}
				n += bcnt;
				if (bcnt == mps && (OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_PKTCNT_MASK)) {
					channel_rearm(ch);
				}
			} else {
				for (uint32_t i = 0; i < bcnt; i += 4) {
					(void)*OTG_FS_FIFO(0);
				}
			}
		}
		const uint32_t hcint = OTG_FS_HCINT(ch);

		if (hcint & OTG_HCINT_XFRC) {
			*pid = OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_DPID_MASK;
			halt(ch);
			*got = n > len ? len : n;
			return X_OK;
		}
		if (hcint & OTG_HCINT_NAK) {
			OTG_FS_HCINT(ch) = OTG_HCINT_NAK;
			results.naks++;
			/*
			 * A periodic channel goes on after a NAK: halt it before
			 * enabling it again (RM0383, interrupt IN in slave mode),
			 * or its requests pile up in the periodic request queue
			 * and, now and then, the channel never halts again.
			 */
			if (periodic_type(OTG_FS_HCCHAR(ch) & OTG_HCCHAR_EPTYP_MASK)) {
				halt(ch);
			}
			channel_rearm(ch);
		}
		if (hcint & (OTG_HCINT_STALL | HCINT_ERRORS)) {
			halt(ch);
			*got = n;
			return status_of(hcint);
		}
		if (cycles_since(start) > rcc_ahb_frequency * 2) {
			halt(ch);
			results.last_hcint = hcint;
			*got = n;
			return X_TIMEOUT;
		}
	}
}

/* One isochronous IN transaction in the next frame. */
static enum xfer iso_in(void *data, uint32_t *got)
{
	const uint32_t start = dwt_read_cycle_counter();
	uint32_t n = 0;

	channel_start(CH_ISO_IN, CORE_EP_ISO_IN & 0x0F, true, OTG_HCCHAR_EPTYP_ISOCHRONOUS,
		      CORE_ISO_MPS, CORE_ISO_MPS, 1, OTG_HCTSIZ_DPID_DATA0);
	for (;;) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			const uint32_t st = OTG_FS_GRXSTSP;
			const uint32_t bcnt = GRXSTSP_BCNT(st);

			for (uint32_t i = 0; i < bcnt; i += 4) {
				const uint32_t w = *OTG_FS_FIFO(0);

				if ((st & OTG_GRXSTSP_PKTSTS_MASK) == OTG_GRXSTSP_PKTSTS_IN &&
				    GRXSTSP_CHNUM(st) == CH_ISO_IN && i + 4 <= CORE_ISO_MPS) {
					memcpy((uint8_t *)data + i, &w, 4);
				}
			}
			if ((st & OTG_GRXSTSP_PKTSTS_MASK) == OTG_GRXSTSP_PKTSTS_IN &&
			    GRXSTSP_CHNUM(st) == CH_ISO_IN) {
				n += bcnt;
			}
		}
		const uint32_t hcint = OTG_FS_HCINT(CH_ISO_IN);

		if (hcint & OTG_HCINT_XFRC) {
			halt(CH_ISO_IN);
			*got = n;
			return X_OK;
		}
		if ((hcint & HCINT_ERRORS) || cycles_since(start) > rcc_ahb_frequency / 200) {
			halt(CH_ISO_IN);
			results.last_hcint = hcint;
			*got = n;
			return X_ERROR;
		}
	}
}

/* One isochronous OUT packet in the next frame. */
static enum xfer iso_out(const void *data, uint32_t len)
{
	const uint32_t start = dwt_read_cycle_counter();

	channel_start(CH_ISO_OUT, CORE_EP_ISO_OUT, false, OTG_HCCHAR_EPTYP_ISOCHRONOUS,
		      CORE_ISO_MPS, len, 1, OTG_HCTSIZ_DPID_DATA0);
	while ((OTG_FS_HPTXSTS & OTG_HPTXSTS_PTXFSAVL_MASK) < (len + 3) / 4) {
		continue;
	}
	fifo_write(CH_ISO_OUT, data, len);
	for (;;) {
		const uint32_t hcint = OTG_FS_HCINT(CH_ISO_OUT);

		if (hcint & OTG_HCINT_XFRC) {
			halt(CH_ISO_OUT);
			return X_OK;
		}
		if ((hcint & HCINT_ERRORS) || cycles_since(start) > rcc_ahb_frequency / 200) {
			halt(CH_ISO_OUT);
			results.last_hcint = hcint;
			return X_ERROR;
		}
	}
}

/* ---- Control transfers ---- */

static enum xfer control(uint8_t bm, uint8_t req, uint16_t value, uint16_t index,
			 void *data, uint16_t len, uint32_t *got)
{
	const uint8_t setup[8] = { bm, req, value & 0xFF, value >> 8,
				   index & 0xFF, index >> 8, len & 0xFF, len >> 8 };
	const uint16_t mps = results.mps0 ? results.mps0 : 8;
	uint32_t pid = HCTSIZ_DPID_SETUP;
	uint32_t n = 0, z;
	enum xfer r;

	if (got) {
		*got = 0;
	}
	r = xfer_out(CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, setup, 8, &pid);
	if (r != X_OK) {
		return r;
	}
	pid = OTG_HCTSIZ_DPID_DATA1;
	if (len && (bm & 0x80)) {
		r = xfer_in(CH_CTRL_IN, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, data, len, &n, &pid);
		if (r != X_OK) {
			return r;
		}
		pid = OTG_HCTSIZ_DPID_DATA1;
		r = xfer_out(CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, NULL, 0, &pid);
	} else {
		/* OUT data stage, a packet at a time, then the status stage. */
		for (uint32_t off = 0; off < len; off += mps) {
			const uint32_t k = len - off < mps ? len - off : mps;

			r = xfer_out(CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps,
				     (const uint8_t *)data + off, k, &pid);
			if (r != X_OK) {
				return r;
			}
		}
		pid = OTG_HCTSIZ_DPID_DATA1;
		r = xfer_in(CH_CTRL_IN, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, NULL, 0, &z, &pid);
	}
	if (got) {
		*got = n;
	}
	return r;
}

static enum xfer vendor_in(uint8_t req, uint16_t value, uint16_t index, void *data,
			   uint16_t len, uint32_t *got)
{
	return control(0xC0, req, value, index, data, len, got);
}

static enum xfer vendor_out(uint8_t req, uint16_t value, uint16_t index, const void *data,
			    uint16_t len)
{
	return control(0x40, req, value, index, (void *)data, len, NULL);
}

static bool get_stats(struct core_stats *s)
{
	uint32_t n;

	if (vendor_in(CORE_REQ_STATS, 0, 0, s, sizeof(*s), &n) != X_OK || n != sizeof(*s) ||
	    s->magic != CORE_MAGIC) {
		return false;
	}
	memcpy((void *)&results.dev, s, sizeof(*s));
	return true;
}

/* GET_STATUS: the 16-bit status, or -1. */
static int32_t get_status(uint8_t recipient, uint16_t index)
{
	uint8_t s[2];
	uint32_t n;

	if (control(0x80 | recipient, REQ_GET_STATUS, 0, index, s, 2, &n) != X_OK || n != 2) {
		return -1;
	}
	return s[0] | s[1] << 8;
}

static enum xfer get_interface(uint16_t iface, uint32_t *alt)
{
	uint8_t a = 0xFF;
	uint32_t n;
	const enum xfer r = control(0x81, REQ_GET_INTERFACE, 0, iface, &a, 1, &n);

	*alt = (r == X_OK && n == 1) ? a : 0xFFFFFFFFU;
	return r;
}

static enum xfer set_interface(uint16_t iface, uint16_t alt)
{
	const enum xfer r = control(0x01, REQ_SET_INTERFACE, alt, iface, NULL, 0, NULL);

	if (r == X_OK && iface == 1) {
		pid_int = OTG_HCTSIZ_DPID_DATA0;
	}
	return r;
}

/* String descriptor as ASCII; X_OK and the text, or the failure. */
static enum xfer get_string(uint8_t index, uint16_t langid, volatile char *out, unsigned size)
{
	uint8_t s[64];
	uint32_t n;
	const enum xfer r = control(0x80, REQ_GET_DESCRIPTOR, 0x0300 | index, langid, s,
				    sizeof(s), &n);

	if (r != X_OK) {
		return r;
	}
	if (n < 2 || s[1] != 3 || s[0] != n) {
		return X_ERROR;
	}
	unsigned k = 0;

	for (unsigned i = 2; i + 1 < n && k + 1 < size; i += 2) {
		out[k++] = (s[i + 1] || s[i] < 0x20 || s[i] > 0x7E) ? '?' : (char)s[i];
	}
	out[k] = '\0';
	return X_OK;
}

/* ---- Enumeration and descriptors ---- */

static bool enumerate(void)
{
	uint8_t d[18];
	uint32_t n;

	results.stage = ST_DEV_DESC8;
	results.mps0 = 8;
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0100, 0, d, 8, &n) != X_OK || n < 8) {
		return false;
	}
	results.mps0 = d[7];

	results.stage = ST_SET_ADDRESS;
	if (control(0x00, REQ_SET_ADDRESS, DEV_ADDR, 0, NULL, 0, NULL) != X_OK) {
		return false;
	}
	dev_addr = DEV_ADDR;
	delay_ms(10);

	results.stage = ST_DEV_DESC;
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0100, 0, d, 18, &n) != X_OK || n != 18 ||
	    d[1] != 1) {
		return false;
	}
	results.bcd_usb = d[2] | d[3] << 8;
	results.dev_class[0] = d[4];
	results.dev_class[1] = d[5];
	results.dev_class[2] = d[6];
	results.vid = d[8] | d[9] << 8;
	results.pid = d[10] | d[11] << 8;
	if (results.vid != CORE_VID || results.pid != CORE_PID) {
		results.stage = ST_UNKNOWN_DEVICE;
		return false;
	}
	return true;
}

static void put7(uint8_t *p, uint8_t ep, uint8_t attr, uint8_t mps, uint8_t interval)
{
	const uint8_t e[7] = { 7, 5, ep, attr, mps, 0, interval };

	memcpy(p, e, 7);
}

/* The DUT's configuration descriptor, as it should come back. */
static void expected_config(uint8_t *e)
{
	static const uint8_t head[] = {
		9, 2, CONF_LEN, 0, 2, 1, 0, 0x80, 0x32,		/* configuration */
		8, 11, 0, 1, 0xFF, 0, 0, CORE_STR_LOOPBACK,	/* association */
		9, 4, 0, 0, 2, 0xFF, 0, 0, CORE_STR_LOOPBACK,	/* interface 0 */
	};
	uint8_t *p = e;

	memcpy(p, head, sizeof(head));
	p += sizeof(head);
	p[0] = CORE_VDESC_LEN;
	p[1] = CORE_VDESC_TYPE;
	for (unsigned i = 2; i < CORE_VDESC_LEN; i++) {
		p[i] = core_pattern(i, CORE_VDESC_TYPE);
	}
	p += CORE_VDESC_LEN;
	put7(p, CORE_EP_BULK_OUT, 2, CORE_BULK_MPS, 0);
	p += 7;
	put7(p, CORE_EP_BULK_IN, 2, CORE_BULK_MPS, 0);
	p += 7;
	static const uint8_t alt0[] = { 9, 4, 1, 0, 0, 0xFF, 0, 0, CORE_STR_PERIODIC };
	static const uint8_t alt1[] = { 9, 4, 1, 1, 3, 0xFF, 0, 0, CORE_STR_PERIODIC };

	memcpy(p, alt0, 9);
	p += 9;
	memcpy(p, alt1, 9);
	p += 9;
	put7(p, CORE_EP_INT_IN, 3, CORE_INT_MPS, 1);
	p += 7;
	put7(p, CORE_EP_ISO_IN, 1, CORE_ISO_MPS, 1);
	p += 7;
	put7(p, CORE_EP_ISO_OUT, 1, CORE_ISO_MPS, 1);
}

static uint32_t first_diff(const uint8_t *a, const uint8_t *b, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		if (a[i] != b[i]) {
			return i + 1;
		}
	}
	return 0;
}

static bool descriptor_checks(void)
{
	uint32_t n;

	results.ok.enumerated = results.bcd_usb == 0x0201 && results.dev_class[0] == 0xEF &&
				results.dev_class[1] == 0x02 && results.dev_class[2] == 0x01 &&
				results.mps0 == 64;

	/* Header alone, all of it, then 64 bytes (exactly one packet, no ZLP). */
	results.stage = ST_CONF_DESC;
	uint8_t e[CONF_LEN];

	expected_config(e);
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0200, 0, conf, 9, &n) != X_OK || n != 9) {
		return false;
	}
	bool ok = (conf[2] | conf[3] << 8) == CONF_LEN;

	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0200, 0, conf, CONF_LEN, &n) != X_OK) {
		return false;
	}
	results.conf_first_diff = n == CONF_LEN ? first_diff(conf, e, CONF_LEN) : 0xFFFF;
	ok = ok && !results.conf_first_diff;
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0200, 0, buf, 64, &n) != X_OK) {
		return false;
	}
	results.ok.config_descr = ok && n == 64 && memcmp(buf, e, 64) == 0;

	/* Strings. */
	results.stage = ST_STRINGS;
	ok = control(0x80, REQ_GET_DESCRIPTOR, 0x0300, 0, buf, 255, &n) == X_OK && n == 4 &&
	     buf[0] == 4 && buf[1] == 3 && buf[2] == 0x09 && buf[3] == 0x04;
	ok = get_string(1, 0x0409, results.manufacturer, sizeof(results.manufacturer)) == X_OK &&
	     ok;
	ok = get_string(2, 0x0409, results.product, sizeof(results.product)) == X_OK && ok;
	ok = get_string(3, 0x0409, results.serial, sizeof(results.serial)) == X_OK && ok;
	ok = get_string(CORE_STR_LOOPBACK, 0x0409, results.str4, sizeof(results.str4)) == X_OK &&
	     ok;
	ok = get_string(CORE_STR_PERIODIC, 0x0409, results.str5, sizeof(results.str5)) == X_OK &&
	     ok;
	ok = get_string(CORE_STR_EXTRA, 0x0409, results.extra, sizeof(results.extra)) == X_OK &&
	     ok;
	ok = ok && strcmp((const char *)results.product, "USB core test") == 0 &&
	     strcmp((const char *)results.str4, "Loopback") == 0 &&
	     strcmp((const char *)results.str5, "Periodic") == 0 &&
	     strcmp((const char *)results.extra, CORE_EXTRA_TEXT) == 0;

	char t[8];

	ok = get_string(6, 0x0409, t, sizeof(t)) == X_STALL && ok;	/* out of range */
	ok = get_string(1, 0x0407, t, sizeof(t)) == X_STALL && ok;	/* German */
	results.ok.strings = ok;
	return true;
}

/* ---- Tests ---- */

static bool config_tests(void)
{
	struct core_stats s0, s1;
	uint32_t n;
	uint8_t c = 0xFF;

	results.stage = ST_SET_CONFIG;
	if (control(0x00, REQ_SET_CONFIGURATION, 1, 0, NULL, 0, NULL) != X_OK) {
		return false;
	}
	results.stage = ST_STATS;
	if (!get_stats(&s0)) {
		return false;
	}
	results.ok.set_config = control(0x80, REQ_GET_CONFIGURATION, 0, 0, &c, 1, &n) == X_OK &&
				n == 1 && c == 1 && s0.last_config == 1 && s0.set_configs >= 1;

	/* SET_CONFIGURATION again: the callback runs again. */
	if (control(0x00, REQ_SET_CONFIGURATION, 1, 0, NULL, 0, NULL) != X_OK || !get_stats(&s1)) {
		return false;
	}
	results.ok.set_config = results.ok.set_config && s1.set_configs == s0.set_configs + 1;

	results.stage = ST_GET_STATUS;
	results.ok.get_status = get_status(0, 0) == 0 && get_status(1, 0) == 0 &&
				get_status(1, 1) == 0 && get_status(2, CORE_EP_BULK_IN) == 0 &&
				get_status(2, CORE_EP_BULK_OUT) == 0;
	return true;
}

static bool pattern_ok(const uint8_t *p, uint32_t n, uint32_t seed)
{
	for (uint32_t i = 0; i < n; i++) {
		if (p[i] != core_pattern(i, seed)) {
			return false;
		}
	}
	return true;
}

static bool control_tests(void)
{
	static const struct {
		uint16_t value, length;
	} in_cases[] = {
		{ 0, 16 }, { 1, 1 }, { 63, 63 }, { 64, 64 }, { 64, 255 }, { 65, 65 },
		{ 128, 255 }, { 200, 200 }, { 256, 256 }, { 256, 300 },
	};
	static const uint16_t out_cases[] = { 1, 63, 64, 65, 128, 200, 256 };
	struct core_stats s;
	uint32_t n;

	results.stage = ST_CTRL_IN;
	for (unsigned i = 0; i < sizeof(in_cases) / sizeof(in_cases[0]); i++) {
		const uint16_t v = in_cases[i].value, l = in_cases[i].length;
		const uint32_t want = v < l ? (v < CORE_CTRL_BUF ? v : CORE_CTRL_BUF) : l;

		memset(buf, 0, sizeof(buf));
		if (vendor_in(CORE_REQ_PATTERN, v, i, buf, l, &n) != X_OK || n != want ||
		    !pattern_ok(buf, n, i)) {
			results.ctrl_in_bad |= 1U << i;
		}
	}
	results.ok.ctrl_in = !results.ctrl_in_bad;

	results.stage = ST_CTRL_OUT;
	for (unsigned i = 0; i < sizeof(out_cases) / sizeof(out_cases[0]); i++) {
		const uint16_t l = out_cases[i];

		for (uint32_t k = 0; k < l; k++) {
			buf[k] = core_pattern(k, l);
		}
		if (vendor_out(CORE_REQ_SINK, 0, 0, buf, l) != X_OK || !get_stats(&s) ||
		    s.sink_len != l || s.sink_crc != image_crc32(buf, l)) {
			results.ctrl_out_bad |= 1U << i;
		}
	}
	results.ok.ctrl_out = !results.ctrl_out_bad;

	/* STALLs, each followed by a request that must work. */
	results.stage = ST_CTRL_STALLS;
	memset(buf, 0x5A, CORE_CTRL_BUF + 44);
	results.too_long_result = vendor_out(CORE_REQ_SINK, 0, 0, buf, CORE_CTRL_BUF + 44);
	results.ok.ctrl_too_long =
		results.too_long_result == X_STALL &&
		vendor_in(CORE_REQ_PATTERN, 16, 7, buf, 16, &n) == X_OK && n == 16 &&
		pattern_ok(buf, 16, 7);
	results.ok.ctrl_unknown =
		vendor_in(0x7F, 0, 0, buf, 8, &n) == X_STALL &&
		vendor_out(0x7F, 0, 0, NULL, 0) == X_STALL &&
		vendor_in(CORE_REQ_PATTERN, 16, 8, buf, 16, &n) == X_OK && n == 16 &&
		pattern_ok(buf, 16, 8);

	/*
	 * A handler that replies with more than wLength (*len = the whole
	 * thing): exactly wLength must come, then a request that works.
	 */
	memset(buf, 0, sizeof(buf));
	bool ok = vendor_in(CORE_REQ_OVERSIZE, 200, 11, buf, 100, &n) == X_OK;

	results.oversize_got = n;
	ok = ok && n == 100 && pattern_ok(buf, 100, 11);
	ok = ok && vendor_in(CORE_REQ_OVERSIZE, 64, 12, buf, 10, &n) == X_OK && n == 10 &&
	     pattern_ok(buf, 10, 12);
	results.ok.ctrl_in_wlength = ok && vendor_in(CORE_REQ_PATTERN, 16, 13, buf, 16, &n) == X_OK &&
				     n == 16 && pattern_ok(buf, 16, 13);
	return true;
}

/* One bulk packet out and back. */
static bool loop(const uint8_t *out, uint32_t len)
{
	uint8_t in[CORE_BULK_MPS] __attribute__((aligned(4)));
	uint32_t n;

	if (xfer_out(CH_BULK_OUT, CORE_EP_BULK_OUT, OTG_HCCHAR_EPTYP_BULK, CORE_BULK_MPS, out, len,
		     &pid_bulk_out) != X_OK) {
		return false;
	}
	if (xfer_in(CH_BULK_IN, CORE_EP_BULK_IN & 0x0F, OTG_HCCHAR_EPTYP_BULK, CORE_BULK_MPS, in,
		    CORE_BULK_MPS, &n, &pid_bulk_in) != X_OK) {
		return false;
	}
	return n == len && memcmp(in, out, len) == 0;
}

static bool loop_seed(uint32_t len, uint32_t seed)
{
	uint8_t p[CORE_BULK_MPS] __attribute__((aligned(4)));

	for (uint32_t i = 0; i < len; i++) {
		p[i] = core_pattern(i, seed);
	}
	return loop(p, len);
}

static bool bulk_tests(void)
{
	struct core_stats s0, s1;

	results.stage = ST_BULK;
	if (!get_stats(&s0)) {
		return false;
	}
	for (uint32_t len = 1; len <= CORE_BULK_MPS; len++) {
		if (!loop_seed(len, len) && !results.bulk_bad_len) {
			results.bulk_bad_len = len;
		}
	}
	const uint32_t start = dwt_read_cycle_counter();
	bool ok = !results.bulk_bad_len;

	for (uint32_t i = 0; i < BULK_PACKETS && ok; i++) {
		ok = loop_seed(CORE_BULK_MPS, i);
	}
	const uint32_t cycles = cycles_since(start);

	results.bulk_kib_s = (uint32_t)((uint64_t)BULK_PACKETS * CORE_BULK_MPS / 1024 *
					rcc_ahb_frequency / cycles);
	if (!get_stats(&s1)) {
		return false;
	}
	results.ok.bulk = ok && s1.bulk_pkts - s0.bulk_pkts == CORE_BULK_MPS + BULK_PACKETS &&
			  s1.bulk_echo_fail == s0.bulk_echo_fail;
	return true;
}

static enum xfer bulk_in_once(void)
{
	uint8_t in[CORE_BULK_MPS] __attribute__((aligned(4)));
	uint32_t n;

	return xfer_in(CH_BULK_IN, CORE_EP_BULK_IN & 0x0F, OTG_HCCHAR_EPTYP_BULK, CORE_BULK_MPS,
		       in, CORE_BULK_MPS, &n, &pid_bulk_in);
}

/* Bring a toggle to DATA1 (one loopback flips both), so a reset shows. */
static bool to_data1(const uint32_t *pid)
{
	return *pid == OTG_HCTSIZ_DPID_DATA1 || loop_seed(8, 0x77);
}

static bool halt_tests(void)
{
	uint8_t p[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
	bool ok;

	/*
	 * Each starts with the toggle concerned at DATA1: after the halt is
	 * cleared it must be back at DATA0 on both sides.
	 */
	results.stage = ST_HALT;
	ok = to_data1(&pid_bulk_in) &&
	     control(0x02, REQ_SET_FEATURE, FEAT_ENDPOINT_HALT, CORE_EP_BULK_IN, NULL, 0, NULL) ==
		     X_OK &&
	     get_status(2, CORE_EP_BULK_IN) == 1 && bulk_in_once() == X_STALL &&
	     control(0x02, REQ_CLEAR_FEATURE, FEAT_ENDPOINT_HALT, CORE_EP_BULK_IN, NULL, 0, NULL) ==
		     X_OK &&
	     get_status(2, CORE_EP_BULK_IN) == 0;
	pid_bulk_in = OTG_HCTSIZ_DPID_DATA0;
	results.ok.halt_in = loop(p, 8) && ok;

	ok = to_data1(&pid_bulk_out) &&
	     control(0x02, REQ_SET_FEATURE, FEAT_ENDPOINT_HALT, CORE_EP_BULK_OUT, NULL, 0, NULL) ==
		     X_OK &&
	     get_status(2, CORE_EP_BULK_OUT) == 1 &&
	     xfer_out(CH_BULK_OUT, CORE_EP_BULK_OUT, OTG_HCCHAR_EPTYP_BULK, CORE_BULK_MPS, p, 8,
		      &pid_bulk_out) == X_STALL &&
	     control(0x02, REQ_CLEAR_FEATURE, FEAT_ENDPOINT_HALT, CORE_EP_BULK_OUT, NULL, 0,
		     NULL) == X_OK &&
	     get_status(2, CORE_EP_BULK_OUT) == 0;
	pid_bulk_out = OTG_HCTSIZ_DPID_DATA0;
	p[0] = 0x22;
	results.ok.halt_out = loop(p, 8) && ok;

	results.stage = ST_APP_STALL;
	ok = to_data1(&pid_bulk_in) &&
	     vendor_out(CORE_REQ_STALL, 1, CORE_EP_BULK_IN, NULL, 0) == X_OK &&
	     get_status(2, CORE_EP_BULK_IN) == 1 && bulk_in_once() == X_STALL &&
	     vendor_out(CORE_REQ_STALL, 0, CORE_EP_BULK_IN, NULL, 0) == X_OK &&
	     get_status(2, CORE_EP_BULK_IN) == 0;
	pid_bulk_in = OTG_HCTSIZ_DPID_DATA0;
	p[0] = 0x2A;
	results.ok.app_stall = loop(p, 8) && ok;

	/* NAK: the OUT is held off (the host gives up after 1 s), then goes. */
	results.stage = ST_NAK;
	p[0] = 0x33;
	ok = vendor_out(CORE_REQ_NAK, 1, CORE_EP_BULK_OUT, NULL, 0) == X_OK;
	const uint32_t naks = results.naks;

	ok = ok && xfer_out(CH_BULK_OUT, CORE_EP_BULK_OUT, OTG_HCCHAR_EPTYP_BULK, CORE_BULK_MPS, p,
			    8, &pid_bulk_out) == X_TIMEOUT;
	results.nak_count = results.naks - naks;
	ok = ok && vendor_out(CORE_REQ_NAK, 0, CORE_EP_BULK_OUT, NULL, 0) == X_OK;
	results.ok.nak = ok && results.nak_count >= 100 && loop(p, 8);
	return true;
}

/* Interrupt IN: count packets, check the sequence. */
static void read_interrupt(uint32_t count, volatile uint32_t *got, volatile uint32_t *gaps)
{
	uint32_t last = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t p[2], n;

		if (xfer_in(CH_INT_IN, CORE_EP_INT_IN & 0x0F, OTG_HCCHAR_EPTYP_INTERRUPT,
			    CORE_INT_MPS, p, sizeof(p), &n, &pid_int) != X_OK || n != sizeof(p)) {
			return;
		}
		if (*got && p[0] != last + 1) {
			(*gaps)++;
		}
		last = p[0];
		(*got)++;
	}
}

/* Isochronous IN over a number of frames: packets with data. */
static uint32_t read_iso(uint32_t frames, bool record)
{
	uint8_t b[CORE_ISO_MPS] __attribute__((aligned(4)));
	uint32_t data = 0, last = 0;

	for (uint32_t f = 0; f < frames; f++) {
		uint32_t n;

		if (iso_in(b, &n) != X_OK) {
			if (record) {
				results.iso_in_err++;
			}
			continue;
		}
		if (n == 0) {
			if (record) {
				results.iso_in_zero++;
			}
			continue;
		}
		uint32_t seq;

		memcpy(&seq, b, 4);
		bool ok = n == CORE_ISO_MPS;

		for (uint32_t i = 4; i < n && ok; i++) {
			ok = b[i] == core_pattern(i, seq);
		}
		if (record) {
			if (!ok && !results.iso_in_bad++) {
				results.iso_bad_len = n;
				memcpy((void *)results.iso_bad, b, sizeof(results.iso_bad));
			}
			if (data && seq != last + 1) {
				results.iso_in_seq_gaps++;
			}
		}
		last = seq;
		data++;
	}
	return data;
}

static uint32_t txf_end(const struct core_stats *s)
{
	uint32_t end = 0;

	for (unsigned i = 0; i < 3; i++) {
		const uint32_t e = (s->txf[i] & 0xFFFF) + (s->txf[i] >> 16);

		if (e > end) {
			end = e;
		}
	}
	return end;
}

static bool periodic_tests(void)
{
	struct core_stats s0, s1;
	uint32_t alt;

	results.stage = ST_ALTSETTING;
	if (!get_stats(&s0)) {
		return false;
	}
	bool ok = get_interface(1, &alt) == X_OK && alt == 0 &&
		  get_interface(0, &alt) == X_OK && alt == 0;

	ok = set_interface(1, 1) == X_OK && ok;
	ok = get_interface(1, &alt) == X_OK && alt == 1 && ok;
	if (!get_stats(&s1)) {
		return false;
	}
	ok = ok && s1.altsettings == s0.altsettings + 1 && s1.last_altsetting == 0x0101;
	ok = set_interface(0, 1) == X_STALL && ok;	/* interface 0 has one setting */
	ok = set_interface(1, 2) == X_STALL && ok;	/* interface 1 has two */
	ok = set_interface(2, 0) == X_STALL && ok;	/* no interface 2 */
	results.ok.altsetting = ok && get_interface(1, &alt) == X_OK && alt == 1;

	results.stage = ST_INTERRUPT;
	uint32_t start = dwt_read_cycle_counter();

	read_interrupt(INT_PACKETS, &results.int_got, &results.int_seq_gaps);
	results.int_ms = ms_since(start);
	results.ok.interrupt_in = results.int_got == INT_PACKETS && !results.int_seq_gaps &&
				  results.int_ms <= INT_PACKETS * 2;

	results.stage = ST_ISO_IN;
	results.iso_in_data = read_iso(ISO_FRAMES, true);
	results.ok.iso_in = results.iso_in_data >= ISO_FRAMES * 95 / 100 && !results.iso_in_bad &&
			    !results.iso_in_seq_gaps;

	results.stage = ST_ISO_OUT;
	if (!get_stats(&s0)) {
		return false;
	}
	for (uint32_t seq = 0; seq < ISO_FRAMES; seq++) {
		uint8_t b[CORE_ISO_MPS] __attribute__((aligned(4)));

		memcpy(b, &seq, 4);
		for (uint32_t i = 4; i < CORE_ISO_MPS; i++) {
			b[i] = core_pattern(i, seq);
		}
		if (iso_out(b, CORE_ISO_MPS) == X_OK) {
			results.iso_out_sent++;
		}
	}
	delay_ms(5);
	if (!get_stats(&s1)) {
		return false;
	}
	results.iso_out_got = s1.iso_out_pkts - s0.iso_out_pkts;
	results.iso_out_bad = s1.iso_out_bad - s0.iso_out_bad;
	results.ok.iso_out = results.iso_out_sent == ISO_FRAMES &&
			     results.iso_out_got == ISO_FRAMES && !results.iso_out_bad &&
			     s1.iso_out_last_seq == ISO_FRAMES - 1;

	/*
	 * Alternate setting 0 and 1 again, then the same tests: each endpoint's
	 * TX FIFO must stay where it was (and inside the FIFO RAM).
	 */
	results.stage = ST_ALT_REPEAT;
	if (!get_stats(&s0)) {
		return false;
	}
	memcpy((void *)results.txf_before, s0.txf, sizeof(s0.txf));
	ok = true;
	for (unsigned i = 0; i < ALT_REPEATS && ok; i++) {
		ok = set_interface(1, 0) == X_OK && set_interface(1, 1) == X_OK;
	}
	uint32_t gaps = 0;

	read_interrupt(10, &results.repeat_int_got, &gaps);
	results.repeat_iso_data = read_iso(20, false);
	if (!get_stats(&s1)) {
		return false;
	}
	results.txf_end = txf_end(&s1);
	memcpy((void *)results.txf_after, s1.txf, sizeof(s1.txf));
	results.ok.alt_repeat = ok && results.repeat_int_got == 10 && !gaps &&
				memcmp(s0.txf, s1.txf, sizeof(s0.txf)) == 0 &&
				results.repeat_iso_data >= 19 && results.txf_end <= FIFO_WORDS;

	return set_interface(1, 0) == X_OK;
}

static bool bus_tests(void)
{
	struct core_stats s0, s1;

	/* SOF: the callback count against the time between two reads. */
	results.stage = ST_SOF;
	if (!get_stats(&s0)) {
		return false;
	}
	const uint32_t start = dwt_read_cycle_counter();

	delay_ms(SOF_MS);
	if (!get_stats(&s1)) {
		return false;
	}
	results.sof_ms = ms_since(start);
	results.sof_count = s1.sofs - s0.sofs;
	results.ok.sof = results.sof_count + 3 >= results.sof_ms &&
			 results.sof_count <= results.sof_ms + 3;

	/* Suspend (no SOFs) for 30 ms, then resume signalling for 20 ms. */
	results.stage = ST_SUSPEND;
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PSUSP;
	delay_ms(30);
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PRES;
	delay_ms(20);
	OTG_FS_HPRT = OTG_FS_HPRT & ~(HPRT_W1C | OTG_HPRT_PRES);
	delay_ms(10);
	if (!get_stats(&s1)) {
		return false;
	}
	results.suspends = s1.suspends - s0.suspends;
	results.resumes = s1.resumes - s0.resumes;
	results.ok.suspend_resume = results.suspends >= 1 && results.resumes >= 1 &&
				    loop_seed(CORE_BULK_MPS, 99);
	return true;
}

/* The Microsoft OS 2.0 descriptor set as it should come back. */
static void expected_ms_set(uint8_t *e)
{
	static const char name[] = "DeviceInterfaceGUIDs";
	static const char guid[] = "{6A1F6E4D-3C2B-4E5A-9F10-2B7C8D9E0A41}";
	static const uint8_t head[] = {
		10, 0, 0, 0, 0x00, 0x00, 0x03, 0x06, MS_SET_LEN, 0,	/* set */
		8, 0, 1, 0, 0, 0, MS_SET_LEN - 10, 0,			/* configuration */
		8, 0, 2, 0, 0, 0, MS_SET_LEN - 18, 0,			/* function */
		20, 0, 3, 0, 'W', 'I', 'N', 'U', 'S', 'B', 0, 0,	/* compatible ID */
		0, 0, 0, 0, 0, 0, 0, 0,
		132, 0, 4, 0, 7, 0, 42, 0,				/* registry */
	};
	uint8_t *p = e;

	memcpy(p, head, sizeof(head));
	p += sizeof(head);
	for (unsigned i = 0; i < sizeof(name); i++) {	/* with its NUL */
		*p++ = name[i];
		*p++ = 0;
	}
	*p++ = 80;
	*p++ = 0;
	memset(p, 0, 80);
	for (unsigned i = 0; i < sizeof(guid) - 1; i++) {
		p[2 * i] = guid[i];
	}
}

static bool descriptor_tests(void)
{
	static const uint8_t ms_uuid[16] = {
		0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
		0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
	};
	uint8_t d[64];
	uint32_t n;

	results.stage = ST_BOS;
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0F00, 0, d, 5, &n) != X_OK || n != 5) {
		return false;
	}
	const uint16_t total = d[2] | d[3] << 8;

	if (total != 33 || d[1] != 15 || d[4] != 1) {
		return true;
	}
	if (control(0x80, REQ_GET_DESCRIPTOR, 0x0F00, 0, d, total, &n) != X_OK || n != total) {
		return false;
	}
	results.ok.bos = d[5] == 28 && d[6] == 16 && d[7] == 5 &&
			 memcmp(&d[9], ms_uuid, 16) == 0 &&
			 (d[25] | d[26] << 8 | d[27] << 16 | (uint32_t)d[28] << 24) == 0x06030000 &&
			 (d[29] | d[30] << 8) == MS_SET_LEN && d[31] == CORE_MS_VENDOR_CODE;

	results.stage = ST_MS_OS;
	uint8_t e[MS_SET_LEN];

	expected_ms_set(e);
	memset(buf, 0, sizeof(buf));
	if (vendor_in(CORE_MS_VENDOR_CODE, 0, 7, buf, MS_SET_LEN, &n) != X_OK) {
		return false;
	}
	results.ms_first_diff = n == MS_SET_LEN ? first_diff(buf, e, MS_SET_LEN) : 0xFFFF;
	results.ok.ms_os = !results.ms_first_diff;

	memset(buf, 0, sizeof(buf));
	results.ok.ms_os_short = vendor_in(CORE_MS_VENDOR_CODE, 0, 7, buf, 10, &n) == X_OK &&
				 n == 10 && memcmp(buf, e, 10) == 0 &&
				 vendor_in(CORE_REQ_PATTERN, 16, 10, buf, 16, &n) == X_OK &&
				 n == 16 && pattern_ok(buf, 16, 10);
	return true;
}

/* Last: these can upset the DUT. Then a port reset brings it back. */
static bool unconfigured_tests(void)
{
	struct core_stats s0, s1;
	uint8_t c = 0xFF;
	uint32_t n, alt;
	enum xfer r;

	results.stage = ST_CONFIG0;
	if (control(0x00, REQ_SET_CONFIGURATION, 0, 0, NULL, 0, NULL) != X_OK) {
		return false;
	}
	results.ok.config0 = control(0x80, REQ_GET_CONFIGURATION, 0, 0, &c, 1, &n) == X_OK &&
			     n == 1 && c == 0 && get_stats(&s0) && s0.last_config == 0;

	results.stage = ST_UNCONFIGURED;
	r = control(0x80, REQ_GET_DESCRIPTOR, 0x0201, 0, buf, 9, &n);
	results.conf_index_result = r | n << 8;
	results.ok.conf_index = r == X_STALL;

	r = get_interface(1, &alt);
	results.get_iface_result = r | (r == X_OK ? (alt + 1) << 8 : 0);
	const enum xfer r2 = set_interface(1, 1);

	results.set_iface_result = r2;
	results.ok.unconf_iface = r == X_STALL && r2 == X_STALL;

	/* Port reset: the reset callback, enumeration, configuration, data. */
	results.stage = ST_RESET;
	if (!get_stats(&s0)) {
		memset(&s0, 0, sizeof(s0));
	}
	if (!port_up() || !enumerate()) {
		return false;
	}
	results.stage = ST_RESET;
	c = 0xFF;
	bool ok = control(0x80, REQ_GET_CONFIGURATION, 0, 0, &c, 1, &n) == X_OK && c == 0;

	ok = control(0x00, REQ_SET_CONFIGURATION, 1, 0, NULL, 0, NULL) == X_OK && ok;
	ok = get_stats(&s1) && ok;
	results.ok.reset = ok && (s0.magic != CORE_MAGIC || s1.resets > s0.resets) &&
			   loop_seed(CORE_BULK_MPS, 123);
	return true;
}

/* ---- VBUS ---- */

static bool vbus_check(void)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, GPIO9);
	delay_ms(20);
	results.ok.vbus = gpio_get(GPIOA, GPIO9) != 0;
	if (!results.ok.vbus) {
		results.stage = ST_NO_VBUS;
	}
	return results.ok.vbus;
}

static bool run(void)
{
	results.stage = ST_START;
	if (!vbus_check()) {
		return false;
	}
	results.stage = ST_CORE_RESET;
	if (!core_init() || !port_up()) {
		return false;
	}
	results.ok.port = 1;
	if (!(enumerate() && descriptor_checks() && config_tests() && control_tests() &&
	      bulk_tests() && halt_tests())) {
		return false;
	}
	/*
	 * A periodic failure can leave the DUT's endpoints unusable: a port
	 * reset (and SET_CONFIGURATION) starts them afresh for what follows.
	 */
	if (!periodic_tests()) {
		const enum stage at = results.stage;

		if (!port_up() || !enumerate() ||
		    control(0x00, REQ_SET_CONFIGURATION, 1, 0, NULL, 0, NULL) != X_OK) {
			return false;
		}
		results.failed_stage = at;
	}
	return bus_tests() && descriptor_tests() && unconfigured_tests();
}

int main(void)
{
	/* 96 MHz from the 25 MHz crystal, with 48 MHz for USB. */
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOC);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	if (run()) {
		results.stage = ST_DONE;
	}

	const volatile uint8_t *c = (const volatile uint8_t *)&results.ok;
	bool pass = true;

	for (unsigned i = 0; i < sizeof(results.ok); i++) {
		pass = pass && c[i] == 1;
	}
	results.pass = pass && results.stage == ST_DONE && !results.failed_stage;
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			const uint32_t start = dwt_read_cycle_counter();

			while (cycles_since(start) < rcc_ahb_frequency / 20) {
				continue;
			}
			led_toggle();
		}
	}
}
