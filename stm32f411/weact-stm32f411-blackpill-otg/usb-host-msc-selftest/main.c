/*
 * USB host test against the reference mass-storage device, with no PC:
 * this board (OTG FS core as host, see board.h) reads a libopencm3 USB
 * mass-storage device whose disk is generated, not stored, so every run
 * reads the same data and nothing has to be preloaded.
 *
 * The device is reference hardware: an unmodified WeAct Black Pill
 * (STM32F411) on this board's USB-C port through an OTG adapter, powered
 * by its VBUS, running reference-hw/weact-stm32f411-blackpill/usb-msc
 * (loaded beforehand, see its README).
 *
 *  1. VBUS (PA9), host mode, port reset, enumeration, as in
 *     usb-host-stick-selftest; the device must be the reference device
 *     (1209:0002)
 *     with a mass-storage interface.
 *  2. libopencm3's MSC class on the device side, this host on the other:
 *     INQUIRY, TEST UNIT READY, READ CAPACITY (16384 x 512), block 0 (the
 *     MBR, compared whole), 1 MiB read throughput, every byte of the 8 MiB
 *     disk checked against the generated pattern (usb-msc.h).
 *  3. Errors, from libopencm3's MSC class: a READ(10) past the end must
 *     fail with ILLEGAL REQUEST / LBA OUT OF RANGE; MODE SENSE(6) must
 *     report the disk write protected; a WRITE(10) must fail with DATA
 *     PROTECT / WRITE PROTECTED; and then block 0 must still read back as
 *     the MBR (the bulk pipes stayed in step, nothing was written).
 *  4. Reset recovery: a WRITE(10) abandoned after its CBW, then a USB
 *     reset and a new enumeration; the device must take the next command
 *     (INQUIRY) instead of waiting for the abandoned data.
 *
 * Results are in `results`; `stage` names where a failure happened. The
 * LED stays on when everything passes and flashes quickly when anything
 * fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include "board.h"
#include "usb-msc.h"

/*
 * Field shifts libopencm3 doesn't define for the host registers (it has
 * the masks only): HCCHAR device address (22), endpoint number (11), HCTSIZ
 * packet count (19), GNPTXSTS queue space (16).
 */
#define HCCHAR_DAD(a)		(((uint32_t)(a) << 22) & OTG_HCCHAR_DAD_MASK)
#define HCCHAR_EPNUM(e)		(((uint32_t)(e) << 11) & OTG_HCCHAR_EPNUM_MASK)
#define HCTSIZ_PKTCNT(n)	(((uint32_t)(n) << 19) & OTG_HCTSIZ_PKTCNT_MASK)
#define HCTSIZ_DPID_SETUP	OTG_HCTSIZ_DPID_MDATA	/* "MDATA/SETUP" */
#define GNPTXSTS_QSAV(s)	(((s) >> 16) & 0xFFU)
#define GNPTXSTS_FSAV(s)	((s) & 0xFFFFU)
#define GRXSTSP_CHNUM(s)	((s) & OTG_GRXSTSP_EPNUM_MASK)	/* host: channel */
#define GRXSTSP_BCNT(s)		(((s) & OTG_GRXSTSP_BCNT_MASK) >> 4)
/* HPRT bits that are cleared (or, for PENA, the port disabled) by writing 1. */
#define HPRT_W1C		(OTG_HPRT_PENA | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG | \
				 OTG_HPRT_POCCHNG)

/* Channels: 0 control OUT, 1 control IN, 2 bulk OUT, 3 bulk IN. */
#define CH_CTRL_OUT	0
#define CH_CTRL_IN	1
#define CH_BULK_OUT	2
#define CH_BULK_IN	3

#define DEV_ADDR	1
#define TPUT_BYTES	(1024U * 1024U)
#define TPUT_CHUNK	(32U * 1024U)

enum stage {
	ST_START, ST_NO_VBUS, ST_CORE_RESET, ST_CONNECT, ST_PORT_ENABLE, ST_DEV_DESC8, ST_SET_ADDRESS,
	ST_DEV_DESC, ST_CONF_DESC, ST_NO_MSC, ST_SET_CONFIG, ST_UNKNOWN_DEVICE,
	ST_INQUIRY, ST_UNIT_READY, ST_CAPACITY,
	ST_READ0, ST_THROUGHPUT, ST_PATTERN, ST_RANGE, ST_MODE_SENSE, ST_WRITE,
	ST_AFTER, ST_RECOVER, ST_DONE
};

enum xfer { X_OK, X_STALL, X_ERROR, X_TIMEOUT };

enum {
	OK_VBUS, OK_PORT, OK_ENUM, OK_INQUIRY, OK_READY,
	OK_CAPACITY, OK_SECTOR0, OK_TPUT, OK_PATTERN, OK_RANGE, OK_WP, OK_WRITE,
	OK_AFTER, OK_RECOVER, NOK
};

struct results {
	uint32_t stage;			/* enum stage reached */
	uint32_t pa9_vbus;		/* PA9 (VBUS) high with its pull-down */
	uint32_t gsnpsid;		/* OTG core ID */
	uint32_t host_mode_ms;		/* forced host mode took effect after */
	uint32_t hprt;			/* after the port reset */
	uint32_t speed;			/* 1 full, 2 low */
	uint16_t vid, pid, bcd_usb;
	uint8_t mps0;
	uint8_t config_value;
	char manufacturer[32], product[32], serial[32];
	uint8_t msc_iface, ep_out, ep_in;
	uint16_t mps_out, mps_in;
	char inq_vendor[9], inq_product[17], inq_rev[5];
	uint32_t ready_tries;		/* TEST UNIT READYs until ready */
	uint32_t sense;			/* last sense: key << 16 | ASC << 8 | ASCQ */
	uint32_t blocks, block_size;	/* READ CAPACITY */
	uint32_t tput_kib_s;		/* KiB/s over TPUT_BYTES */
	uint32_t pattern_blocks;	/* blocks checked against the pattern */
	uint32_t pattern_bad;		/* blocks that didn't match */
	uint32_t first_bad_lba;
	uint32_t range_passed;		/* READ(10) past the end: CSW said passed */
	uint32_t range_sense;		/* its sense: key << 16 | ASC << 8 | ASCQ */
	uint32_t mode_param;		/* MODE SENSE(6) device-specific byte (WP 0x80) */
	uint32_t write_passed;		/* WRITE(10) to block 0: CSW said passed */
	uint32_t write_sense;		/* its sense */
	uint32_t naks;			/* NAKs retried (all transfers) */
	uint32_t last_hcint;		/* HCINT of the last failed transfer */
	uint32_t ok;
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static uint8_t buf[TPUT_CHUNK] __attribute__((aligned(4)));
static uint32_t bulk_pid_out = OTG_HCTSIZ_DPID_DATA0;
static uint32_t bulk_pid_in = OTG_HCTSIZ_DPID_DATA0;
static uint32_t tag = 1;
static uint8_t dev_addr;		/* 0 until SET_ADDRESS succeeds */

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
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

	/*
	 * Transceiver on; no VBUS sensing in host mode (VBUS is ours). This
	 * older core has no VBDEN: NOVBUSSENS turns sensing off.
	 */
	OTG_FS_GCCFG = OTG_GCCFG_PWRDWN | OTG_GCCFG_NOVBUSSENS;
	OTG_FS_GUSBCFG = (OTG_FS_GUSBCFG & ~(OTG_GUSBCFG_FDMOD | OTG_GUSBCFG_FHMOD)) |
			 OTG_GUSBCFG_FHMOD;
	/*
	 * RM: forced host mode takes effect after at least 25 ms. Poll for it:
	 * the F411's 2.81a core took 61 ms, longer than a fixed 50 ms wait.
	 */
	const uint32_t t_mode = dwt_read_cycle_counter();

	if (!wait_ms(&OTG_FS_GINTSTS, OTG_GINTSTS_CMOD, OTG_GINTSTS_CMOD, 200)) {
		return false;
	}
	results.host_mode_ms = cycles_since(t_mode) / (rcc_ahb_frequency / 1000U);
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

	/* Port power (the core's view; VBUS itself is the board's 5V rail). */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PPWR;
	return true;
}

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
	/* Clear the change flags (not PENA: writing 1 disables the port). */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~HPRT_W1C) | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG;
	delay_ms(20);	/* reset recovery */
	return results.speed == 1;
}

/* ---- Channels ---- */

/* Halt a channel and wait for it, draining the RX FIFO meanwhile. */
static void halt(unsigned ch)
{
	OTG_FS_HCCHAR(ch) |= OTG_HCCHAR_CHDIS | OTG_HCCHAR_CHENA;
	const uint32_t start = dwt_read_cycle_counter();

	while (!(OTG_FS_HCINT(ch) & OTG_HCINT_CHH)) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			const uint32_t st = OTG_FS_GRXSTSP;
			const uint32_t n = (GRXSTSP_BCNT(st) + 3) / 4;
			volatile uint32_t *fifo = OTG_FS_FIFO(0);

			for (uint32_t i = 0; i < n; i++) {
				(void)*fifo;
			}
		}
		if (cycles_since(start) > rcc_ahb_frequency / 100) {
			break;
		}
	}
	OTG_FS_HCINT(ch) = 0x7FF;
}

static void channel_start(unsigned ch, uint8_t ep, bool in, uint32_t type,
			  uint16_t mps, uint32_t size, uint32_t pkts, uint32_t pid)
{
	OTG_FS_HCINT(ch) = 0x7FF;
	OTG_FS_HCTSIZ(ch) = size | HCTSIZ_PKTCNT(pkts) | pid;
	OTG_FS_HCCHAR(ch) = mps | HCCHAR_EPNUM(ep) |
			    (in ? OTG_HCCHAR_EPDIR_IN : OTG_HCCHAR_EPDIR_OUT) |
			    type | HCCHAR_DAD(dev_addr) |
			    OTG_HCCHAR_MCNT_1 | OTG_HCCHAR_CHENA;
}

static enum xfer status_of(uint32_t hcint)
{
	results.last_hcint = hcint;
	return (hcint & OTG_HCINT_STALL) ? X_STALL : X_ERROR;
}

/*
 * OUT transfer of len bytes (len <= mps: SETUPs and CBWs), retried on NAK.
 * *pid in: the PID to send; out: the next one.
 */
static enum xfer xfer_out(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
			  const void *data, uint32_t len, uint32_t *pid)
{
	const uint32_t start = dwt_read_cycle_counter();

	for (;;) {
		channel_start(ch, ep, false, type, mps, len, 1, *pid);
		if (len) {
			const uint32_t words = (len + 3) / 4;

			while (GNPTXSTS_FSAV(OTG_FS_GNPTXSTS) < words) {
				continue;
			}
			volatile uint32_t *fifo = OTG_FS_FIFO(ch);
			const uint8_t *p = data;

			for (uint32_t i = 0; i < words; i++) {
				uint32_t w = 0;

				memcpy(&w, p + 4 * i, (len - 4 * i) < 4 ? len - 4 * i : 4);
				*fifo = w;
			}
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
				    OTG_HCINT_TXERR | OTG_HCINT_DTERR | OTG_HCINT_FRMOR)));
		if (hcint & OTG_HCINT_XFRC) {
			*pid = OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_DPID_MASK;
			halt(ch);
			return X_OK;
		}
		halt(ch);
		if (!(hcint & OTG_HCINT_NAK)) {
			return status_of(hcint);
		}
		results.naks++;	/* NAK: send the same packet again */
	}
}

/*
 * IN transfer of up to len bytes; returns the count received in *got.
 * Ends on a short packet or when len bytes have arrived. NAKs re-arm the
 * channel.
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
			volatile uint32_t *fifo = OTG_FS_FIFO(0);

			if ((st & OTG_GRXSTSP_PKTSTS_MASK) == OTG_GRXSTSP_PKTSTS_IN &&
			    GRXSTSP_CHNUM(st) == ch) {
				for (uint32_t i = 0; i < bcnt; i += 4) {
					const uint32_t w = *fifo;
					const uint32_t k = bcnt - i < 4 ? bcnt - i : 4;

					if (n + i + k <= len) {
						memcpy(p + n + i, &w, k);
					}
				}
				n += bcnt;
				/* More packets due: re-enable the channel (slave mode). */
				if (bcnt == mps && (OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_PKTCNT_MASK)) {
					OTG_FS_HCCHAR(ch) = (OTG_FS_HCCHAR(ch) & ~OTG_HCCHAR_CHDIS) |
							    OTG_HCCHAR_CHENA;
				}
			} else {
				for (uint32_t i = 0; i < bcnt; i += 4) {
					(void)*fifo;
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
			OTG_FS_HCCHAR(ch) = (OTG_FS_HCCHAR(ch) & ~OTG_HCCHAR_CHDIS) |
					    OTG_HCCHAR_CHENA;
		}
		if (hcint & (OTG_HCINT_STALL | OTG_HCINT_TXERR | OTG_HCINT_DTERR |
			     OTG_HCINT_BBERR | OTG_HCINT_FRMOR)) {
			halt(ch);
			*got = n;
			return status_of(hcint);
		}
		if (cycles_since(start) > rcc_ahb_frequency * 2) {	/* 2 s */
			halt(ch);
			results.last_hcint = hcint;
			*got = n;
			return X_TIMEOUT;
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
	uint32_t n = 0;
	enum xfer r;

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
		uint32_t z;

		r = xfer_in(CH_CTRL_IN, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, NULL, 0, &z, &pid);
	}
	if (got) {
		*got = n;
	}
	return r;
}

static bool get_string(uint8_t index, volatile char *out, unsigned size)
{
	uint8_t s[64];
	uint32_t n;

	if (!index || control(0x80, 6, 0x0300 | index, 0x0409, s, sizeof(s), &n) != X_OK ||
	    n < 2) {
		return false;
	}
	unsigned k = 0;

	for (unsigned i = 2; i + 1 < n && i < s[0] && k + 1 < size; i += 2) {
		out[k++] = (s[i + 1] || s[i] < 0x20 || s[i] > 0x7E) ? '?' : (char)s[i];
	}
	out[k] = '\0';
	return true;
}

static bool enumerate(void)
{
	uint8_t d[255];
	uint32_t n;

	results.stage = ST_DEV_DESC8;
	results.mps0 = 8;
	if (control(0x80, 6, 0x0100, 0, d, 8, &n) != X_OK || n < 8) {
		return false;
	}
	results.mps0 = d[7];

	results.stage = ST_SET_ADDRESS;
	if (control(0x00, 5, DEV_ADDR, 0, NULL, 0, NULL) != X_OK) {
		return false;
	}
	dev_addr = DEV_ADDR;
	delay_ms(10);

	results.stage = ST_DEV_DESC;
	if (control(0x80, 6, 0x0100, 0, d, 18, &n) != X_OK || n != 18 || d[1] != 1) {
		return false;
	}
	results.bcd_usb = d[2] | d[3] << 8;
	results.vid = d[8] | d[9] << 8;
	results.pid = d[10] | d[11] << 8;
	const uint8_t i_manuf = d[14], i_product = d[15], i_serial = d[16];

	results.stage = ST_CONF_DESC;
	if (control(0x80, 6, 0x0200, 0, d, 9, &n) != X_OK || n != 9) {
		return false;
	}
	uint16_t total = d[2] | d[3] << 8;

	if (total > sizeof(d)) {
		total = sizeof(d);
	}
	if (control(0x80, 6, 0x0200, 0, d, total, &n) != X_OK || n != total) {
		return false;
	}
	results.config_value = d[5];

	/* Mass storage (SCSI, bulk-only) with its bulk pair. */
	bool msc_if = false;

	for (unsigned i = 0; i + 1 < n && d[i] >= 2; i += d[i]) {
		if (d[i + 1] == 4) {	/* interface */
			msc_if = d[i + 5] == 8 && d[i + 6] == 6 && d[i + 7] == 0x50;
			if (msc_if) {
				results.msc_iface = d[i + 2];
			}
		} else if (d[i + 1] == 5 && msc_if && (d[i + 3] & 3) == 2) {
			const uint8_t ep = d[i + 2];
			const uint16_t mps = d[i + 4] | d[i + 5] << 8;

			if (ep & 0x80) {
				results.ep_in = ep & 0x0F;
				results.mps_in = mps;
			} else {
				results.ep_out = ep & 0x0F;
				results.mps_out = mps;
			}
		}
	}
	(void)get_string(i_manuf, results.manufacturer, sizeof(results.manufacturer));
	(void)get_string(i_product, results.product, sizeof(results.product));
	(void)get_string(i_serial, results.serial, sizeof(results.serial));

	if (results.vid != MSC_VID || results.pid != MSC_PID) {
		results.stage = ST_UNKNOWN_DEVICE;
		return false;
	}
	if (!results.ep_in || !results.ep_out) {
		results.stage = ST_NO_MSC;
		return false;
	}
	results.stage = ST_SET_CONFIG;
	if (control(0x00, 9, results.config_value, 0, NULL, 0, NULL) != X_OK) {
		return false;
	}
	return true;
}

/* ---- Bulk-only transport ---- */

static enum xfer bulk_out(const void *data, uint32_t len)
{
	return xfer_out(CH_BULK_OUT, results.ep_out, OTG_HCCHAR_EPTYP_BULK,
			results.mps_out, data, len, &bulk_pid_out);
}

static enum xfer bulk_in(void *data, uint32_t len, uint32_t *got)
{
	return xfer_in(CH_BULK_IN, results.ep_in, OTG_HCCHAR_EPTYP_BULK,
		       results.mps_in, data, len, got, &bulk_pid_in);
}

/* One SCSI command, data in only; true when the CSW says passed. */
static bool scsi_in(const uint8_t *cdb, uint8_t cdb_len, void *data, uint32_t len,
		    uint32_t *got)
{
	uint8_t cbw[31] = { 'U', 'S', 'B', 'C' };
	uint8_t csw[64];
	uint32_t n = 0, cn = 0;

	tag++;
	memcpy(&cbw[4], &tag, 4);
	memcpy(&cbw[8], &len, 4);
	cbw[12] = len ? 0x80 : 0x00;
	cbw[13] = 0;		/* LUN */
	cbw[14] = cdb_len;
	memcpy(&cbw[15], cdb, cdb_len);

	if (bulk_out(cbw, sizeof(cbw)) != X_OK) {
		return false;
	}
	if (len && bulk_in(data, len, &n) != X_OK) {
		return false;
	}
	if (got) {
		*got = n;
	}
	if (bulk_in(csw, 13, &cn) != X_OK || cn != 13 || memcmp(csw, "USBS", 4) != 0 ||
	    memcmp(&csw[4], &tag, 4) != 0) {
		return false;
	}
	return csw[12] == 0;
}

/* One SCSI command, data out; true when the CSW says passed. */
static bool scsi_out(const uint8_t *cdb, uint8_t cdb_len, const void *data, uint32_t len)
{
	uint8_t cbw[31] = { 'U', 'S', 'B', 'C' };
	uint8_t csw[64];
	uint32_t cn = 0;

	tag++;
	memcpy(&cbw[4], &tag, 4);
	memcpy(&cbw[8], &len, 4);
	cbw[12] = 0x00;		/* data out */
	cbw[13] = 0;		/* LUN */
	cbw[14] = cdb_len;
	memcpy(&cbw[15], cdb, cdb_len);

	if (bulk_out(cbw, sizeof(cbw)) != X_OK) {
		return false;
	}
	/* bulk_out() sends one packet: the data goes mps bytes at a time. */
	for (uint32_t off = 0; off < len; off += results.mps_out) {
		const uint32_t n = len - off < results.mps_out ? len - off : results.mps_out;

		if (bulk_out((const uint8_t *)data + off, n) != X_OK) {
			return false;
		}
	}
	if (bulk_in(csw, 13, &cn) != X_OK || cn != 13 || memcmp(csw, "USBS", 4) != 0 ||
	    memcmp(&csw[4], &tag, 4) != 0) {
		return false;
	}
	return csw[12] == 0;
}

static void request_sense(void)
{
	const uint8_t cdb[6] = { 0x03, 0, 0, 0, 18, 0 };
	uint8_t s[18];
	uint32_t n;

	if (scsi_in(cdb, 6, s, sizeof(s), &n) && n >= 14) {
		results.sense = (uint32_t)(s[2] & 0x0F) << 16 | s[12] << 8 | s[13];
	}
}

static bool read10(uint32_t lba, uint16_t count, void *data)
{
	const uint8_t cdb[10] = { 0x28, 0, lba >> 24, lba >> 16, lba >> 8, lba, 0,
				  count >> 8, count & 0xFF, 0 };
	const uint32_t len = (uint32_t)count * results.block_size;
	uint32_t n;

	return scsi_in(cdb, 10, data, len, &n) && n == len;
}

/* INQUIRY text: printable ASCII, padding (spaces or NULs) trimmed. */
static void copy_text(volatile char *out, const uint8_t *in, unsigned n)
{
	unsigned end = 0;

	for (unsigned i = 0; i < n; i++) {
		const uint8_t c = in[i];

		out[i] = (c >= 0x20 && c <= 0x7E) ? (char)c : (c ? '?' : ' ');
		if (out[i] != ' ') {
			end = i + 1;
		}
	}
	out[end] = '\0';
}

static bool msc_tests(void)
{
	uint8_t d[36];
	uint32_t n;

	results.stage = ST_INQUIRY;
	const uint8_t inq[6] = { 0x12, 0, 0, 0, 36, 0 };

	if (!scsi_in(inq, 6, d, 36, &n) || n < 36) {
		return false;
	}
	copy_text(results.inq_vendor, &d[8], 8);
	copy_text(results.inq_product, &d[16], 16);
	copy_text(results.inq_rev, &d[32], 4);
	if (strcmp((const char *)results.inq_vendor, "HITL") == 0 &&
	    strcmp((const char *)results.inq_product, "MSC reference") == 0) {
		results.ok |= 1U << OK_INQUIRY;
	}

	results.stage = ST_UNIT_READY;
	const uint8_t tur[6] = { 0 };
	bool ready = false;

	for (unsigned i = 0; i < 20 && !ready; i++) {
		results.ready_tries = i + 1;
		ready = scsi_in(tur, 6, NULL, 0, NULL);
		if (!ready) {
			request_sense();
			delay_ms(100);
		}
	}
	if (!ready) {
		return false;
	}
	results.ok |= 1U << OK_READY;

	results.stage = ST_CAPACITY;
	const uint8_t cap[10] = { 0x25 };

	if (!scsi_in(cap, 10, d, 8, &n) || n != 8) {
		return false;
	}
	results.blocks = ((uint32_t)d[0] << 24 | d[1] << 16 | d[2] << 8 | d[3]) + 1;
	results.block_size = (uint32_t)d[4] << 24 | d[5] << 16 | d[6] << 8 | d[7];
	if (results.block_size != 512) {
		return false;
	}
	if (results.blocks == MSC_BLOCKS) {
		results.ok |= 1U << OK_CAPACITY;
	}

	results.stage = ST_READ0;
	uint8_t mbr[512];

	msc_mbr(mbr);
	if (!read10(0, 1, buf)) {
		return false;
	}
	if (memcmp(buf, mbr, 512) == 0) {
		results.ok |= 1U << OK_SECTOR0;
	}

	results.stage = ST_THROUGHPUT;
	const uint16_t per = TPUT_CHUNK / 512;
	uint32_t start = dwt_read_cycle_counter();

	for (uint32_t done = 0; done < TPUT_BYTES; done += TPUT_CHUNK) {
		if (!read10(done / 512, per, buf)) {
			return false;
		}
	}
	const uint32_t cycles = cycles_since(start);

	results.tput_kib_s = (uint32_t)((uint64_t)TPUT_BYTES / 1024 * rcc_ahb_frequency / cycles);
	if (results.tput_kib_s >= 300) {
		results.ok |= 1U << OK_TPUT;
	}

	/* Every block of the disk against the pattern. */
	results.stage = ST_PATTERN;
	for (uint32_t lba = 0; lba < MSC_BLOCKS; lba += per) {
		if (!read10(lba, per, buf)) {
			return false;
		}
		for (uint32_t b = 0; b < per; b++) {
			const uint8_t *blk = buf + 512 * b;
			bool ok = true;

			if (lba + b == 0) {
				ok = memcmp(blk, mbr, 512) == 0;
			} else {
				for (uint32_t i = 0; i < 128 && ok; i++) {
					uint32_t w;

					memcpy(&w, blk + 4 * i, 4);
					ok = w == msc_word(lba + b, i);
				}
			}
			if (!ok && !results.pattern_bad++) {
				results.first_bad_lba = lba + b;
			}
			results.pattern_blocks++;
		}
	}
	if (!results.pattern_bad && results.pattern_blocks == MSC_BLOCKS) {
		results.ok |= 1U << OK_PATTERN;
	}

	/* Past the end: ILLEGAL REQUEST, LBA OUT OF RANGE. */
	results.stage = ST_RANGE;
	const uint32_t lba = MSC_BLOCKS;
	const uint8_t cdb[10] = { 0x28, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16),
				  (uint8_t)(lba >> 8), (uint8_t)lba, 0, 0, 1, 0 };

	results.range_passed = scsi_in(cdb, 10, buf, 512, &n);
	results.sense = 0;
	request_sense();
	results.range_sense = results.sense;
	if (!results.range_passed && results.range_sense == 0x052100) {
		results.ok |= 1U << OK_RANGE;
	}

	/* MODE SENSE(6): write protected (device-specific parameter bit 7). */
	results.stage = ST_MODE_SENSE;
	const uint8_t ms6[6] = { 0x1A, 0, 0x3F, 0, 4, 0 };

	if (!scsi_in(ms6, 6, d, 4, &n) || n < 3) {
		return false;
	}
	results.mode_param = d[2];
	if (d[2] & 0x80) {
		results.ok |= 1U << OK_WP;
	}

	/* WRITE(10) of block 0 (zeros): DATA PROTECT, WRITE PROTECTED. */
	results.stage = ST_WRITE;
	const uint8_t w10[10] = { 0x2A, 0, 0, 0, 0, 0, 0, 0, 1, 0 };

	memset(buf, 0, 512);
	results.write_passed = scsi_out(w10, 10, buf, 512);
	results.sense = 0;
	request_sense();
	results.write_sense = results.sense;
	if (!results.write_passed && results.write_sense == 0x072700) {
		results.ok |= 1U << OK_WRITE;
	}

	/* Still in step, and block 0 unchanged. */
	results.stage = ST_AFTER;
	if (read10(0, 1, buf) && memcmp(buf, mbr, 512) == 0) {
		results.ok |= 1U << OK_AFTER;
	}

	/* Reset recovery: CBW of a WRITE(10), no data, then reset. */
	results.stage = ST_RECOVER;
	uint8_t cbw[31] = { 'U', 'S', 'B', 'C' };
	const uint32_t wlen = 512;

	tag++;
	memcpy(&cbw[4], &tag, 4);
	memcpy(&cbw[8], &wlen, 4);
	cbw[14] = 10;
	memcpy(&cbw[15], w10, 10);
	if (bulk_out(cbw, sizeof(cbw)) != X_OK) {
		return false;
	}
	dev_addr = 0;
	bulk_pid_out = OTG_HCTSIZ_DPID_DATA0;
	bulk_pid_in = OTG_HCTSIZ_DPID_DATA0;
	if (!port_up() || !enumerate()) {
		return false;
	}
	results.stage = ST_RECOVER;
	if (scsi_in(inq, 6, d, 36, &n) && n == 36 && memcmp(&d[8], "HITL", 4) == 0) {
		results.ok |= 1U << OK_RECOVER;
	}
	return true;
}

/* ---- VBUS ---- */

static bool vbus_check(void)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, GPIO9);
	delay_ms(20);
	results.pa9_vbus = gpio_get(GPIOA, GPIO9) != 0;
	if (!results.pa9_vbus) {
		results.stage = ST_NO_VBUS;	/* no 5 V wire, or no PA9 wire */
		return false;
	}
	results.ok |= 1U << OK_VBUS;
	return true;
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

	results.stage = ST_START;
	if (vbus_check()) {
		results.stage = ST_CORE_RESET;
		if (core_init() && port_up()) {
			results.ok |= 1U << OK_PORT;
			if (enumerate()) {
				results.ok |= 1U << OK_ENUM;
				if (msc_tests()) {
					results.stage = ST_DONE;
				}
			}
		}
	}

	results.pass = results.ok == (1U << NOK) - 1;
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
