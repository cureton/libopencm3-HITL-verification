/*
 * Copyright (C) 2026 David Cureton
 *
 * This file is part of the libopencm3 project.
 *
 * This library is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this library.  If not, see <http://www.gnu.org/licenses/>.
 */

/* See dwc_host.h. */
#include <string.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/dwc/otg_common.h>
#include "dwc_host.h"

/* FIFO RAM: 320 words on the STM32F4 OTG FS core. */
#ifndef DWC_HOST_RXFIFO_WORDS
#define DWC_HOST_RXFIFO_WORDS	128
#endif
#ifndef DWC_HOST_NPTXFIFO_WORDS
#define DWC_HOST_NPTXFIFO_WORDS	96
#endif
#ifndef DWC_HOST_PTXFIFO_WORDS
#define DWC_HOST_PTXFIFO_WORDS	96
#endif
#define DWC_HOST_CHANNELS	8

/* Field shifts libopencm3 doesn't define for the host registers. */
#define HCCHAR_DAD(a)		(((uint32_t)(a) << 22) & OTG_HCCHAR_DAD_MASK)
#define HCCHAR_EPNUM(e)		(((uint32_t)(e) << 11) & OTG_HCCHAR_EPNUM_MASK)
#define HCTSIZ_PKTCNT(n)	(((uint32_t)(n) << 19) & OTG_HCTSIZ_PKTCNT_MASK)
#define GNPTXSTS_FSAV(s)	((s) & 0xFFFFU)
#define GRXSTSP_CHNUM(s)	((s) & OTG_GRXSTSP_EPNUM_MASK)	/* host: channel */
#define GRXSTSP_BCNT(s)		(((s) & OTG_GRXSTSP_BCNT_MASK) >> 4)
#define HCINT_ALL		0x7FFU
#define HCINT_ERRORS		(OTG_HCINT_TXERR | OTG_HCINT_DTERR | OTG_HCINT_BBERR | \
				 OTG_HCINT_FRMOR)

#define REQ_GET_DESCRIPTOR	6

struct dwc_host dwc_host;

static uint32_t cycles_since(uint32_t start)
{
	return dwt_read_cycle_counter() - start;
}

static uint32_t ms_cycles(uint32_t ms)
{
	return ms * (rcc_ahb_frequency / 1000U);
}

static void delay_ms(uint32_t ms)
{
	const uint32_t start = dwt_read_cycle_counter();

	while (cycles_since(start) < ms_cycles(ms)) {
		continue;
	}
}

static bool wait_ms(volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t ms)
{
	const uint32_t start = dwt_read_cycle_counter();

	while ((*reg & mask) != want) {
		if (cycles_since(start) > ms_cycles(ms)) {
			return false;
		}
	}
	return true;
}

/* ---- Core and port ---- */

bool dwc_host_init(void)
{
	OTG_FS_GUSBCFG |= OTG_GUSBCFG_PHYSEL;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_AHBIDL, OTG_GRSTCTL_AHBIDL, 100)) {
		return false;
	}
	OTG_FS_GRSTCTL |= OTG_GRSTCTL_CSRST;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_CSRST, 0, 100)) {
		return false;
	}
	delay_ms(1);
	dwc_host.gsnpsid = MMIO32(USB_OTG_FS_BASE + 0x040);

	/*
	 * Transceiver on; no VBUS sensing in host mode (VBUS is the board's).
	 * The newer core (VBDEN) has sensing off once VBDEN is clear; the
	 * older one needs NOVBUSSENS.
	 */
	OTG_FS_GCCFG = OTG_GCCFG_PWRDWN |
		       (OTG_FS_CID >= OTG_CID_HAS_VBDEN ? 0 : OTG_GCCFG_NOVBUSSENS);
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
	dwc_host.host_mode_ms = cycles_since(t_mode) / ms_cycles(1);
	OTG_FS_PCGCCTL = 0;

	/* Full/low-speed only, 48 MHz PHY clock, 1 ms frames. */
	OTG_FS_HCFG = OTG_HCFG_FSLSS | OTG_HCFG_FSLSPCS_48MHz;
	OTG_FS_HFIR = 48000;

	OTG_FS_GRXFSIZ = DWC_HOST_RXFIFO_WORDS;
	OTG_FS_GNPTXFSIZ = (DWC_HOST_NPTXFIFO_WORDS << 16) | DWC_HOST_RXFIFO_WORDS;
	OTG_FS_HPTXFSIZ = (DWC_HOST_PTXFIFO_WORDS << 16) |
			  (DWC_HOST_RXFIFO_WORDS + DWC_HOST_NPTXFIFO_WORDS);
	OTG_FS_GRSTCTL = OTG_GRSTCTL_TXFFLSH | OTG_GRSTCTL_TXFNUM_ALL;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_TXFFLSH, 0, 10)) {
		return false;
	}
	OTG_FS_GRSTCTL = OTG_GRSTCTL_RXFFLSH;
	if (!wait_ms(&OTG_FS_GRSTCTL, OTG_GRSTCTL_RXFFLSH, 0, 10)) {
		return false;
	}
	for (unsigned ch = 0; ch < DWC_HOST_CHANNELS; ch++) {
		OTG_FS_HCINT(ch) = HCINT_ALL;
		OTG_FS_HCINTMSK(ch) = 0;
	}
	OTG_FS_GINTSTS = 0xFFFFFFFF;
	/* Port power: the core's view; VBUS itself is the board's. */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~DWC_HOST_HPRT_W1C) | OTG_HPRT_PPWR;
	return true;
}

enum dwc_port dwc_host_port_up(void)
{
	if (!wait_ms(&OTG_FS_HPRT, OTG_HPRT_PCSTS, OTG_HPRT_PCSTS, 3000)) {
		return DWC_PORT_NO_DEVICE;
	}
	delay_ms(200);	/* connect debounce (USB 2.0: 100 ms) */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~DWC_HOST_HPRT_W1C) | OTG_HPRT_PRST;
	delay_ms(15);
	OTG_FS_HPRT = OTG_FS_HPRT & ~(DWC_HOST_HPRT_W1C | OTG_HPRT_PRST);
	dwc_host.hprt = OTG_FS_HPRT;
	if (!wait_ms(&OTG_FS_HPRT, OTG_HPRT_PENA, OTG_HPRT_PENA, 200)) {
		dwc_host.hprt = OTG_FS_HPRT;
		return DWC_PORT_NOT_ENABLED;
	}
	dwc_host.hprt = OTG_FS_HPRT;
	dwc_host.speed = (dwc_host.hprt & OTG_HPRT_PSPD_MASK) >> 17;
	/* Clear the change flags (not PENA: writing 1 disables the port). */
	OTG_FS_HPRT = (OTG_FS_HPRT & ~DWC_HOST_HPRT_W1C) | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG;
	delay_ms(20);	/* reset recovery */
	dwc_host.addr = 0;
	dwc_host.mps0 = 8;
	return dwc_host.speed == 1 ? DWC_PORT_UP : DWC_PORT_NOT_FULL_SPEED;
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
void dwc_host_halt(unsigned ch)
{
	OTG_FS_HCCHAR(ch) |= OTG_HCCHAR_CHDIS | OTG_HCCHAR_CHENA;
	const uint32_t start = dwt_read_cycle_counter();

	while (!(OTG_FS_HCINT(ch) & OTG_HCINT_CHH)) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			drain_rx();
		}
		if (cycles_since(start) > ms_cycles(10)) {
			break;
		}
	}
	OTG_FS_HCINT(ch) = HCINT_ALL;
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
	OTG_FS_HCINT(ch) = HCINT_ALL;
	OTG_FS_HCTSIZ(ch) = size | HCTSIZ_PKTCNT(pkts) | pid;
	OTG_FS_HCCHAR(ch) = mps | HCCHAR_EPNUM(ep) |
			    (in ? OTG_HCCHAR_EPDIR_IN : OTG_HCCHAR_EPDIR_OUT) |
			    type | HCCHAR_DAD(dwc_host.addr) | OTG_HCCHAR_MCNT_1 |
			    (periodic_type(type) ? next_frame() : 0) | OTG_HCCHAR_CHENA;
}

/* Slave mode: re-enable the channel for its next packet. */
static void channel_rearm(unsigned ch)
{
	uint32_t c = OTG_FS_HCCHAR(ch) & ~(OTG_HCCHAR_CHDIS | OTG_HCCHAR_ODDFRM);

	if (periodic_type(c & OTG_HCCHAR_EPTYP_MASK)) {
		c |= next_frame();
	}
	OTG_FS_HCCHAR(ch) = c | OTG_HCCHAR_CHENA;
}

static enum dwc_xfer status_of(uint32_t hcint)
{
	dwc_host.last_hcint = hcint;
	return (hcint & OTG_HCINT_STALL) ? DWC_STALL : DWC_ERROR;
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

enum dwc_xfer dwc_host_out(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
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
			if (cycles_since(start) > ms_cycles(1000)) {
				dwc_host_halt(ch);
				dwc_host.last_hcint = hcint;
				return DWC_TIMEOUT;
			}
		} while (!(hcint & (OTG_HCINT_XFRC | OTG_HCINT_NAK | OTG_HCINT_STALL |
				    HCINT_ERRORS)));
		if (hcint & OTG_HCINT_XFRC) {
			*pid = OTG_FS_HCTSIZ(ch) & OTG_HCTSIZ_DPID_MASK;
			dwc_host_halt(ch);
			return DWC_OK;
		}
		dwc_host_halt(ch);
		if (!(hcint & OTG_HCINT_NAK)) {
			return status_of(hcint);
		}
		dwc_host.naks++;	/* NAK: send the same packet again */
	}
}

enum dwc_xfer dwc_host_in(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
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
				/* More packets due: re-enable the channel. */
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
			dwc_host_halt(ch);
			*got = n > len ? len : n;
			return DWC_OK;
		}
		if (hcint & OTG_HCINT_NAK) {
			OTG_FS_HCINT(ch) = OTG_HCINT_NAK;
			dwc_host.naks++;
			/*
			 * A periodic channel goes on after a NAK: halt it before
			 * enabling it again (RM0383, interrupt IN in slave mode),
			 * or its requests pile up in the periodic request queue
			 * and, now and then, the channel never halts again.
			 */
			if (periodic_type(OTG_FS_HCCHAR(ch) & OTG_HCCHAR_EPTYP_MASK)) {
				dwc_host_halt(ch);
			}
			channel_rearm(ch);
		}
		if (hcint & (OTG_HCINT_STALL | HCINT_ERRORS)) {
			dwc_host_halt(ch);
			*got = n;
			return status_of(hcint);
		}
		if (cycles_since(start) > ms_cycles(2000)) {
			dwc_host_halt(ch);
			dwc_host.last_hcint = hcint;
			*got = n;
			return DWC_TIMEOUT;
		}
	}
}

enum dwc_xfer dwc_host_iso_in(unsigned ch, uint8_t ep, uint16_t mps, void *data,
			      uint32_t *got)
{
	const uint32_t start = dwt_read_cycle_counter();
	uint32_t n = 0;

	channel_start(ch, ep, true, OTG_HCCHAR_EPTYP_ISOCHRONOUS, mps, mps, 1,
		      OTG_HCTSIZ_DPID_DATA0);
	for (;;) {
		if (OTG_FS_GINTSTS & OTG_GINTSTS_RXFLVL) {
			const uint32_t st = OTG_FS_GRXSTSP;
			const uint32_t bcnt = GRXSTSP_BCNT(st);
			const bool ours = (st & OTG_GRXSTSP_PKTSTS_MASK) == OTG_GRXSTSP_PKTSTS_IN &&
					  GRXSTSP_CHNUM(st) == ch;

			for (uint32_t i = 0; i < bcnt; i += 4) {
				const uint32_t w = *OTG_FS_FIFO(0);

				if (ours && i + 4 <= mps) {
					memcpy((uint8_t *)data + i, &w, 4);
				}
			}
			if (ours) {
				n += bcnt;
			}
		}
		const uint32_t hcint = OTG_FS_HCINT(ch);

		if (hcint & OTG_HCINT_XFRC) {
			dwc_host_halt(ch);
			*got = n;
			return DWC_OK;
		}
		if ((hcint & HCINT_ERRORS) || cycles_since(start) > ms_cycles(5)) {
			dwc_host_halt(ch);
			dwc_host.last_hcint = hcint;
			*got = n;
			return DWC_ERROR;
		}
	}
}

enum dwc_xfer dwc_host_iso_out(unsigned ch, uint8_t ep, uint16_t mps, const void *data,
			       uint32_t len)
{
	const uint32_t start = dwt_read_cycle_counter();

	channel_start(ch, ep, false, OTG_HCCHAR_EPTYP_ISOCHRONOUS, mps, len, 1,
		      OTG_HCTSIZ_DPID_DATA0);
	while ((OTG_FS_HPTXSTS & OTG_HPTXSTS_PTXFSAVL_MASK) < (len + 3) / 4) {
		continue;
	}
	fifo_write(ch, data, len);
	for (;;) {
		const uint32_t hcint = OTG_FS_HCINT(ch);

		if (hcint & OTG_HCINT_XFRC) {
			dwc_host_halt(ch);
			return DWC_OK;
		}
		if ((hcint & HCINT_ERRORS) || cycles_since(start) > ms_cycles(5)) {
			dwc_host_halt(ch);
			dwc_host.last_hcint = hcint;
			return DWC_ERROR;
		}
	}
}

/* ---- Control transfers ---- */

enum dwc_xfer dwc_host_control(uint8_t bm, uint8_t req, uint16_t value, uint16_t index,
			       void *data, uint16_t len, uint32_t *got)
{
	const uint8_t setup[8] = { bm, req, value & 0xFF, value >> 8,
				   index & 0xFF, index >> 8, len & 0xFF, len >> 8 };
	const uint16_t mps = dwc_host.mps0 ? dwc_host.mps0 : 8;
	uint32_t pid = DWC_HOST_DPID_SETUP;
	uint32_t n = 0, z;
	enum dwc_xfer r;

	if (got) {
		*got = 0;
	}
	r = dwc_host_out(DWC_HOST_CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, setup, 8,
			 &pid);
	if (r != DWC_OK) {
		return r;
	}
	pid = OTG_HCTSIZ_DPID_DATA1;
	if (len && (bm & 0x80)) {
		r = dwc_host_in(DWC_HOST_CH_CTRL_IN, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, data, len,
				&n, &pid);
		if (r != DWC_OK) {
			return r;
		}
		pid = OTG_HCTSIZ_DPID_DATA1;
		r = dwc_host_out(DWC_HOST_CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, NULL, 0,
				 &pid);
	} else {
		/* OUT data stage, a packet at a time, then the status stage. */
		for (uint32_t off = 0; off < len; off += mps) {
			const uint32_t k = len - off < mps ? len - off : mps;

			r = dwc_host_out(DWC_HOST_CH_CTRL_OUT, 0, OTG_HCCHAR_EPTYP_CONTROL, mps,
					 (const uint8_t *)data + off, k, &pid);
			if (r != DWC_OK) {
				return r;
			}
		}
		pid = OTG_HCTSIZ_DPID_DATA1;
		r = dwc_host_in(DWC_HOST_CH_CTRL_IN, 0, OTG_HCCHAR_EPTYP_CONTROL, mps, NULL, 0,
				&z, &pid);
	}
	if (got) {
		*got = n;
	}
	return r;
}

enum dwc_xfer dwc_host_get_string(uint8_t index, uint16_t langid, volatile char *out,
				  unsigned size)
{
	uint8_t s[64];
	uint32_t n;
	const enum dwc_xfer r = dwc_host_control(0x80, REQ_GET_DESCRIPTOR, 0x0300 | index,
						 langid, s, sizeof(s), &n);

	if (r != DWC_OK) {
		return r;
	}
	/* The length must match, unless the string is longer than s[]. */
	if (n < 2 || s[1] != 3 || (s[0] != n && !(n == sizeof(s) && s[0] > n))) {
		return DWC_ERROR;
	}
	unsigned k = 0;

	for (unsigned i = 2; i + 1 < n && k + 1 < size; i += 2) {
		out[k++] = (s[i + 1] || s[i] < 0x20 || s[i] > 0x7E) ? '?' : (char)s[i];
	}
	out[k] = '\0';
	return DWC_OK;
}
