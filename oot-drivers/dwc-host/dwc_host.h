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

/*
 * A minimal USB host for the Synopsys DWC OTG FS core (STM32 OTG_FS), in
 * slave mode, polled: no interrupts, no DMA, one device on the root port,
 * full speed. libopencm3 has a DWC device stack but no host; this is
 * kept out of tree until it is ready to go upstream.
 *
 * The caller first:
 * - enables the OTG FS clock and puts DM/DP (PA11/PA12, AF10) on the core;
 * - supplies VBUS (that is board hardware);
 * - starts the DWT cycle counter (dwt_enable_cycle_counter()), used for
 *   every timeout, with rcc_ahb_frequency set.
 *
 * Channels 0 and 1 are control OUT and IN (dwc_host_control()); the
 * caller picks any of the others for its own endpoints.
 */
#ifndef DWC_HOST_H
#define DWC_HOST_H

#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/usb/dwc/otg_fs.h>

#define DWC_HOST_CH_CTRL_OUT	0
#define DWC_HOST_CH_CTRL_IN	1

/* HCTSIZ PID for a SETUP packet ("MDATA/SETUP"). */
#define DWC_HOST_DPID_SETUP	OTG_HCTSIZ_DPID_MDATA

/* HPRT bits that are cleared (or, for PENA, the port disabled) by writing 1. */
#define DWC_HOST_HPRT_W1C	(OTG_HPRT_PENA | OTG_HPRT_PCDET | OTG_HPRT_PENCHNG | \
				 OTG_HPRT_POCCHNG)

enum dwc_xfer {
	DWC_OK,
	DWC_STALL,
	DWC_ERROR,	/* transaction error, data toggle, babble, frame overrun */
	DWC_TIMEOUT,
};

enum dwc_port {
	DWC_PORT_UP,
	DWC_PORT_NO_DEVICE,	/* nothing connected within 3 s */
	DWC_PORT_NOT_ENABLED,	/* connected, but no port enable after reset */
	DWC_PORT_NOT_FULL_SPEED,
};

/* State and diagnostics, for the caller to read (and mps0/addr to set). */
struct dwc_host {
	uint32_t gsnpsid;	/* core release, read after the core reset */
	uint32_t host_mode_ms;	/* forced host mode took this long */
	uint32_t hprt;		/* HPRT after the last port reset */
	uint32_t speed;		/* HPRT PSPD: 1 full speed, 2 low speed */
	uint32_t naks;		/* NAKs seen (and retried) */
	uint32_t last_hcint;	/* HCINT of the last failed transfer */
	uint16_t mps0;		/* EP0 max packet size: 8 after a port reset */
	uint8_t addr;		/* device address: 0 after a port reset */
};

extern struct dwc_host dwc_host;

/* Core reset, forced host mode, FIFOs, port power. False on a timeout. */
bool dwc_host_init(void);

/* Wait for a device (up to 3 s), reset the port, check full speed. */
enum dwc_port dwc_host_port_up(void);

/* Halt a channel and wait for it (10 ms at most). */
void dwc_host_halt(unsigned ch);

/*
 * One OUT packet (len <= mps) on a non-periodic channel, retried on NAK
 * for up to a second. *pid in: the PID to send; out: the next one.
 */
enum dwc_xfer dwc_host_out(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
			   const void *data, uint32_t len, uint32_t *pid);

/*
 * IN transfer of up to len bytes (type: OTG_HCCHAR_EPTYP_*); the count
 * received goes to *got. Ends on a short packet or when len bytes have
 * arrived; NAKs are retried for up to 2 s. *pid as for dwc_host_out().
 */
enum dwc_xfer dwc_host_in(unsigned ch, uint8_t ep, uint32_t type, uint16_t mps,
			  void *data, uint32_t len, uint32_t *got, uint32_t *pid);

/* One isochronous IN or OUT packet, in the next frame. */
enum dwc_xfer dwc_host_iso_in(unsigned ch, uint8_t ep, uint16_t mps, void *data,
			      uint32_t *got);
enum dwc_xfer dwc_host_iso_out(unsigned ch, uint8_t ep, uint16_t mps, const void *data,
			       uint32_t len);

/*
 * A control transfer to dwc_host.addr: setup, data stage (IN when bm has
 * bit 7 set), status stage. *got (if not NULL): bytes received.
 */
enum dwc_xfer dwc_host_control(uint8_t bm, uint8_t req, uint16_t value, uint16_t index,
			       void *data, uint16_t len, uint32_t *got);

/*
 * String descriptor as ASCII (anything else as '?'), NUL-terminated in
 * out[size]; the first 31 characters at most. DWC_ERROR if the reply
 * isn't a string descriptor of the length it gives.
 */
enum dwc_xfer dwc_host_get_string(uint8_t index, uint16_t langid, volatile char *out,
				  unsigned size);

#endif
