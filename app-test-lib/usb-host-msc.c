/* See usb-host-msc.h. */
#include <string.h>
#include "dwc-host/dwc_host.h"
#include "usb-host-msc.h"

bool host_msc_find(struct host_msc *m, const uint8_t *d, uint32_t n)
{
	bool in_msc = false;

	m->ep_in = m->ep_out = 0;
	for (uint32_t i = 0; i + 1 < n && d[i] >= 2; i += d[i]) {
		if (d[i + 1] == 4) {	/* interface */
			if (m->ep_in && m->ep_out) {
				break;
			}
			/* class 08 (mass storage), subclass 06 (SCSI), protocol 50 (BOT) */
			in_msc = i + 7 < n && d[i + 5] == 8 && d[i + 6] == 6 && d[i + 7] == 0x50;
			if (in_msc) {
				m->iface = d[i + 2];
				m->ep_in = m->ep_out = 0;
			}
		} else if (d[i + 1] == 5 && in_msc && i + 5 < n && (d[i + 3] & 3) == 2) {
			const uint16_t mps = d[i + 4] | d[i + 5] << 8;	/* bulk */

			if (d[i + 2] & 0x80) {
				m->ep_in = d[i + 2] & 0x0F;
				m->mps_in = mps;
			} else {
				m->ep_out = d[i + 2] & 0x0F;
				m->mps_out = mps;
			}
		}
	}
	host_msc_reset_toggles(m);
	return m->ep_in && m->ep_out;
}

void host_msc_reset_toggles(struct host_msc *m)
{
	m->pid_out = m->pid_in = OTG_HCTSIZ_DPID_DATA0;
}

/* One packet (len <= mps_out) or, for len > mps_out, mps_out at a time. */
static bool bulk_out(struct host_msc *m, const void *data, uint32_t len)
{
	const uint8_t *p = data;
	uint32_t off = 0;

	do {
		const uint32_t k = len - off < m->mps_out ? len - off : m->mps_out;

		if (dwc_host_out(m->ch_out, m->ep_out, OTG_HCCHAR_EPTYP_BULK, m->mps_out, p + off,
				 k, &m->pid_out) != DWC_OK) {
			return false;
		}
		off += k;
	} while (off < len);
	return true;
}

static bool bulk_in(struct host_msc *m, void *data, uint32_t len, uint32_t *got)
{
	return dwc_host_in(m->ch_in, m->ep_in, OTG_HCCHAR_EPTYP_BULK, m->mps_in, data, len, got,
			   &m->pid_in) == DWC_OK;
}

bool host_msc_cbw(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len, uint32_t len,
		  bool in)
{
	uint8_t cbw[31] = { 'U', 'S', 'B', 'C' };

	m->tag++;
	memcpy(&cbw[4], &m->tag, 4);
	memcpy(&cbw[8], &len, 4);
	cbw[12] = in ? 0x80 : 0x00;
	cbw[13] = 0;		/* LUN */
	cbw[14] = cdb_len;
	memcpy(&cbw[15], cdb, cdb_len);
	return bulk_out(m, cbw, sizeof(cbw));
}

/* The CSW for the last CBW: true when it says passed. */
static bool csw_passed(struct host_msc *m)
{
	uint8_t csw[64];
	uint32_t n = 0;

	return bulk_in(m, csw, 13, &n) && n == 13 && memcmp(csw, "USBS", 4) == 0 &&
	       memcmp(&csw[4], &m->tag, 4) == 0 && csw[12] == 0;
}

bool host_msc_scsi_in(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len, void *data,
		      uint32_t len, uint32_t *got)
{
	uint32_t n = 0;

	if (!host_msc_cbw(m, cdb, cdb_len, len, len != 0)) {
		return false;
	}
	if (len && !bulk_in(m, data, len, &n)) {
		return false;
	}
	if (got) {
		*got = n;
	}
	return csw_passed(m);
}

bool host_msc_scsi_out(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len,
		       const void *data, uint32_t len)
{
	if (!host_msc_cbw(m, cdb, cdb_len, len, false)) {
		return false;
	}
	if (len && !bulk_out(m, data, len)) {
		return false;
	}
	return csw_passed(m);
}

void host_msc_request_sense(struct host_msc *m)
{
	const uint8_t cdb[6] = { 0x03, 0, 0, 0, 18, 0 };
	uint8_t s[18];
	uint32_t n;

	if (host_msc_scsi_in(m, cdb, 6, s, sizeof(s), &n) && n >= 14) {
		m->sense = (uint32_t)(s[2] & 0x0F) << 16 | s[12] << 8 | s[13];
	}
}

bool host_msc_read10(struct host_msc *m, uint32_t lba, uint16_t count, void *data)
{
	const uint8_t cdb[10] = { 0x28, 0, lba >> 24, lba >> 16, lba >> 8, lba, 0,
				  count >> 8, count & 0xFF, 0 };
	const uint32_t len = (uint32_t)count * m->block_size;
	uint32_t n;

	return host_msc_scsi_in(m, cdb, 10, data, len, &n) && n == len;
}

void host_msc_copy_text(volatile char *out, const uint8_t *in, unsigned n)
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
