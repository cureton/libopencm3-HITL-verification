/*
 * USB mass storage, bulk-only transport (BOT) and SCSI, over the DWC
 * host driver (oot-drivers/dwc-host): what the host tests need to talk
 * to a USB stick or the reference device. Test code, not a class driver:
 * one LUN, no error recovery beyond what a test does itself.
 */
#ifndef USB_HOST_MSC_H
#define USB_HOST_MSC_H

#include <stdbool.h>
#include <stdint.h>

struct host_msc {
	uint8_t ch_out, ch_in;		/* host channels to use (not 0 or 1) */
	uint8_t iface, ep_out, ep_in;	/* from host_msc_find() */
	uint16_t mps_out, mps_in;
	uint32_t pid_out, pid_in;	/* data toggles */
	uint32_t tag;			/* the last CBW's tag */
	uint32_t block_size;		/* for host_msc_read10(): READ CAPACITY's */
	uint32_t sense;			/* host_msc_request_sense(): key << 16 | ASC << 8 | ASCQ */
};

/*
 * The first mass-storage, SCSI, bulk-only interface in a configuration
 * descriptor, and its bulk pair; toggles reset. False if there is none.
 */
bool host_msc_find(struct host_msc *m, const uint8_t *conf, uint32_t len);

/* Both bulk toggles back to DATA0 (after a port reset or SET_CONFIGURATION). */
void host_msc_reset_toggles(struct host_msc *m);

/* A CBW only: len bytes to follow, in or out. */
bool host_msc_cbw(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len, uint32_t len,
		  bool in);

/* One SCSI command, data in (len may be 0); true when the CSW says passed. */
bool host_msc_scsi_in(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len, void *data,
		      uint32_t len, uint32_t *got);

/* One SCSI command, data out; true when the CSW says passed. */
bool host_msc_scsi_out(struct host_msc *m, const uint8_t *cdb, uint8_t cdb_len,
		       const void *data, uint32_t len);

/* REQUEST SENSE into m->sense (unchanged if it fails). */
void host_msc_request_sense(struct host_msc *m);

/* READ(10) of count blocks of m->block_size bytes. */
bool host_msc_read10(struct host_msc *m, uint32_t lba, uint16_t count, void *data);

/* INQUIRY text: printable ASCII, padding (spaces or NULs) trimmed; out[n + 1]. */
void host_msc_copy_text(volatile char *out, const uint8_t *in, unsigned n);

#endif
