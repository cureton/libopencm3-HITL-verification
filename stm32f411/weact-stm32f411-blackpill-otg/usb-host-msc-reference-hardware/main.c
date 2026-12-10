/*
 * USB host test against the reference mass-storage device, with no PC:
 * this board (OTG FS core as host, see board.h) reads a libopencm3 USB
 * mass-storage device whose disk is generated, not stored, so every run
 * reads the same data and nothing has to be preloaded.
 *
 * The device is reference hardware: an unmodified WeAct Black Pill
 * (STM32F411) on this board's USB-C port through an OTG adapter, powered
 * by its VBUS, running reference-hw/weact-stm32f411-blackpill/usb-msc
 * (loaded beforehand, see its README). The host is the out-of-tree DWC
 * host driver (oot-drivers/dwc-host); bulk-only transport and SCSI are
 * app-test-lib/usb-host-msc.
 *
 *  1. VBUS (PA9), host mode, port reset, enumeration, as in
 *     usb-host-msc-commercial-hardware; the device must be the reference device
 *     (1209:0002) with a mass-storage interface.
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
#include "dwc-host/dwc_host.h"
#include "usb-host-msc.h"
#include "usb-msc.h"

/* Host channels: 0 and 1 are the driver's, for control transfers. */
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
static struct host_msc msd = { .ch_out = CH_BULK_OUT, .ch_in = CH_BULK_IN };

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

/* ---- Core and port ---- */

static bool core_init(void)
{
	rcc_periph_clock_enable(RCC_OTGFS);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);
	const bool ok = dwc_host_init();

	results.gsnpsid = dwc_host.gsnpsid;
	results.host_mode_ms = dwc_host.host_mode_ms;
	return ok;
}

/* Wait for a device (first time), reset the port, check full speed. */
static bool port_up(void)
{
	const enum dwc_port r = dwc_host_port_up();

	results.hprt = dwc_host.hprt;
	results.speed = dwc_host.speed;
	if (r == DWC_PORT_NO_DEVICE) {
		results.stage = ST_CONNECT;
	} else if (r == DWC_PORT_NOT_ENABLED) {
		results.stage = ST_PORT_ENABLE;
	}
	host_msc_reset_toggles(&msd);
	return r == DWC_PORT_UP;
}

/* A string by index (0: none), US English. */
static void get_string(uint8_t index, volatile char *out, unsigned size)
{
	if (index) {
		(void)dwc_host_get_string(index, 0x0409, out, size);
	}
}

/* ---- Control transfers ---- */

static bool enumerate(void)
{
	uint8_t d[255];
	uint32_t n;

	results.stage = ST_DEV_DESC8;
	dwc_host.mps0 = 8;
	if (dwc_host_control(0x80, 6, 0x0100, 0, d, 8, &n) != DWC_OK || n < 8) {
		return false;
	}
	dwc_host.mps0 = d[7];

	results.stage = ST_SET_ADDRESS;
	if (dwc_host_control(0x00, 5, DEV_ADDR, 0, NULL, 0, NULL) != DWC_OK) {
		return false;
	}
	dwc_host.addr = DEV_ADDR;
	delay_ms(10);

	results.stage = ST_DEV_DESC;
	if (dwc_host_control(0x80, 6, 0x0100, 0, d, 18, &n) != DWC_OK || n != 18 || d[1] != 1) {
		return false;
	}
	results.bcd_usb = d[2] | d[3] << 8;
	results.vid = d[8] | d[9] << 8;
	results.pid = d[10] | d[11] << 8;
	const uint8_t i_manuf = d[14], i_product = d[15], i_serial = d[16];

	results.stage = ST_CONF_DESC;
	if (dwc_host_control(0x80, 6, 0x0200, 0, d, 9, &n) != DWC_OK || n != 9) {
		return false;
	}
	uint16_t total = d[2] | d[3] << 8;

	if (total > sizeof(d)) {
		total = sizeof(d);
	}
	if (dwc_host_control(0x80, 6, 0x0200, 0, d, total, &n) != DWC_OK || n != total) {
		return false;
	}
	results.config_value = d[5];

	/* The first mass-storage (SCSI, bulk-only) interface and its bulk pair. */
	const bool found = host_msc_find(&msd, d, n);

	results.msc_iface = msd.iface;
	results.ep_in = msd.ep_in;
	results.ep_out = msd.ep_out;
	results.mps_in = msd.mps_in;
	results.mps_out = msd.mps_out;
	get_string(i_manuf, results.manufacturer, sizeof(results.manufacturer));
	get_string(i_product, results.product, sizeof(results.product));
	get_string(i_serial, results.serial, sizeof(results.serial));

	if (results.vid != MSC_VID || results.pid != MSC_PID) {
		results.stage = ST_UNKNOWN_DEVICE;
		return false;
	}
	if (!found) {
		results.stage = ST_NO_MSC;
		return false;
	}
	results.stage = ST_SET_CONFIG;
	if (dwc_host_control(0x00, 9, results.config_value, 0, NULL, 0, NULL) != DWC_OK) {
		return false;
	}
	return true;
}

/* ---- Tests ---- */

static bool msc_tests(void)
{
	uint8_t d[36];
	uint32_t n;

	results.stage = ST_INQUIRY;
	const uint8_t inq[6] = { 0x12, 0, 0, 0, 36, 0 };

	if (!host_msc_scsi_in(&msd, inq, 6, d, 36, &n) || n < 36) {
		return false;
	}
	host_msc_copy_text(results.inq_vendor, &d[8], 8);
	host_msc_copy_text(results.inq_product, &d[16], 16);
	host_msc_copy_text(results.inq_rev, &d[32], 4);
	if (strcmp((const char *)results.inq_vendor, "HITL") == 0 &&
	    strcmp((const char *)results.inq_product, "MSC reference") == 0) {
		results.ok |= 1U << OK_INQUIRY;
	}

	results.stage = ST_UNIT_READY;
	const uint8_t tur[6] = { 0 };
	bool ready = false;

	for (unsigned i = 0; i < 20 && !ready; i++) {
		results.ready_tries = i + 1;
		ready = host_msc_scsi_in(&msd, tur, 6, NULL, 0, NULL);
		if (!ready) {
			host_msc_request_sense(&msd);
			delay_ms(100);
		}
	}
	if (!ready) {
		return false;
	}
	results.ok |= 1U << OK_READY;

	results.stage = ST_CAPACITY;
	const uint8_t cap[10] = { 0x25 };

	if (!host_msc_scsi_in(&msd, cap, 10, d, 8, &n) || n != 8) {
		return false;
	}
	results.blocks = ((uint32_t)d[0] << 24 | d[1] << 16 | d[2] << 8 | d[3]) + 1;
	results.block_size = (uint32_t)d[4] << 24 | d[5] << 16 | d[6] << 8 | d[7];
	msd.block_size = results.block_size;
	if (results.block_size != 512) {
		return false;
	}
	if (results.blocks == MSC_BLOCKS) {
		results.ok |= 1U << OK_CAPACITY;
	}

	results.stage = ST_READ0;
	uint8_t mbr[512];

	msc_mbr(mbr);
	if (!host_msc_read10(&msd, 0, 1, buf)) {
		return false;
	}
	if (memcmp(buf, mbr, 512) == 0) {
		results.ok |= 1U << OK_SECTOR0;
	}

	results.stage = ST_THROUGHPUT;
	const uint16_t per = TPUT_CHUNK / 512;
	uint32_t start = dwt_read_cycle_counter();

	for (uint32_t done = 0; done < TPUT_BYTES; done += TPUT_CHUNK) {
		if (!host_msc_read10(&msd, done / 512, per, buf)) {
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
		if (!host_msc_read10(&msd, lba, per, buf)) {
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

	results.range_passed = host_msc_scsi_in(&msd, cdb, 10, buf, 512, &n);
	msd.sense = 0;
	host_msc_request_sense(&msd);
	results.range_sense = msd.sense;
	if (!results.range_passed && results.range_sense == 0x052100) {
		results.ok |= 1U << OK_RANGE;
	}

	/* MODE SENSE(6): write protected (device-specific parameter bit 7). */
	results.stage = ST_MODE_SENSE;
	const uint8_t ms6[6] = { 0x1A, 0, 0x3F, 0, 4, 0 };

	if (!host_msc_scsi_in(&msd, ms6, 6, d, 4, &n) || n < 3) {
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
	results.write_passed = host_msc_scsi_out(&msd, w10, 10, buf, 512);
	msd.sense = 0;
	host_msc_request_sense(&msd);
	results.write_sense = msd.sense;
	if (!results.write_passed && results.write_sense == 0x072700) {
		results.ok |= 1U << OK_WRITE;
	}

	/* Still in step, and block 0 unchanged. */
	results.stage = ST_AFTER;
	if (host_msc_read10(&msd, 0, 1, buf) && memcmp(buf, mbr, 512) == 0) {
		results.ok |= 1U << OK_AFTER;
	}

	/* Reset recovery: CBW of a WRITE(10), no data, then reset. */
	results.stage = ST_RECOVER;
	if (!host_msc_cbw(&msd, w10, 10, 512, false)) {
		return false;
	}
	if (!port_up() || !enumerate()) {
		return false;
	}
	results.stage = ST_RECOVER;
	if (host_msc_scsi_in(&msd, inq, 6, d, 36, &n) && n == 36 && memcmp(&d[8], "HITL", 4) == 0) {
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

	results.mps0 = dwc_host.mps0;
	results.sense = msd.sense;
	results.naks = dwc_host.naks;
	results.last_hcint = dwc_host.last_hcint;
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
