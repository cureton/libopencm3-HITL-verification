/*
 * USB host test against commercial hardware: the F446's OTG FS core as a
 * USB host, reading a USB mass-storage device (a USB stick) on CN13
 * through an OTG adapter. Read-only: nothing is ever written to the stick.
 *
 * libopencm3 has no USB host stack: the host is the out-of-tree DWC host
 * driver (oot-drivers/dwc-host), with USB mass-storage bulk-only
 * transport and a few SCSI commands from app-test-lib/usb-host-msc:
 *
 *  1. Safety, before VBUS goes on: PA9 (VBUS) must be low, so no host is
 *     on CN13 (the board would back-feed it), and PA10 (ID) must be low,
 *     so an OTG adapter is fitted. Then PG6 enables the board's VBUS
 *     switch (U12): PA9 must go high, and PG7 (U12's overcurrent flag,
 *     JP4 ON, active low) must stay high.
 *  2. Core reset into forced host mode, FIFOs, then the port: connect,
 *     reset, enable, speed (full speed expected).
 *  3. Enumeration on control channels: device descriptor (8 bytes at
 *     address 0, then all 18 at address 1 after SET_ADDRESS), the
 *     configuration descriptor, the mass-storage interface (class 8,
 *     SCSI 0x06, bulk-only 0x50) and its bulk endpoints, the product
 *     strings, SET_CONFIGURATION.
 *  4. Bulk-only transport: INQUIRY, TEST UNIT READY (with REQUEST SENSE,
 *     retried: sticks report a unit attention at first), READ CAPACITY(10),
 *     READ(10) of sector 0 (0x55AA boot signature).
 *  5. Read throughput: 1 MiB of READ(10)s, 32 KiB each, from sector 0 on;
 *     then the last 32 KiB is read again and must match (CRC-32), which
 *     catches data lost or reordered in the FIFO handling.
 *
 * Wiring (README): CN13 to a USB stick through an OTG adapter (micro-B
 * plug, ID grounded), plugged in after the board is powered from CN1. Not
 * the PC cable: that is the regression setup (../st-nucleo-f446ze).
 *
 * Results are in `results` for the debugger; `stage` names where a
 * failure happened. The LED stays on when everything passes and flashes
 * quickly when anything fails.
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

/* Host channels: 0 and 1 are the driver's, for control transfers. */
#define CH_BULK_OUT	2
#define CH_BULK_IN	3

#define DEV_ADDR	1
#define TPUT_BYTES	(1024U * 1024U)
#define TPUT_CHUNK	(32U * 1024U)

enum stage {
	ST_START, ST_VBUS_PRESENT, ST_NO_OTG_ADAPTER, ST_VBUS_ON, ST_OVERCURRENT,
	ST_CORE_RESET, ST_CONNECT, ST_PORT_ENABLE, ST_DEV_DESC8, ST_SET_ADDRESS,
	ST_DEV_DESC, ST_CONF_DESC, ST_NO_MSC, ST_SET_CONFIG, ST_INQUIRY,
	ST_UNIT_READY, ST_CAPACITY, ST_READ0, ST_THROUGHPUT, ST_DONE
};

enum {
	OK_SAFE, OK_VBUS, OK_PORT, OK_ENUM, OK_MSC, OK_INQUIRY, OK_READY,
	OK_CAPACITY, OK_SECTOR0, OK_TPUT, OK_REREAD, NOK
};

struct results {
	uint32_t stage;			/* enum stage reached */
	uint32_t pa9_before, pa10_id;	/* VBUS and ID before VBUS on */
	uint32_t pa9_after, pg7_oc;	/* VBUS after, overcurrent pin (1 = ok) */
	uint32_t gsnpsid;		/* OTG core ID */
	uint32_t host_mode_ms;		/* forced host mode took effect after */
	uint32_t hprt;			/* after the port reset */
	uint32_t speed;			/* 1 full, 2 low */
	uint16_t vid, pid, bcd_usb;
	uint8_t mps0;
	uint8_t config_value;
	uint8_t msc_iface, ep_out, ep_in;
	uint16_t mps_out, mps_in;
	char manufacturer[32], product[32], serial[32];
	char inq_vendor[9], inq_product[17], inq_rev[5];
	uint32_t ready_tries;		/* TEST UNIT READYs until ready */
	uint32_t sense;			/* last sense: key << 16 | ASC << 8 | ASCQ */
	uint32_t blocks, block_size;	/* READ CAPACITY */
	uint32_t capacity_mib;
	uint16_t sig;			/* sector 0 bytes 510-511 */
	uint8_t part_type[4];		/* MBR partition types */
	uint32_t tput_kib_s;		/* KiB/s over TPUT_BYTES */
	uint32_t reread_crc[2];		/* CRC-32 of the last chunk, read twice */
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
	/* Strings before the class check, so any device is named. */
	get_string(i_manuf, results.manufacturer, sizeof(results.manufacturer));
	get_string(i_product, results.product, sizeof(results.product));
	get_string(i_serial, results.serial, sizeof(results.serial));

	/* The first mass-storage (SCSI, bulk-only) interface and its bulk pair. */
	results.stage = ST_NO_MSC;
	const bool found = host_msc_find(&msd, d, n);

	results.msc_iface = msd.iface;
	results.ep_in = msd.ep_in;
	results.ep_out = msd.ep_out;
	results.mps_in = msd.mps_in;
	results.mps_out = msd.mps_out;
	if (!found) {
		return false;
	}

	results.stage = ST_SET_CONFIG;
	if (dwc_host_control(0x00, 9, results.config_value, 0, NULL, 0, NULL) != DWC_OK) {
		return false;
	}
	results.ok |= 1U << OK_ENUM;
	return true;
}

/* ---- Mass storage ---- */

static uint32_t crc32(const uint8_t *p, uint32_t n)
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

static bool msc(void)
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
	results.ok |= 1U << OK_MSC | 1U << OK_INQUIRY;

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
	results.capacity_mib = (uint32_t)((uint64_t)results.blocks * results.block_size >> 20);
	if (results.block_size != 512 || results.blocks < 2048) {
		return false;
	}
	results.ok |= 1U << OK_CAPACITY;

	results.stage = ST_READ0;
	if (!host_msc_read10(&msd, 0, 1, buf)) {
		return false;
	}
	results.sig = buf[510] | buf[511] << 8;
	for (unsigned i = 0; i < 4; i++) {
		results.part_type[i] = buf[446 + 16 * i + 4];
	}
	if (results.sig == 0xAA55) {
		results.ok |= 1U << OK_SECTOR0;
	}

	results.stage = ST_THROUGHPUT;
	const uint16_t per = TPUT_CHUNK / 512;
	const uint32_t start = dwt_read_cycle_counter();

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

	const uint32_t last = (TPUT_BYTES - TPUT_CHUNK) / 512;

	results.reread_crc[0] = crc32(buf, TPUT_CHUNK);
	if (!host_msc_read10(&msd, last, per, buf)) {
		return false;
	}
	results.reread_crc[1] = crc32(buf, TPUT_CHUNK);
	if (results.reread_crc[0] == results.reread_crc[1]) {
		results.ok |= 1U << OK_REREAD;
	}
	return true;
}

/* ---- VBUS ---- */

static bool vbus_on(void)
{
	/* PA9 (VBUS) and PA10 (ID) as inputs; PG7 (U12 FAULT, open drain). */
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, GPIO9);
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO10);
	gpio_mode_setup(GPIOG, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO7);
	gpio_clear(GPIOG, GPIO6);
	gpio_mode_setup(GPIOG, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO6);
	delay_ms(20);

	results.pa9_before = gpio_get(GPIOA, GPIO9) != 0;
	results.pa10_id = gpio_get(GPIOA, GPIO10) != 0;
	if (results.pa9_before) {
		results.stage = ST_VBUS_PRESENT;	/* a host on CN13: never drive */
		return false;
	}
	if (results.pa10_id) {
		results.stage = ST_NO_OTG_ADAPTER;
		return false;
	}
	results.ok |= 1U << OK_SAFE;

	gpio_set(GPIOG, GPIO6);
	delay_ms(100);
	results.pa9_after = gpio_get(GPIOA, GPIO9) != 0;
	results.pg7_oc = gpio_get(GPIOG, GPIO7) != 0;
	if (!results.pa9_after) {
		results.stage = ST_VBUS_ON;
		return false;
	}
	if (!results.pg7_oc) {
		results.stage = ST_OVERCURRENT;
		gpio_clear(GPIOG, GPIO6);
		return false;
	}
	results.ok |= 1U << OK_VBUS;
	return true;
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOG);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	results.stage = ST_START;
	if (vbus_on()) {
		results.stage = ST_CORE_RESET;
		if (core_init() && port_up()) {
			results.ok |= 1U << OK_PORT;
			if (enumerate() && msc()) {
				results.stage = ST_DONE;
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
