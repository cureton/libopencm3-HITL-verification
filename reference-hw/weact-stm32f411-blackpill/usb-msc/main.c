/*
 * Reference mass-storage device: firmware for an unmodified WeAct Black Pill
 * (STM32F411) plugged into a USB host board's USB-C port (OTG adapter), as
 * the device that usb-host-msc-reference-hardware reads. It stands in for a
 * shop USB stick, with a disk generated the same way every time (repeatable,
 * nothing to preload, no leftover data). Loaded with `make flash` through an
 * ST-LINK on its SWD header, like the tests (this replaces WeAct's HID
 * bootloader; see the README).
 *
 * A libopencm3 USB device (otgfs driver) using libopencm3's mass-storage
 * class (usb_msc_init()), VID:PID 1209:0002 (pid.codes test PID). The disk is
 * read-only and generated, so the host can check every byte:
 *  - 16384 blocks of 512 bytes (8 MiB);
 *  - block 0: an MBR, one partition of type 0xDA ("non-FS data") over
 *    blocks 1..16383, and the 0x55AA signature;
 *  - block n > 0: 128 little-endian words, word i = msc_word(n, i).
 * Write protected: usb_msc_init() gets no write_block (NULL), so MODE SENSE
 * reports it and WRITEs fail with DATA PROTECT.
 *
 * The serial number string is the CRC-32 of this image as it sits in flash (8
 * hex digits): it says which build the device runs.
 *
 * The board has no PA9 VBUS wire, so VBUS sensing is turned off: it is
 * powered from VBUS anyway. The LED is on while configured.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include <libopencm3/usb/msc.h>
#include <libopencm3/usb/usbd.h>
#include "board.h"
#include "image-id.h"
#include "usb-msc.h"

extern uint32_t vector_table;
extern uint32_t _data, _edata, _data_loadaddr;

static const struct usb_device_descriptor dev_descr = {
	.bLength = USB_DT_DEVICE_SIZE,
	.bDescriptorType = USB_DT_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = 0,
	.bDeviceSubClass = 0,
	.bDeviceProtocol = 0,
	.bMaxPacketSize0 = 64,
	.idVendor = MSC_VID,
	.idProduct = MSC_PID,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.iSerialNumber = 3,
	.bNumConfigurations = 1,
};

static const struct usb_endpoint_descriptor msc_endp[] = {{
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = 0x01,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = 64,
	.bInterval = 0,
}, {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = 0x82,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = 64,
	.bInterval = 0,
}};

static const struct usb_interface_descriptor msc_iface[] = {{
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 0,
	.bAlternateSetting = 0,
	.bNumEndpoints = 2,
	.bInterfaceClass = USB_CLASS_MSC,
	.bInterfaceSubClass = USB_MSC_SUBCLASS_SCSI,
	.bInterfaceProtocol = USB_MSC_PROTOCOL_BBB,
	.iInterface = 0,
	.endpoint = msc_endp,
	.extra = NULL,
	.extralen = 0,
}};

static const struct usb_interface ifaces[] = {{
	.num_altsetting = 1,
	.altsetting = msc_iface,
}};

static const struct usb_config_descriptor config_descr = {
	.bLength = USB_DT_CONFIGURATION_SIZE,
	.bDescriptorType = USB_DT_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 1,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = 0x80,
	.bMaxPower = 0x32,	/* 100 mA */
	.interface = ifaces,
};

static char serial[9];
static const char *usb_strings[] = {
	"libopencm3-HITL-verification",
	"USB MSC reference",
	serial,
};

static uint8_t usbd_control_buffer[128];

static int read_block(uint32_t lba, uint8_t *copy_to)
{
	if (lba >= MSC_BLOCKS) {
		return 1;
	}
	if (lba == 0) {
		msc_mbr(copy_to);
		return 0;
	}
	for (uint32_t i = 0; i < 128; i++) {
		const uint32_t w = msc_word(lba, i);

		memcpy(copy_to + 4 * i, &w, 4);
	}
	return 0;
}

static void set_config(usbd_device *dev, uint16_t wValue)
{
	(void)dev;
	(void)wValue;
	led_on();
}

int main(void)
{
	rcc_clock_setup_pll(&rcc_hse_25mhz_3v3[RCC_CLOCK_3V3_96MHZ]);

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOC);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	/* The image's CRC-32, as the host computes it over the .bin. */
	const uint32_t len = (uint32_t)&_data_loadaddr - (uint32_t)&vector_table +
			     ((uint32_t)&_edata - (uint32_t)&_data);

	hex32(image_crc32((const uint8_t *)&vector_table, len), serial);

	rcc_periph_clock_enable(RCC_OTGFS);
	rcc_periph_reset_pulse(RST_OTGFS);
	usbd_device *dev = usbd_init(&otgfs_usb_driver, &dev_descr, &config_descr,
				     usb_strings, 3, usbd_control_buffer,
				     sizeof(usbd_control_buffer));

	/* No PA9 VBUS wire on this board: VBUS sensing off. */
	OTG_FS_GCCFG = (OTG_FS_GCCFG & ~OTG_GCCFG_VBUSBSEN) | OTG_GCCFG_NOVBUSSENS;

	usb_msc_init(dev, 0x82, 64, 0x01, 64, "HITL", "MSC reference", "1.00",
		     MSC_BLOCKS, read_block, NULL);
	usbd_register_set_config_callback(dev, set_config);

	for (;;) {
		usbd_poll(dev);
	}
}
