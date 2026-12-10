/*
 * USB device core test, the DUT side: firmware for an unmodified WeAct Black
 * Pill (STM32F411) plugged into the USB host board's USB-C port (OTG adapter,
 * stm32f411/weact-stm32f411-blackpill-otg), which runs
 * usb-host-core-reference-hardware against it. Loaded with `make flash`
 * through its own probe on its SWD header. Also built for the WeAct F446 core
 * board (its usb-core directory), whose newer OTG core (3.20a) takes the
 * F411's place.
 *
 * A libopencm3 USB device (otgfs driver), VID:PID 1209:0003 (pid.codes test
 * PID), that uses the parts of the USB device API the mass-storage device
 * doesn't (see usb-core.h):
 *  - Device class EF/02/01 with an interface association descriptor
 *    before interface 0, and a 32-byte vendor descriptor after it (the
 *    interface's `extra` bytes): a 111-byte configuration descriptor, sent
 *    in two packets.
 *  - Interface 0: bulk loopback (0x01 OUT, 0x81 IN, 64 bytes): every OUT
 *    packet is written back on the IN endpoint.
 *  - Interface 1: alternate setting 0 has no endpoints; alternate setting
 *    1 has interrupt IN 0x82 (8 bytes) and isochronous IN 0x83 and OUT
 *    0x03 (64 bytes), set up by the set-altsetting callback with
 *    usbd_ep_setup(). With alternate setting 1 the SOF callback writes an
 *    interrupt packet when the last one has gone, and an isochronous
 *    packet goes each frame (written as the last completes, the way audio
 *    devices do); isochronous OUT packets are checked against the
 *    pattern.
 *  - Vendor requests (CORE_REQ_*): a pattern of any length IN, a sink of
 *    any length OUT, a reply longer than wLength (CORE_REQ_OVERSIZE),
 *    the counters (struct core_stats), and
 *    usbd_ep_nak_set() / usbd_ep_stall_set() on request.
 *  - A BOS descriptor with the Microsoft OS 2.0 platform capability, and
 *    a descriptor set: WINUSB compatible ID and a DeviceInterfaceGUIDs
 *    registry property for interface 0.
 *  - An extra string (usbd_register_extra_string()), and the reset,
 *    suspend, resume and SOF callbacks, all counted.
 *
 * The serial number string is the CRC-32 of this image as it sits in flash
 * (app-test-lib/image-id.h). No VBUS wire: sensing is off. The LED is on
 * while configured.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/bos.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include <libopencm3/usb/microsoft.h>
#include <libopencm3/usb/usbd.h>
#include "board.h"
#include "image-id.h"
#include "usb-core.h"

extern uint32_t vector_table;
extern uint32_t _data, _edata, _data_loadaddr;

static const struct usb_device_descriptor dev_descr = {
	.bLength = USB_DT_DEVICE_SIZE,
	.bDescriptorType = USB_DT_DEVICE,
	.bcdUSB = 0x0201,	/* 2.01: has a BOS */
	.bDeviceClass = 0xEF,	/* miscellaneous: interface association */
	.bDeviceSubClass = 0x02,
	.bDeviceProtocol = 0x01,
	.bMaxPacketSize0 = 64,
	.idVendor = CORE_VID,
	.idProduct = CORE_PID,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.iSerialNumber = 3,
	.bNumConfigurations = 1,
};

static const struct usb_endpoint_descriptor bulk_endp[] = {{
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = CORE_EP_BULK_OUT,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = CORE_BULK_MPS,
	.bInterval = 0,
}, {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = CORE_EP_BULK_IN,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = CORE_BULK_MPS,
	.bInterval = 0,
}};

static const struct usb_endpoint_descriptor periodic_endp[] = {{
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = CORE_EP_INT_IN,
	.bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
	.wMaxPacketSize = CORE_INT_MPS,
	.bInterval = 1,
}, {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = CORE_EP_ISO_IN,
	.bmAttributes = USB_ENDPOINT_ATTR_ISOCHRONOUS,
	.wMaxPacketSize = CORE_ISO_MPS,
	.bInterval = 1,
}, {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = CORE_EP_ISO_OUT,
	.bmAttributes = USB_ENDPOINT_ATTR_ISOCHRONOUS,
	.wMaxPacketSize = CORE_ISO_MPS,
	.bInterval = 1,
}};

/* Interface 0's class-specific bytes: a vendor descriptor (filled in main). */
static uint8_t vendor_descr[CORE_VDESC_LEN];

static const struct usb_interface_descriptor loopback_iface[] = {{
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 0,
	.bAlternateSetting = 0,
	.bNumEndpoints = 2,
	.bInterfaceClass = 0xFF,
	.bInterfaceSubClass = 0,
	.bInterfaceProtocol = 0,
	.iInterface = CORE_STR_LOOPBACK,
	.endpoint = bulk_endp,
	.extra = vendor_descr,
	.extralen = sizeof(vendor_descr),
}};

static const struct usb_interface_descriptor periodic_iface[] = {{
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 1,
	.bAlternateSetting = 0,
	.bNumEndpoints = 0,
	.bInterfaceClass = 0xFF,
	.bInterfaceSubClass = 0,
	.bInterfaceProtocol = 0,
	.iInterface = CORE_STR_PERIODIC,
}, {
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 1,
	.bAlternateSetting = 1,
	.bNumEndpoints = 3,
	.bInterfaceClass = 0xFF,
	.bInterfaceSubClass = 0,
	.bInterfaceProtocol = 0,
	.iInterface = CORE_STR_PERIODIC,
	.endpoint = periodic_endp,
}};

static const struct usb_iface_assoc_descriptor loopback_assoc = {
	.bLength = USB_DT_INTERFACE_ASSOCIATION_SIZE,
	.bDescriptorType = USB_DT_INTERFACE_ASSOCIATION,
	.bFirstInterface = 0,
	.bInterfaceCount = 1,
	.bFunctionClass = 0xFF,
	.bFunctionSubClass = 0,
	.bFunctionProtocol = 0,
	.iFunction = CORE_STR_LOOPBACK,
};

static uint8_t periodic_alt;

static const struct usb_interface ifaces[] = {{
	.num_altsetting = 1,
	.iface_assoc = &loopback_assoc,
	.altsetting = loopback_iface,
}, {
	.cur_altsetting = &periodic_alt,
	.num_altsetting = 2,
	.altsetting = periodic_iface,
}};

static const struct usb_config_descriptor config_descr = {
	.bLength = USB_DT_CONFIGURATION_SIZE,
	.bDescriptorType = USB_DT_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 2,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = 0x80,
	.bMaxPower = 0x32,	/* 100 mA */
	.interface = ifaces,
};

/* ---- BOS and Microsoft OS 2.0 descriptors ---- */

static const usb_char16_t guids_name[] = u"DeviceInterfaceGUIDs";
/* REG_MULTI_SZ: one string, then an empty one. */
static const usb_char16_t guids_data[] = u"{6A1F6E4D-3C2B-4E5A-9F10-2B7C8D9E0A41}\0";

static const struct __attribute__((packed)) {
	microsoft_os_feature_compatible_id_descriptor compat;
	microsoft_os_feature_registry_property_descriptor guids;
} ms_features = {
	.compat = {
		.header = {
			.wLength = MICROSOFT_OS_FEATURE_COMPATIBLE_ID_DESCRIPTOR_SIZE,
			.wDescriptorType = MICROSOFT_OS_FEATURE_COMPATIBLE_ID,
		},
		.compatible_id = MICROSOFT_OS_COMPATIBLE_ID_WINUSB,
		.sub_compatible_id = MICROSOFT_OS_COMPATIBLE_ID_NONE,
	},
	.guids = {
		.header = {
			.wLength = 0,	/* computed */
			.wDescriptorType = MICROSOFT_OS_FEATURE_REG_PROPERTY,
		},
		.wPropertyDataType = REG_MULTI_SZ,
		.wPropertyNameLength = sizeof(guids_name),
		.PropertyName = guids_name,
		.wPropertyDataLength = sizeof(guids_data),
		.PropertyData = guids_data,
	},
};

static const microsoft_os_descriptor_function_subset_header ms_function = {
	.wLength = MICROSOFT_OS_DESCRIPTOR_FUNCTION_SUBSET_HEADER_SIZE,
	.wDescriptorType = MICROSOFT_OS_SUBSET_HEADER_FUNCTION,
	.bFirstInterface = 0,
	.bReserved = 0,
	.wTotalLength = 0,
	.feature_descriptors = &ms_features,
	.num_feature_descriptors = 2,
};

static const microsoft_os_descriptor_config_subset_header ms_config = {
	.wLength = MICROSOFT_OS_DESCRIPTOR_CONFIG_SUBSET_HEADER_SIZE,
	.wDescriptorType = MICROSOFT_OS_SUBSET_HEADER_CONFIGURATION,
	.bConfigurationValue = 0,	/* the first configuration (an index) */
	.bReserved = 0,
	.wTotalLength = 0,
	.function_subset_headers = &ms_function,
	.num_function_subset_headers = 1,
};

/* The set's total length: headers, compatible ID, registry property. */
#define MS_SET_LEN (MICROSOFT_OS_DESCRIPTOR_SET_HEADER_SIZE + \
		    MICROSOFT_OS_DESCRIPTOR_CONFIG_SUBSET_HEADER_SIZE + \
		    MICROSOFT_OS_DESCRIPTOR_FUNCTION_SUBSET_HEADER_SIZE + \
		    MICROSOFT_OS_FEATURE_COMPATIBLE_ID_DESCRIPTOR_SIZE + \
		    MICROSOFT_OS_FEATURE_REGISTRY_PROPERTY_DESCRIPTOR_SIZE_BASE + \
		    sizeof(guids_name) + sizeof(guids_data))

_Static_assert(MS_SET_LEN == CORE_MS_SET_LEN, "the host expects CORE_MS_SET_LEN");

static const microsoft_os_descriptor_set_header ms_set = {
	.wLength = MICROSOFT_OS_DESCRIPTOR_SET_HEADER_SIZE,
	.wDescriptorType = MICROSOFT_OS_SET_HEADER,
	.dwWindowsVersion = MICROSOFT_WINDOWS_VERSION_WINBLUE,
	.wTotalLength = 0,
	.vendor_code = CORE_MS_VENDOR_CODE,
	.num_config_subset_headers = 1,
	.config_subset_headers = &ms_config,
};

static const microsoft_os_descriptor_set_information ms_info = {
	.dwWindowsVersion = MICROSOFT_WINDOWS_VERSION_WINBLUE,
	.wMSOSDescriptorSetTotalLength = MS_SET_LEN,
	.bMS_VendorCode = CORE_MS_VENDOR_CODE,
	.bAltEnumCode = 0,
};

static const usb_platform_device_capability_descriptor platform_caps[] = {{
	.device_capability_descriptor = {
		.bLength = USB_DCT_PLATFORM_SIZE + MICROSOFT_OS_DESCRIPTOR_SET_INFORMATION_SIZE,
		.bDescriptorType = USB_DT_DEVICE_CAPABILITY,
		.bDevCapabilityType = USB_DCT_PLATFORM,
	},
	.bReserved = 0,
	.PlatformCapabilityUUID = MICROSOFT_OS_DESCRIPTOR_PLATFORM_CAPABILITY_ID,
	.CapabilityData = &ms_info,
}};

static const usb_bos_descriptor bos = {
	.bLength = USB_DT_BOS_SIZE,
	.bDescriptorType = USB_DT_BOS,
	.wTotalLength = 0,	/* computed */
	.bNumDeviceCaps = 1,
	.device_capability_descriptors = platform_caps,
};

static char serial[9];
static const char *usb_strings[] = {
	"libopencm3-HITL-verification",
	"USB core test",
	serial,
	"Loopback",
	"Periodic",
};

static uint8_t usbd_control_buffer[CORE_CTRL_BUF] __attribute__((aligned(4)));

/* ---- State ---- */

static usbd_device *dev;
static struct core_stats stats;
static bool periodic;		/* interface 1, alternate setting 1 */
static bool int_busy, iso_busy;
static uint32_t int_seq, iso_seq;

static void read_txf(void)
{
	for (unsigned n = 1; n <= 3; n++) {
		stats.txf[n - 1] = OTG_FS_DIEPTXF(n);
	}
}

/* ---- Endpoints ---- */

static void bulk_out_cb(usbd_device *d, uint8_t ep)
{
	uint8_t b[CORE_BULK_MPS] __attribute__((aligned(4)));
	const uint16_t n = usbd_ep_read_packet(d, ep, b, sizeof(b));

	if (usbd_ep_write_packet(d, CORE_EP_BULK_IN, b, n) != n) {
		stats.bulk_echo_fail++;
		return;
	}
	stats.bulk_pkts++;
	stats.bulk_bytes += n;
}

static void int_in_cb(usbd_device *d, uint8_t ep)
{
	(void)d;
	(void)ep;
	int_busy = false;
	stats.int_done++;
}

static void send_iso(void);

/* The next isochronous packet goes as soon as the last has: one per frame. */
static void iso_in_cb(usbd_device *d, uint8_t ep)
{
	(void)d;
	(void)ep;
	iso_busy = false;
	stats.iso_in_done++;
	if (periodic) {
		send_iso();
	}
}

static void iso_out_cb(usbd_device *d, uint8_t ep)
{
	uint8_t b[CORE_ISO_MPS] __attribute__((aligned(4)));
	const uint16_t n = usbd_ep_read_packet(d, ep, b, sizeof(b));
	uint32_t seq = 0;
	bool ok = n >= 4;

	if (ok) {
		memcpy(&seq, b, 4);
		for (uint16_t i = 4; i < n && ok; i++) {
			ok = b[i] == core_pattern(i, seq);
		}
	}
	stats.iso_out_pkts++;
	stats.iso_out_bytes += n;
	stats.iso_out_last_seq = seq;
	if (!ok) {
		stats.iso_out_bad++;
	}
}

static void send_iso(void)
{
	uint8_t b[CORE_ISO_MPS] __attribute__((aligned(4)));

	memcpy(b, &iso_seq, 4);
	for (unsigned i = 4; i < sizeof(b); i++) {
		b[i] = core_pattern(i, iso_seq);
	}
	if (usbd_ep_write_packet(dev, CORE_EP_ISO_IN, b, sizeof(b)) == sizeof(b)) {
		iso_busy = true;
		iso_seq++;
		stats.iso_in_queued++;
	} else {
		stats.iso_in_refused++;
	}
}

static void send_periodic(void)
{
	if (!int_busy) {
		const uint32_t p[2] = { int_seq, stats.sofs };

		if (usbd_ep_write_packet(dev, CORE_EP_INT_IN, p, sizeof(p)) == sizeof(p)) {
			int_busy = true;
			int_seq++;
			stats.int_queued++;
		}
	}
	if (!iso_busy) {
		send_iso();
	}
}

/* ---- Callbacks ---- */

static void reset_cb(void)
{
	stats.resets++;
	periodic = false;
	led_off();
}

static void suspend_cb(void)
{
	stats.suspends++;
}

static void resume_cb(void)
{
	stats.resumes++;
}

static void sof_cb(void)
{
	stats.sofs++;
	if (periodic) {
		send_periodic();
	}
}

static enum usbd_request_return_codes vendor_cb(usbd_device *d, struct usb_setup_data *req,
						 uint8_t **buf, uint16_t *len,
						 usbd_control_complete_callback *complete)
{
	const bool in = req->bmRequestType & USB_REQ_TYPE_IN;

	(void)complete;
	if (in && *len > stats.max_in_len) {
		stats.max_in_len = *len;
	}
	switch (req->bRequest) {
	case CORE_REQ_PATTERN: {
		if (!in) {
			return USBD_REQ_NOTSUPP;
		}
		uint16_t n = req->wValue < *len ? req->wValue : *len;

		if (n > sizeof(usbd_control_buffer)) {
			n = sizeof(usbd_control_buffer);
		}
		for (uint16_t i = 0; i < n; i++) {
			(*buf)[i] = core_pattern(i, req->wIndex);
		}
		*len = n;
		return USBD_REQ_HANDLED;
	}
	case CORE_REQ_OVERSIZE: {
		if (!in) {
			return USBD_REQ_NOTSUPP;
		}
		const uint16_t n = req->wValue < sizeof(usbd_control_buffer) ?
					   req->wValue : sizeof(usbd_control_buffer);

		for (uint16_t i = 0; i < n; i++) {
			usbd_control_buffer[i] = core_pattern(i, req->wIndex);
		}
		*buf = usbd_control_buffer;
		*len = n;	/* the whole thing, not min(n, *len) */
		return USBD_REQ_HANDLED;
	}
	case CORE_REQ_SINK:
		if (in) {
			return USBD_REQ_NOTSUPP;
		}
		stats.sink_len = req->wLength;
		stats.sink_crc = image_crc32(*buf, *len);
		return USBD_REQ_HANDLED;
	case CORE_REQ_STATS:
		if (!in) {
			return USBD_REQ_NOTSUPP;
		}
		stats.magic = CORE_MAGIC;
		read_txf();
		if (*len > sizeof(stats)) {
			*len = sizeof(stats);
		}
		memcpy(*buf, &stats, *len);
		return USBD_REQ_HANDLED;
	case CORE_REQ_NAK:
		if (in || req->wLength) {
			return USBD_REQ_NOTSUPP;
		}
		usbd_ep_nak_set(d, req->wIndex, req->wValue);
		return USBD_REQ_HANDLED;
	case CORE_REQ_STALL:
		if (in || req->wLength) {
			return USBD_REQ_NOTSUPP;
		}
		usbd_ep_stall_set(d, req->wIndex, req->wValue);
		return USBD_REQ_HANDLED;
	default:
		/* Not ours: the Microsoft OS 2.0 request, or a STALL. */
		return USBD_REQ_NEXT_CALLBACK;
	}
}

static void register_vendor(usbd_device *d)
{
	usbd_register_control_callback(d, USB_REQ_TYPE_VENDOR | USB_REQ_TYPE_DEVICE,
				       USB_REQ_TYPE_TYPE | USB_REQ_TYPE_RECIPIENT, vendor_cb);
}

static void set_config_cb(usbd_device *d, uint16_t wValue)
{
	stats.set_configs++;
	stats.last_config = wValue;
	periodic = false;
	if (wValue) {
		usbd_ep_setup(d, CORE_EP_BULK_OUT, USB_ENDPOINT_ATTR_BULK, CORE_BULK_MPS, bulk_out_cb);
		usbd_ep_setup(d, CORE_EP_BULK_IN, USB_ENDPOINT_ATTR_BULK, CORE_BULK_MPS, NULL);
		led_on();
	} else {
		led_off();
	}
	/* SET_CONFIGURATION drops the control callbacks: register again. */
	register_vendor(d);
	read_txf();
}

static void set_altsetting_cb(usbd_device *d, uint16_t wIndex, uint16_t wValue)
{
	stats.altsettings++;
	stats.last_altsetting = (uint32_t)wIndex << 8 | wValue;
	if (wIndex != 1) {
		return;
	}
	periodic = false;
	if (wValue == 1) {
		usbd_ep_setup(d, CORE_EP_INT_IN, USB_ENDPOINT_ATTR_INTERRUPT, CORE_INT_MPS, int_in_cb);
		usbd_ep_setup(d, CORE_EP_ISO_IN, USB_ENDPOINT_ATTR_ISOCHRONOUS, CORE_ISO_MPS, iso_in_cb);
		usbd_ep_setup(d, CORE_EP_ISO_OUT, USB_ENDPOINT_ATTR_ISOCHRONOUS, CORE_ISO_MPS, iso_out_cb);
		int_busy = false;
		iso_busy = false;
		periodic = true;
	}
	read_txf();
}

int main(void)
{
	board_clock_setup();

	rcc_periph_clock_enable(RCC_GPIOA);	/* USB */
	rcc_periph_clock_enable(RCC_GPIOB);	/* the LED: PC13 or PB2 */
	rcc_periph_clock_enable(RCC_GPIOC);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	/* The image's CRC-32, as the host computes it over the .bin. */
	const uint32_t len = (uint32_t)&_data_loadaddr - (uint32_t)&vector_table +
			     ((uint32_t)&_edata - (uint32_t)&_data);

	hex32(image_crc32((const uint8_t *)&vector_table, len), serial);

	vendor_descr[0] = CORE_VDESC_LEN;
	vendor_descr[1] = CORE_VDESC_TYPE;
	for (unsigned i = 2; i < CORE_VDESC_LEN; i++) {
		vendor_descr[i] = core_pattern(i, CORE_VDESC_TYPE);
	}
	stats.magic = CORE_MAGIC;

	rcc_periph_clock_enable(RCC_OTGFS);
	rcc_periph_reset_pulse(RST_OTGFS);
	dev = usbd_init(&otgfs_usb_driver, &dev_descr, &config_descr, usb_strings,
			sizeof(usb_strings) / sizeof(usb_strings[0]), usbd_control_buffer,
			sizeof(usbd_control_buffer));

	/*
	 * No PA9 VBUS wire on these boards: VBUS sensing off. On the newer
	 * core (F446, 3.20a) that is VBDEN clear and the B-session valid
	 * override (GOTGCTL BVALOEN/BVALOVAL, RM0390); on the older (F411,
	 * 2.81a) NOVBUSSENS.
	 */
	if (OTG_FS_CID >= OTG_CID_HAS_VBDEN) {
		OTG_FS_GCCFG &= ~OTG_GCCFG_VBDEN;
		OTG_FS_GOTGCTL |= (1U << 6) | (1U << 7);	/* BVALOEN, BVALOVAL */
	} else {
		OTG_FS_GCCFG = (OTG_FS_GCCFG & ~OTG_GCCFG_VBUSBSEN) | OTG_GCCFG_NOVBUSSENS;
	}

	usbd_register_extra_string(dev, CORE_STR_EXTRA, CORE_EXTRA_TEXT);
	usbd_register_bos_descriptor(dev, &bos);
	microsoft_os_register_descriptor_sets(dev, &ms_set, 1);
	usbd_register_reset_callback(dev, reset_cb);
	usbd_register_suspend_callback(dev, suspend_cb);
	usbd_register_resume_callback(dev, resume_cb);
	usbd_register_sof_callback(dev, sof_cb);
	usbd_register_set_config_callback(dev, set_config_cb);
	usbd_register_set_altsetting_callback(dev, set_altsetting_cb);
	register_vendor(dev);

	for (;;) {
		usbd_poll(dev);
	}
}
