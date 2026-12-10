/*
 * USB CDC-ACM loopback: everything the host writes to the serial port is
 * sent straight back. The LED is on while the device is configured and
 * blinks off briefly for traffic; when unconfigured it blinks slowly.
 *
 * Before USB starts, PA9 (VBUS) is checked: the OTG core only connects
 * with VBUS on PA9, which needs a jumper from PA9 to VCC on this board
 * (see usb-vbus-selftest). If it
 * isn't high with both its pull-down and pull-up on, `vbus_ok` is 0 and,
 * while unconfigured, the LED gives a short flash once a second instead of
 * the slow blink.
 *
 * Uses libopencm3's USB device stack with its OTG FS (DWC2) driver. USB is
 * polled from the main loop.
 *
 * On the NUCLEO-F446ZE this doesn't enumerate: the host stops after the
 * second GET_DESCRIPTOR (see its README's findings; the F446's OTG core is
 * Synopsys 3.20a, the F411's 2.81a). This board shows whether that follows
 * the chip or the Nucleo.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/systick.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/desig.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/usbd.h>
#include <libopencm3/usb/cdc.h>
#include "board.h"

/* pid.codes test VID/PID: for bench use only. */
#define USB_VID 0x1209
#define USB_PID 0x0001

#define EP_DATA_OUT 0x01
#define EP_DATA_IN  0x82
#define EP_NOTIFY   0x83
#define PKT_SIZE    64

static volatile uint32_t ticks_ms;

void sys_tick_handler(void)
{
	ticks_ms++;
}

static const struct usb_device_descriptor dev_desc = {
	.bLength = USB_DT_DEVICE_SIZE,
	.bDescriptorType = USB_DT_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = USB_CLASS_CDC,
	.bDeviceSubClass = 0,
	.bDeviceProtocol = 0,
	.bMaxPacketSize0 = 64,
	.idVendor = USB_VID,
	.idProduct = USB_PID,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.iSerialNumber = 3,
	.bNumConfigurations = 1,
};

static const struct usb_endpoint_descriptor comm_endp[] = { {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = EP_NOTIFY,
	.bmAttributes = USB_ENDPOINT_ATTR_INTERRUPT,
	.wMaxPacketSize = 16,
	.bInterval = 255,
} };

static const struct usb_endpoint_descriptor data_endp[] = { {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = EP_DATA_OUT,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = PKT_SIZE,
	.bInterval = 1,
}, {
	.bLength = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType = USB_DT_ENDPOINT,
	.bEndpointAddress = EP_DATA_IN,
	.bmAttributes = USB_ENDPOINT_ATTR_BULK,
	.wMaxPacketSize = PKT_SIZE,
	.bInterval = 1,
} };

static const struct {
	struct usb_cdc_header_descriptor header;
	struct usb_cdc_call_management_descriptor call_mgmt;
	struct usb_cdc_acm_descriptor acm;
	struct usb_cdc_union_descriptor cdc_union;
} __attribute__((packed)) cdcacm_functional_descriptors = {
	.header = {
		.bFunctionLength = sizeof(struct usb_cdc_header_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_HEADER,
		.bcdCDC = 0x0110,
	},
	.call_mgmt = {
		.bFunctionLength = sizeof(struct usb_cdc_call_management_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_CALL_MANAGEMENT,
		.bmCapabilities = 0,
		.bDataInterface = 1,
	},
	.acm = {
		.bFunctionLength = sizeof(struct usb_cdc_acm_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_ACM,
		.bmCapabilities = 2, /* line coding and control line state */
	},
	.cdc_union = {
		.bFunctionLength = sizeof(struct usb_cdc_union_descriptor),
		.bDescriptorType = CS_INTERFACE,
		.bDescriptorSubtype = USB_CDC_TYPE_UNION,
		.bControlInterface = 0,
		.bSubordinateInterface0 = 1,
	},
};

static const struct usb_interface_descriptor comm_iface[] = { {
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 0,
	.bAlternateSetting = 0,
	.bNumEndpoints = 1,
	.bInterfaceClass = USB_CLASS_CDC,
	.bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,
	.bInterfaceProtocol = USB_CDC_PROTOCOL_AT,
	.iInterface = 0,
	.endpoint = comm_endp,
	.extra = &cdcacm_functional_descriptors,
	.extralen = sizeof(cdcacm_functional_descriptors),
} };

static const struct usb_interface_descriptor data_iface[] = { {
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 1,
	.bAlternateSetting = 0,
	.bNumEndpoints = 2,
	.bInterfaceClass = USB_CLASS_DATA,
	.bInterfaceSubClass = 0,
	.bInterfaceProtocol = 0,
	.iInterface = 0,
	.endpoint = data_endp,
} };

static const struct usb_interface ifaces[] = { {
	.num_altsetting = 1,
	.altsetting = comm_iface,
}, {
	.num_altsetting = 1,
	.altsetting = data_iface,
} };

static const struct usb_config_descriptor config = {
	.bLength = USB_DT_CONFIGURATION_SIZE,
	.bDescriptorType = USB_DT_CONFIGURATION,
	.wTotalLength = 0,
	.bNumInterfaces = 2,
	.bConfigurationValue = 1,
	.iConfiguration = 0,
	.bmAttributes = 0x80,
	.bMaxPower = 50, /* 100 mA */
	.interface = ifaces,
};

static char serial[25];

static const char *usb_strings[] = {
	"libopencm3-HITL-verification",
	"CDC loopback",
	serial,
};

static uint8_t usbd_control_buffer[128];

static struct usb_cdc_line_coding line_coding = {
	.dwDTERate = 115200,
	.bCharFormat = USB_CDC_1_STOP_BITS,
	.bParityType = USB_CDC_NO_PARITY,
	.bDataBits = 8,
};

volatile bool configured;
volatile bool vbus_ok;	/* +5 V on PA9 at start-up */
static uint32_t last_traffic_ms;

/* One packet waiting to go back to the host while the IN endpoint is busy. */
static uint8_t pending[PKT_SIZE];
static uint16_t pending_len;

static enum usbd_request_return_codes cdcacm_control_request(usbd_device *dev,
	struct usb_setup_data *req, uint8_t **buf, uint16_t *len,
	usbd_control_complete_callback *complete)
{
	(void)dev;
	(void)complete;

	switch (req->bRequest) {
	case USB_CDC_REQ_SET_CONTROL_LINE_STATE:
		return USBD_REQ_HANDLED;
	case USB_CDC_REQ_SET_LINE_CODING:
		if (*len < sizeof(struct usb_cdc_line_coding))
			return USBD_REQ_NOTSUPP;
		line_coding = *(struct usb_cdc_line_coding *)*buf;
		return USBD_REQ_HANDLED;
	case USB_CDC_REQ_GET_LINE_CODING:
		*buf = (uint8_t *)&line_coding;
		*len = sizeof(line_coding);
		return USBD_REQ_HANDLED;
	}
	return USBD_REQ_NOTSUPP;
}

static bool in_busy;
static uint16_t last_in_len;

static void data_rx_cb(usbd_device *dev, uint8_t ep)
{
	(void)ep;
	last_traffic_ms = ticks_ms;

	if (in_busy) {
		/*
		 * IN still sending the last packet: NAK further OUT packets
		 * (set before reading, so the read doesn't re-enable OUT) and
		 * hold this one until the IN endpoint is free.
		 */
		usbd_ep_nak_set(dev, EP_DATA_OUT, 1);
		pending_len = usbd_ep_read_packet(dev, EP_DATA_OUT, pending,
						  sizeof(pending));
		if (pending_len == 0)
			usbd_ep_nak_set(dev, EP_DATA_OUT, 0);
		return;
	}

	uint8_t buf[PKT_SIZE];
	uint16_t len = usbd_ep_read_packet(dev, EP_DATA_OUT, buf, sizeof(buf));
	if (len && usbd_ep_write_packet(dev, EP_DATA_IN, buf, len)) {
		in_busy = true;
		last_in_len = len;
	}
}

static void data_tx_cb(usbd_device *dev, uint8_t ep)
{
	(void)ep;
	in_busy = false;
	if (pending_len) {
		usbd_ep_write_packet(dev, EP_DATA_IN, pending, pending_len);
		in_busy = true;
		last_in_len = pending_len;
		pending_len = 0;
		usbd_ep_nak_set(dev, EP_DATA_OUT, 0);
	} else if (last_in_len == PKT_SIZE) {
		/*
		 * A full packet with nothing behind it: end the transfer with a
		 * zero-length packet, or the host keeps waiting for more.
		 */
		usbd_ep_write_packet(dev, EP_DATA_IN, NULL, 0);
		in_busy = true;
		last_in_len = 0;
	}
}

static void cdcacm_set_config(usbd_device *dev, uint16_t wValue)
{
	(void)wValue;

	usbd_ep_setup(dev, EP_DATA_OUT, USB_ENDPOINT_ATTR_BULK, PKT_SIZE, data_rx_cb);
	usbd_ep_setup(dev, EP_DATA_IN, USB_ENDPOINT_ATTR_BULK, PKT_SIZE, data_tx_cb);
	usbd_ep_setup(dev, EP_NOTIFY, USB_ENDPOINT_ATTR_INTERRUPT, 16, NULL);

	usbd_register_control_callback(dev,
		USB_REQ_TYPE_CLASS | USB_REQ_TYPE_INTERFACE,
		USB_REQ_TYPE_TYPE | USB_REQ_TYPE_RECIPIENT,
		cdcacm_control_request);

	pending_len = 0;
	in_busy = false;
	configured = true;
}

static void usb_reset_cb(void)
{
	configured = false;
	pending_len = 0;
	in_busy = false;
}

static void board_init(void)
{
	/* 168 MHz from the 8 MHz crystal, with 48 MHz for USB. */
	board_clock_setup();
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_OTGFS);

	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	/* PA9 is only ever an input; high with either pull means +5 V. */
	vbus_ok = true;
	for (unsigned i = 0; i < 2; i++) {
		gpio_mode_setup(GPIOA, GPIO_MODE_INPUT,
				i ? GPIO_PUPD_PULLUP : GPIO_PUPD_PULLDOWN, GPIO9);
		for (volatile uint32_t d = 0; d < 10000; d++) {
			continue;
		}
		vbus_ok = vbus_ok && gpio_get(GPIOA, GPIO9);
	}
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_NONE, GPIO9);

	systick_set_clocksource(STK_CSR_CLKSOURCE_AHB);
	systick_set_reload(rcc_ahb_frequency / 1000 - 1);
	systick_clear();
	systick_interrupt_enable();
	systick_counter_enable();
}

int main(void)
{
	board_init();
	desig_get_unique_id_as_string(serial, sizeof(serial));
	usbd_device *dev = usbd_init(&otgfs_usb_driver, &dev_desc, &config,
				     usb_strings, 3, usbd_control_buffer,
				     sizeof(usbd_control_buffer));
	usbd_register_set_config_callback(dev, cdcacm_set_config);
	usbd_register_reset_callback(dev, usb_reset_cb);

	for (;;) {
		usbd_poll(dev);

		uint32_t now = ticks_ms;
		bool on;
		if (configured)
			on = now - last_traffic_ms > 30;
		else if (!vbus_ok)
			on = now % 1000 < 100;
		else
			on = (now / 500) & 1;
		if (on)
			led_on();
		else
			led_off();
	}
}
