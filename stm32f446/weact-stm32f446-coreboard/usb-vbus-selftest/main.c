/*
 * USB VBUS self-test for the libopencm3 STM32F4 OTG FS support on the
 * STM32F446, plugged into a USB host.
 *
 * The OTG FS core only connects its D+ pull-up while it sees a valid
 * B-session on its VBUS pin, PA9, unless VBUS sensing is turned off. The
 * F446's core (CID 0x2000, Synopsys 3.20a) is newer than the F411's: it
 * has GCCFG VBDEN instead of VBUSBSEN/NOVBUSSENS, and sensing off means
 * VBDEN clear plus GOTGCTL BVALOEN/BVALOVAL (B-valid override).
 * libopencm3's otgfs driver sets VBDEN on this core. This board doesn't
 * wire VBUS to PA9: a jumper from PA9 to VCC (VBUS after diode D4, about
 * 4.7 V from USB) does, so PA9 should read high. The test checks that:
 *
 *  1. Before any USB: the VBUS wire. PA9 is read (never driven) with the
 *     pull-down and then the pull-up: high both times is +5 V on the wire
 *     (pa9_state PA9_HIGH), low both times is a wire held low (PA9_LOW),
 *     following the pulls is no wire (PA9_FLOATING). vbus_ok is PA9_HIGH.
 *  2. Default: usbd_init() must leave VBDEN set (VBUSBSEN set and
 *     NOVBUSSENS clear on an older core).
 *     Then for 3 s: the B-session valid bit (GOTGCTL BSVLD), and whether
 *     the host resets and configures the device. Both must match vbus_ok.
 *  3. VBUS sensing off (B-valid override; NOVBUSSENS on an older core):
 *     the device must enumerate whatever PA9 is, which shows PA9 was what
 *     held it back.
 *
 * usb_ok is steps 2 and 3, judged against what step 1 found, so a missing
 * or wrong VBUS wire (vbus_ok = 0) is reported apart from a USB fault
 * (usb_ok = 0). pass needs both.
 *
 * The device is a bare vendor-class device (VID:PID 1209:0001, pid.codes
 * test ID) with one interface and no endpoints.
 *
 * Results are in `results` for the debugger. LED: on when everything
 * passes; blinking slowly (1 Hz) when USB behaves correctly but the VBUS
 * wire isn't at +5 V; flashing quickly when USB itself fails.
 */
#include <stdbool.h>
#include <stdint.h>
#include <libopencm3/cm3/dwt.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/usb/dwc/otg_fs.h>
#include <libopencm3/usb/usbd.h>
#include "board.h"

struct phase {
	uint32_t gccfg;		/* after usbd_init() or the change */
	uint32_t bsvld;		/* GOTGCTL BSVLD after 100 ms */
	uint32_t resets;	/* USB resets from the host */
	uint32_t configured;	/* SET_CONFIGURATION seen */
	uint32_t config_ms;	/* time to it */
};

enum pa9_state { PA9_FLOATING, PA9_HIGH, PA9_LOW };

struct results {
	uint32_t pa9_pulldown;	/* PA9 level with the pull-down on */
	uint32_t pa9_pullup;	/* PA9 level with the pull-up on */
	enum pa9_state pa9_state;
	uint32_t vbus_ok;	/* +5 V on PA9 */
	uint32_t cid;		/* OTG_FS_CID */
	uint32_t sense_default;	/* sensing on after usbd_init() (VBDEN, or VBUSBSEN) */
	struct phase dflt, nosense;
	uint32_t usb_ok;	/* USB behaved as PA9 says it should */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

/* GOTGCTL B-session valid override (RM0390); libopencm3 has no names. */
#define GOTGCTL_BVALOEN		(1U << 6)
#define GOTGCTL_BVALOVAL	(1U << 7)

static const struct usb_device_descriptor dev_desc = {
	.bLength = USB_DT_DEVICE_SIZE,
	.bDescriptorType = USB_DT_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = 0xFF,
	.bMaxPacketSize0 = 64,
	.idVendor = 0x1209,
	.idProduct = 0x0001,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.bNumConfigurations = 1,
};

static const struct usb_interface_descriptor iface_desc[] = { {
	.bLength = USB_DT_INTERFACE_SIZE,
	.bDescriptorType = USB_DT_INTERFACE,
	.bInterfaceNumber = 0,
	.bNumEndpoints = 0,
	.bInterfaceClass = 0xFF,
} };

static const struct usb_interface ifaces[] = { {
	.num_altsetting = 1,
	.altsetting = iface_desc,
} };

static const struct usb_config_descriptor config = {
	.bLength = USB_DT_CONFIGURATION_SIZE,
	.bDescriptorType = USB_DT_CONFIGURATION,
	.bNumInterfaces = 1,
	.bConfigurationValue = 1,
	.bmAttributes = 0x80,
	.bMaxPower = 50,
	.interface = ifaces,
};

static const char *usb_strings[] = {
	"libopencm3-HITL-verification",
	"VBUS self-test",
};

static uint8_t control_buffer[128];
static volatile struct phase *cur;
static uint32_t phase_start;

static uint32_t ms_since(uint32_t start)
{
	return (dwt_read_cycle_counter() - start) / (rcc_ahb_frequency / 1000U);
}

static void reset_cb(void)
{
	cur->resets++;
}

static void set_config_cb(usbd_device *dev, uint16_t wValue)
{
	(void)dev;
	(void)wValue;
	if (!cur->configured) {
		cur->config_ms = ms_since(phase_start);
	}
	cur->configured = 1;
}

/* PA9's level 1 ms after setting its pull. */
static uint32_t read_pa9(uint8_t pull)
{
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, pull, GPIO9);
	const uint32_t t = dwt_read_cycle_counter();

	while (ms_since(t) < 1) {
		continue;
	}
	return !!gpio_get(GPIOA, GPIO9);
}

/* Poll for 3 s, sampling BSVLD at 100 ms. */
static void run_phase(usbd_device *dev, volatile struct phase *p)
{
	cur = p;
	phase_start = dwt_read_cycle_counter();
	p->gccfg = OTG_FS_GCCFG;
	while (ms_since(phase_start) < 3000) {
		usbd_poll(dev);
		if (ms_since(phase_start) == 100) {
			p->bsvld = !!(OTG_FS_GOTGCTL & OTG_GOTGCTL_BSVLD);
		}
	}
}

int main(void)
{
	board_clock_setup();
	dwt_enable_cycle_counter();

	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_OTGFS);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);

	const uint32_t t = dwt_read_cycle_counter();

	/* Step 1: PA9 is only ever an input: it may be tied to +5 V. */
	results.pa9_pulldown = read_pa9(GPIO_PUPD_PULLDOWN);
	results.pa9_pullup = read_pa9(GPIO_PUPD_PULLUP);
	gpio_mode_setup(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_NONE, GPIO9);
	if (results.pa9_pulldown && results.pa9_pullup) {
		results.pa9_state = PA9_HIGH;
	} else if (!results.pa9_pulldown && !results.pa9_pullup) {
		results.pa9_state = PA9_LOW;
	} else {
		results.pa9_state = PA9_FLOATING;
	}
	results.vbus_ok = results.pa9_state == PA9_HIGH;

	gpio_mode_setup(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO11 | GPIO12);
	gpio_set_af(GPIOA, GPIO_AF10, GPIO11 | GPIO12);

	usbd_device *dev = usbd_init(&otgfs_usb_driver, &dev_desc, &config, usb_strings, 2,
				     control_buffer, sizeof(control_buffer));

	usbd_register_reset_callback(dev, reset_cb);
	usbd_register_set_config_callback(dev, set_config_cb);
	results.cid = OTG_FS_CID;
	const bool new_core = results.cid >= OTG_CID_HAS_VBDEN;

	if (new_core) {
		results.sense_default = !!(OTG_FS_GCCFG & OTG_GCCFG_VBDEN);
	} else {
		results.sense_default = (OTG_FS_GCCFG & OTG_GCCFG_VBUSBSEN) &&
					!(OTG_FS_GCCFG & OTG_GCCFG_NOVBUSSENS);
	}
	run_phase(dev, &results.dflt);

	/* VBUS sensing off: disconnect, change, reconnect. */
	usbd_disconnect(dev, true);
	if (new_core) {
		OTG_FS_GCCFG &= ~OTG_GCCFG_VBDEN;
		OTG_FS_GOTGCTL |= GOTGCTL_BVALOEN | GOTGCTL_BVALOVAL;
	} else {
		OTG_FS_GCCFG = (OTG_FS_GCCFG & ~OTG_GCCFG_VBUSBSEN) | OTG_GCCFG_NOVBUSSENS;
	}
	const uint32_t t2 = dwt_read_cycle_counter();

	while (ms_since(t2) < 500) {
		usbd_poll(dev);
	}
	usbd_disconnect(dev, false);
	run_phase(dev, &results.nosense);

	results.usb_ok = results.sense_default &&
			 results.dflt.bsvld == results.vbus_ok &&
			 results.dflt.configured == results.vbus_ok &&
			 results.nosense.configured;
	results.pass = results.vbus_ok && results.usb_ok;
	results.done = 1;

	/* On: pass. 1 Hz: only the VBUS wire is wrong. 10 Hz: USB fault. */
	const uint32_t blink_ms = results.pass ? 0 : results.usb_ok ? 1000 : 100;

	for (;;) {
		usbd_poll(dev);
		if (!blink_ms || ms_since(t) % blink_ms < blink_ms / 2) {
			led_on();
		} else {
			led_off();
		}
	}
}
