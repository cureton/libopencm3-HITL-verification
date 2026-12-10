/*
 * Test-harness continuity check for the NUCLEO-F446ZE: run this first, after
 * fitting the jumper wires, to check the harness before the self-tests.
 * Needs no other setup; runs on the reset clock.
 *
 * Wires (README, "Test harness"): CN7-2 to CN10-32 (PB8-PB10), CN7-3 to
 * CN7-14 (PB15-PA7), CN7-4 to CN10-34 (PB9-PB11), CN7-5 to CN7-10
 * (PB13-PA5), CN7-12 to CN10-9 (PA6-PC2); and CN13 (user USB) either
 * cabled to the PC, which puts VBUS on PA9, or fitted with an OTG adapter
 * and a USB stick for usb-host-msc-selftest, which grounds ID (PA10).
 *
 * Each wire end is driven high and low while every other listed pin is
 * pulled down and then up: the wire's other end must follow all four times
 * (firm), and no other pin may (a short, or a wire on the wrong pin).
 * Pins the README says to leave free are listed too, sensed only.
 * PA10 (ID) is read with its pull-up: low means the OTG adapter, and VBUS
 * is not checked (this test never switches it on). Otherwise PA9 (VBUS
 * from the PC) is read with its pull-down and must be high.
 *
 * `make results` prints `results`; `report` says it in words, e.g.
 * "PA5-PB13 ok; PA6-PB14 OPEN; SHORT PA7/PB8; FAIL". OPEN: no link;
 * WEAK: follows only one of the pulls (a poor contact). The LED is on
 * when the harness is complete and flashes quickly when not.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/rcc.h>
#include "board.h"

/*
 * ROLE_WIRE: a jumper end, driven and sensed. ROLE_FREE: a pin the README
 * says to leave free, only sensed (a wire found on it is on the wrong
 * pin). ROLE_VBUS: +5 V USB VBUS, only ever an input. ROLE_ID: a USB ID
 * pin, read with a pull-up: low means an OTG adapter, so the USB port is
 * set up as a host and VBUS is not expected.
 */
enum role { ROLE_WIRE, ROLE_FREE, ROLE_VBUS, ROLE_ID };

enum pull { PULL_DOWN, PULL_UP, PULL_NONE };

struct pin {
	uint32_t port;
	uint16_t pin;
	enum role role;
	const char *name;
};

struct wire {
	uint8_t a, b;		/* indexes into pins[] */
};

static const struct pin pins[] = {
	{ GPIOB, GPIO8, ROLE_WIRE, "PB8" },
	{ GPIOB, GPIO10, ROLE_WIRE, "PB10" },
	{ GPIOB, GPIO15, ROLE_WIRE, "PB15" },
	{ GPIOA, GPIO7, ROLE_WIRE, "PA7" },
	{ GPIOB, GPIO9, ROLE_WIRE, "PB9" },
	{ GPIOB, GPIO11, ROLE_WIRE, "PB11" },
	{ GPIOB, GPIO13, ROLE_WIRE, "PB13" },
	{ GPIOA, GPIO5, ROLE_WIRE, "PA5" },
	{ GPIOA, GPIO6, ROLE_WIRE, "PA6" },
	{ GPIOC, GPIO2, ROLE_WIRE, "PC2" },
	{ GPIOA, GPIO0, ROLE_FREE, "PA0" },
	{ GPIOA, GPIO2, ROLE_FREE, "PA2" },
	{ GPIOA, GPIO4, ROLE_FREE, "PA4" },
	{ GPIOA, GPIO8, ROLE_FREE, "PA8" },
	{ GPIOB, GPIO6, ROLE_FREE, "PB6" },
	{ GPIOB, GPIO12, ROLE_FREE, "PB12" },
	{ GPIOC, GPIO6, ROLE_FREE, "PC6" },
	{ GPIOC, GPIO10, ROLE_FREE, "PC10" },
	{ GPIOC, GPIO12, ROLE_FREE, "PC12" },
	{ GPIOD, GPIO0, ROLE_FREE, "PD0" },
	{ GPIOG, GPIO14, ROLE_FREE, "PG14" },
	{ GPIOA, GPIO9, ROLE_VBUS, "PA9" },
	{ GPIOA, GPIO10, ROLE_ID, "PA10" },
};

static const struct wire wires[] = {
	{ 0, 1 },	/* PB8-PB10 */
	{ 2, 3 },	/* PB15-PA7 */
	{ 4, 5 },	/* PB9-PB11 */
	{ 6, 7 },	/* PB13-PA5 */
	{ 8, 9 },	/* PA6-PC2 */
};

static void board_setup(void)
{
	rcc_periph_clock_enable(RCC_GPIOA);
	rcc_periph_clock_enable(RCC_GPIOB);
	rcc_periph_clock_enable(RCC_GPIOC);
	rcc_periph_clock_enable(RCC_GPIOD);
	rcc_periph_clock_enable(RCC_GPIOG);
	led_off();
	gpio_mode_setup(LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_PIN);
}

static bool pin_get(const struct pin *p)
{
	return gpio_get(p->port, p->pin) != 0;
}

static void pin_input(const struct pin *p, enum pull pull)
{
	gpio_mode_setup(p->port, GPIO_MODE_INPUT,
			pull == PULL_UP ? GPIO_PUPD_PULLUP :
			pull == PULL_DOWN ? GPIO_PUPD_PULLDOWN : GPIO_PUPD_NONE, p->pin);
}

static void pin_output(const struct pin *p, bool hi)
{
	if (hi) {
		gpio_set(p->port, p->pin);
	} else {
		gpio_clear(p->port, p->pin);
	}
	gpio_set_output_options(p->port, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, p->pin);
	gpio_mode_setup(p->port, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, p->pin);
}

/* ---- Common part (the same on every board) ---- */

#define NPIN	(sizeof(pins) / sizeof(pins[0]))
#define NWIRE	(sizeof(wires) / sizeof(wires[0]))

struct results {
	uint32_t wire_ok;	/* bit per wire: both ends follow each other */
	uint32_t follow[NPIN];	/* bit j: pin j followed pin i (driven) firmly */
	uint32_t weak[NPIN];	/* bit j: pin j followed only against one pull */
	uint32_t shorts;	/* bit per pin seen in an unexpected link */
	uint32_t vbus_ok;	/* VBUS pin high with its pull-down (if any) */
	uint32_t otg_adapter;	/* ID pin low: USB set up as host instead */
	char report[320];	/* the same, in words */
	uint32_t pass;
	uint32_t done;
};

volatile struct results results;

static void settle(void)
{
	for (volatile uint32_t i = 0; i < 2000; i++) {
		continue;
	}
}

static void report_add(const char *s)
{
	size_t n = strlen((const char *)results.report);

	while (*s && n < sizeof(results.report) - 1) {
		results.report[n++] = *s++;
	}
	results.report[n] = '\0';
}

static int wire_of(unsigned p)
{
	for (unsigned w = 0; w < NWIRE; w++) {
		if (wires[w].a == p || wires[w].b == p) {
			return (int)w;
		}
	}
	return -1;
}

static bool partner(unsigned p, unsigned q)
{
	const int w = wire_of(p);

	return w >= 0 && wire_of(q) == w;
}

/*
 * Drive pin i high and low; every other pin is an input pulled first down,
 * then up. A pin that reads the driven level all four times is linked to
 * pin i; one that follows only when its pull opposes the drive in one
 * direction is a weak (resistive) link.
 */
static void drive(unsigned i)
{
	uint32_t firm = ~0U, any = 0;

	for (unsigned pass = 0; pass < 4; pass++) {
		const bool hi = pass & 1;
		const enum pull pull = (pass & 2) ? PULL_UP : PULL_DOWN;

		for (unsigned j = 0; j < NPIN; j++) {
			if (j != i) {
				pin_input(&pins[j], pull);
			}
		}
		pin_output(&pins[i], hi);
		settle();

		uint32_t m = 0;

		for (unsigned j = 0; j < NPIN; j++) {
			if (j != i && pins[j].role <= ROLE_FREE && pin_get(&pins[j]) == hi) {
				m |= 1U << j;
			}
		}
		firm &= m;
		if (hi != (pull == PULL_UP)) {
			any |= m;	/* the pull worked against the drive */
		}
	}
	pin_input(&pins[i], PULL_NONE);
	results.follow[i] = firm;
	results.weak[i] = any & ~firm;
}

int main(void)
{
	board_setup();

	for (unsigned i = 0; i < NPIN; i++) {
		pin_input(&pins[i], PULL_NONE);
	}

	bool otg = false;

	for (unsigned i = 0; i < NPIN; i++) {
		if (pins[i].role == ROLE_ID) {
			pin_input(&pins[i], PULL_UP);
			settle();
			otg = otg || !pin_get(&pins[i]);
			pin_input(&pins[i], PULL_NONE);
		}
	}
	results.otg_adapter = otg;

	results.vbus_ok = true;
	for (unsigned i = 0; i < NPIN && !otg; i++) {
		if (pins[i].role == ROLE_VBUS) {
			pin_input(&pins[i], PULL_DOWN);
			settle();
			results.vbus_ok = results.vbus_ok && pin_get(&pins[i]);
			pin_input(&pins[i], PULL_NONE);
		}
	}

	for (unsigned i = 0; i < NPIN; i++) {
		if (pins[i].role == ROLE_WIRE) {
			drive(i);
		}
	}

	for (unsigned w = 0; w < NWIRE; w++) {
		const unsigned a = wires[w].a, b = wires[w].b;

		if ((results.follow[a] & (1U << b)) && (results.follow[b] & (1U << a))) {
			results.wire_ok |= 1U << w;
			report_add(pins[a].name);
			report_add("-");
			report_add(pins[b].name);
			report_add(" ok; ");
		} else {
			report_add(pins[a].name);
			report_add("-");
			report_add(pins[b].name);
			report_add((results.weak[a] & (1U << b)) || (results.weak[b] & (1U << a)) ?
				   " WEAK; " : " OPEN; ");
		}
	}
	for (unsigned i = 0; i < NPIN; i++) {
		for (unsigned j = 0; j < NPIN; j++) {
			if ((results.follow[i] & (1U << j)) && !partner(i, j) &&
			    !((results.follow[j] & (1U << i)) && j < i)) {
				results.shorts |= 1U << i | 1U << j;
				report_add("SHORT ");
				report_add(pins[i].name);
				report_add("/");
				report_add(pins[j].name);
				report_add("; ");
			}
		}
	}
	for (unsigned i = 0; i < NPIN; i++) {
		if (pins[i].role == ROLE_ID && otg) {
			report_add(pins[i].name);
			report_add(" ID low: OTG adapter (USB host setup); ");
		} else if (pins[i].role == ROLE_VBUS && !otg) {
			report_add(pins[i].name);
			report_add(results.vbus_ok ? " VBUS ok; " : " VBUS LOW; ");
		}
	}

	results.pass = results.wire_ok == (1U << NWIRE) - 1 && !results.shorts &&
		       results.vbus_ok;
	report_add(results.pass ? "PASS" : "FAIL");
	results.done = 1;

	led_on();
	for (;;) {
		if (!results.pass) {
			for (volatile uint32_t i = 0; i < 200000; i++) {
				continue;
			}
			led_toggle();
		}
	}
}
