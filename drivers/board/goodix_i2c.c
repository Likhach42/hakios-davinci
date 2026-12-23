/*
 * A Goodix GT9886-family touch screen on I2C (the part of the Xiaomi Mi 9T and many phones of its
 * generation: "goodix,gt9886"/"goodix,gt9889" on i2c7), as a source of touches for /dev/hakios-touch
 * (sys/board/input.h). Where it is, its address, interrupt, reset, supplies, how many fingers it
 * reports and the largest coordinates are the board's touch-i2c { } (board/board.h), on a board that
 * lists "touch-goodix-i2c".
 *
 * Protocol: Goodix's "Normandy" generation, as the vendor driver f4_goodix_driver_gt9886 in the
 * Xiaomi sm6150 kernel has it (goodix_ts_i2c.c, goodix_ts_core.c): registers are 16-bit, high byte
 * first; the touch report is at 0x4100 (2-byte header, 8 bytes a finger, 2-byte checksum at the end, the
 * bytes summing to 0 modulo 256), the firmware version at 0x4535 (product id "9886"). The
 * event state's bit 7 says a touch report, its bit 6 a firmware request. After a touch report the
 * event byte is cleared by writing 0 to 0x4100. This is the mainline driver goodix_gtx8.c of the
 * sm7150-mainline kernel (Normandy IC, goodix,gt9886).
 *
 * NOT YET RUN ON A PHONE: this is the first bring-up of the controller here. Nothing is uploaded to
 * it: its own firmware and configuration are expected to be in the chip, as they are when Android's
 * driver leaves it running. Begin with touchscreen=-1, which only looks and never writes.
 *
 *   I2C        done by hand (board/i2c_gpio.h) on the board's two pins, taken for each transaction
 *              and given back as they were found; if the board's sda/scl order does not answer, the
 *              two are tried the other way round once and the order that works is kept
 *   interrupt  the chip's INT, low while it has a report: only looked at, 125 times a second
 *   power      up to two regulators asked of RPMh by name, and a pin that switches the analog
 *              supply, each only where the board names it
 *
 * Boot arguments:
 *
 *   touchscreen=1    power, reset, identify, then read reports and post touches
 *   touchscreen=-1   look only: pins, then one identity read if the chip already answers; no power,
 *                    no writes
 *   touch_flip=N     bit 0 mirrors left to right, bit 1 top to bottom
 *   goodix_trace=1   the first 40 touch positions in the log
 *   goodix_steps=N   stop bring-up after the first N steps (1 pins, 2 supplies/reset low, 3 reset
 *                    released, 4 identity read, 5 reports)
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

static vm_offset_t tlmm, rsc, cmd_db;
static bool leaving, busy, on_bus, started;

HAKIOS_DEFINE_SAY(!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST) && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), __atomic_load_n(&leaving, __ATOMIC_SEQ_CST))

static void
goodix_wait_us(uint32_t us)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}

#define POLL_MS                 8
#define IDLE_LOOKS              10
#define LIFT_US                 250000
#define TROUBLE_LOOKS           125
#define TROUBLE_RESETS          3
#define TROUBLE_FORGOTTEN_US    (60 * 1000000ull)
#define SUPPLY_SETTLE_MS        300
#define RESET_LOW_MS            2
#define RESET_WAIT_MS           100
#define IDENTITY_TRIES          10
#define IDENTITY_GAP_MS         100
#define GOODIX_CONTACTS         10
#define GOODIX_SLOT_BYTES       8
#define GOODIX_POINTER_BYTES    8

#define GOODIX_REG_COORDS       0x4100  /* touch data (Normandy): header, 8-byte slots, 2-byte checksum */
#define GOODIX_REG_VERSION      0x4535  /* goodix_gtx8_fw_version: product id "9886", 4 unknown, 4 version */
#define GOODIX_TOUCH_EVENT      0x80
#define GOODIX_REQUEST_EVENT    0x40

/* ---- pins (TLMM) ------------------------------------------------------------------------------------- */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

/* which pins, and where on the bus: the board's touch-i2c { } */
#define WIRED                   (&hakios_board()->touch_i2c)
#define PIN_SDA_BOARD           ((unsigned)WIRED->sda)
#define PIN_SCL_BOARD           ((unsigned)WIRED->scl)
#define PIN_INT                 ((unsigned)WIRED->interrupt)
#define PIN_RESET               ((unsigned)WIRED->reset)
#define PIN_AVDD                ((unsigned)WIRED->analog_enable)
#define HAS_AVDD                (WIRED->analog_enable >= 0)
#define ADDRESS                 (WIRED->address)

static void
show_pin(unsigned pin, const char *what)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

	say("goodix: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u\n", pin, what, (cfg >> 2) & 15, cfg & 3,
	    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") : "input", io & 1);
}

static void
show_pins(void)
{
	say("goodix: step 1: the pins as they were found\n");
	show_pin(PIN_SDA_BOARD, "I2C data");
	show_pin(PIN_SCL_BOARD, "I2C clock");
	show_pin(PIN_INT, "interrupt");
	show_pin(PIN_RESET, "reset");
	if (HAS_AVDD) {
		show_pin(PIN_AVDD, "analog supply's switch");
	}
}

/* ---- the supplies (RPMh) ------------------------------------------------------------------------------- */

#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)
#define RSC_PHYS                (hakios_board()->rpmh.rsc)
#define RSC_SIZE                0x10000UL
#define sleep_us goodix_wait_us
#include "rpmh.h"
#undef sleep_us

#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

#include "cmd_db.h"

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	if (db == NULL || rsc == 0) {
		say("goodix: RPMh or its command database is not mapped\n");
		return 0;
	}
	if (!hakios_cmd_db_valid(db)) {
		say("goodix: no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1], db->magic[2],
		    db->magic[3]);
		return 0;
	}
	return hakios_cmd_db_address(db, CMD_DB_SIZE, name);
}

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);
	const char *problem;

	if (locking) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (locking) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("goodix: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static uint32_t io_supply_at, analog_supply_at;

static bool
supply_on(const char *name, uint32_t millivolts, uint32_t *asked)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		say("goodix: no RPMh regulator %s (address 0x%x)\n", name, base);
		return false;
	}
	say("goodix: regulator %s at 0x%x: %u mV\n", name, base, millivolts);
	*asked = base;
	return rpmh_write(address, data, 3);
}

static void
supply_off(const char *name, uint32_t *asked)
{
	uint32_t address = *asked + VRM_ENABLE, off = 0;

	if (*asked == 0) {
		return;
	}
	*asked = 0;
	say("goodix: regulator %s: vote withdrawn\n", name);
	(void)rpmh_write(&address, &off, 1);
}

/* ---- I2C by hand --------------------------------------------------------------------------------------- */

#include "i2c_gpio.h"

static struct i2c_gpio i2c_bus;
static const char not_at_rest[] = "the I2C bus is not at rest", not_acknowledged[] = "nobody acknowledged";
static const char *failed = not_acknowledged;
static unsigned refusals_said;

static uint32_t found_cfg[2], found_io[2];      /* for the board's two pins, in board order */
static bool found;
static bool swapped;                            /* the working order is scl/sda the other way round */

static unsigned
pin_index(unsigned pin)
{
	return pin == PIN_SDA_BOARD ? 0 : 1;
}

static void
bus_record(void)
{
	if (__atomic_load_n(&found, __ATOMIC_SEQ_CST)) {
		return;
	}
	found_cfg[0] = rd(GPIO_CFG(PIN_SDA_BOARD));
	found_cfg[1] = rd(GPIO_CFG(PIN_SCL_BOARD));
	found_io[0] = rd(GPIO_IO(PIN_SDA_BOARD));
	found_io[1] = rd(GPIO_IO(PIN_SCL_BOARD));
	__atomic_store_n(&found, true, __ATOMIC_SEQ_CST);
}

static void
bus_apply_order(void)
{
	i2c_bus.sda = swapped ? PIN_SCL_BOARD : PIN_SDA_BOARD;
	i2c_bus.scl = swapped ? PIN_SDA_BOARD : PIN_SCL_BOARD;
}

static void
bus_give_back(void)
{
	unsigned si = pin_index(i2c_bus.sda), ci = pin_index(i2c_bus.scl);

	i2c_bus.found_cfg[0] = found_cfg[si];
	i2c_bus.found_cfg[1] = found_cfg[ci];
	i2c_bus.found_io[0] = found_io[si];
	i2c_bus.found_io[1] = found_io[ci];
	i2c_gpio_give_back(&i2c_bus);
	__atomic_store_n(&on_bus, false, __ATOMIC_SEQ_CST);
}

static bool
bus_take(void)
{
	bus_record();
	bus_apply_order();
	i2c_bus.found_cfg[0] = found_cfg[pin_index(i2c_bus.sda)];
	i2c_bus.found_cfg[1] = found_cfg[pin_index(i2c_bus.scl)];
	i2c_bus.found_io[0] = found_io[pin_index(i2c_bus.sda)];
	i2c_bus.found_io[1] = found_io[pin_index(i2c_bus.scl)];
	__atomic_store_n(&on_bus, true, __ATOMIC_SEQ_CST);
	if (i2c_gpio_take(&i2c_bus)) {
		return true;
	}
	/* (a device stopped mid-byte can hold SDA low: clock it free, as Linux's bit-banged master does) */
	if (!i2c_gpio_level(i2c_bus.sda) && i2c_gpio_level(i2c_bus.scl)) {
		unsigned clocks = 0;

		if (i2c_gpio_unwedge(&i2c_bus, &clocks)) {
			if (refusals_said++ < 4) {
				say("goodix: the I2C bus was held low and came back after %u clocks\n", clocks);
			}
			return true;
		}
	}
	bus_give_back();
	if (refusals_said++ < 4) {
		say("goodix: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): not touched\n", i2c_bus.sda,
		    i2c_gpio_level(i2c_bus.sda), i2c_bus.scl, i2c_gpio_level(i2c_bus.scl));
	}
	failed = not_at_rest;
	return false;
}

static bool
regs_read_at(uint16_t reg, uint8_t *values, unsigned count)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	answered = i2c_gpio_read_regs16(&i2c_bus, ADDRESS, reg, values, count);
	bus_give_back();
	if (!answered) {
		failed = not_acknowledged;
	}
	return answered;
}

static bool
regs_write_at(uint16_t reg, const uint8_t *values, unsigned count)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	answered = i2c_gpio_write_regs16(&i2c_bus, ADDRESS, reg, values, count);
	bus_give_back();
	if (!answered) {
		failed = not_acknowledged;
	}
	return answered;
}

/* the same, trying the board's pin order and then the other one; the one that answers is kept */
static bool
regs_read(uint16_t reg, uint8_t *values, unsigned count)
{
	if (regs_read_at(reg, values, count)) {
		return true;
	}
	if (failed == not_acknowledged && !swapped) {
		swapped = true;
		if (regs_read_at(reg, values, count)) {
			say("goodix: the bus answers with sda=gpio%u, scl=gpio%u\n", i2c_bus.sda, i2c_bus.scl);
			return true;
		}
		swapped = false;
	}
	return false;
}

static bool
regs_write(uint16_t reg, const uint8_t *values, unsigned count)
{
	if (regs_write_at(reg, values, count)) {
		return true;
	}
	if (failed == not_acknowledged && !swapped) {
		swapped = true;
		if (regs_write_at(reg, values, count)) {
			say("goodix: the bus answers with sda=gpio%u, scl=gpio%u\n", i2c_bus.sda, i2c_bus.scl);
			return true;
		}
		swapped = false;
	}
	return false;
}

/* ---- the chip: power, reset, identity ------------------------------------------------------------------- */

#define KEPT_PINS               3
static unsigned pin_number[KEPT_PINS];
static uint32_t pin_found_cfg[KEPT_PINS], pin_found_io[KEPT_PINS];
static unsigned pins_kept;
static bool powered;

static void
pins_record(void)
{
	pins_kept = 0;
	pin_number[pins_kept++] = PIN_RESET;
	pin_number[pins_kept++] = PIN_INT;
	if (HAS_AVDD) {
		pin_number[pins_kept++] = PIN_AVDD;
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		pin_found_cfg[i] = rd(GPIO_CFG(pin_number[i]));
		pin_found_io[i] = rd(GPIO_IO(pin_number[i]));
	}
	__atomic_store_n(&powered, true, __ATOMIC_SEQ_CST);
}

static void
power_off(void)
{
	if (!__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		return;
	}
	gpio_output(PIN_RESET, false, PULL_NONE, 8);
	if (WIRED->analog_supply != NULL) {
		supply_off(WIRED->analog_supply, &analog_supply_at);
	}
	if (WIRED->io_supply != NULL) {
		supply_off(WIRED->io_supply, &io_supply_at);
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		if (pin_number[i] != PIN_RESET) {
			wr(GPIO_IO(pin_number[i]), pin_found_io[i] & 2);
		}
		wr(GPIO_CFG(pin_number[i]), pin_found_cfg[i]);
	}
	__atomic_store_n(&powered, false, __ATOMIC_SEQ_CST);
	say("goodix: powered off: in reset, what was switched on for it off again, the pins as found\n");
}

static void
reset_pulse(void)
{
	gpio_output(PIN_RESET, false, PULL_NONE, 8);
	wait_ms(RESET_LOW_MS);
	gpio_output(PIN_RESET, true, PULL_NONE, 8);
	wait_ms(RESET_WAIT_MS);
}

static void
hexline(const char *what, const uint8_t *bytes, unsigned count)
{
	char line[200];
	int n = 0;

	n += snprintf(line + n, sizeof(line) - (size_t)n, "goodix: %s:", what);
	for (unsigned i = 0; i < count && n < (int)sizeof(line) - 4; i++) {
		n += snprintf(line + n, sizeof(line) - (size_t)n, " %02x", bytes[i]);
	}
	snprintf(line + n, sizeof(line) - (size_t)n, "\n");
	say("%s", line);
}

static bool
identify(unsigned tries)
{
	uint8_t version[12] = { 0 }, event[12] = { 0 };
	bool answered = false;

	for (unsigned attempt = 0; attempt < tries && !answered && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); attempt++) {
		if (attempt != 0) {
			wait_ms(IDENTITY_GAP_MS);
		}
		answered = regs_read(GOODIX_REG_VERSION, version, sizeof(version));
	}
	if (!answered) {
		say("goodix: nobody answers at 0x%02x on gpio%u/gpio%u: %s\n", ADDRESS, PIN_SDA_BOARD, PIN_SCL_BOARD, failed);
		return false;
	}
	hexline("version at 0x4535", version, sizeof(version));
	say("goodix: product id %c%c%c%c, firmware %u.%u.%u.%u\n", version[0], version[1], version[2], version[3], version[8],
	    version[9], version[10], version[11]);
	if (memcmp(version, "9886", 4) != 0) {
		say("goodix: not a GT9886 (expected product id 9886)\n");
		return false;
	}
	if (regs_read(GOODIX_REG_COORDS, event, sizeof(event))) {
		hexline("touch data at 0x4100", event, sizeof(event));
	}
	return true;
}

static uint32_t steps = 5;
static uint32_t flip, trace;
static uint32_t panel_x, panel_y;
static unsigned contacts = GOODIX_CONTACTS;

enum bring_up { READY, NO_CHIP, STEPS_MADE };

static enum bring_up
bring_up(bool quiet)
{
	if (!quiet) {
		show_pins();
	}
	if (steps < 2) {
		return STEPS_MADE;
	}
	if (!quiet) {
		say("goodix: step 2: the chip held in reset, its supplies switched on (I/O %s, analog %s%s)\n",
		    WIRED->io_supply != NULL ? WIRED->io_supply : "not ours to switch",
		    WIRED->analog_supply != NULL ? WIRED->analog_supply : HAS_AVDD ? "behind its pin" : "not ours to switch",
		    WIRED->analog_supply != NULL && HAS_AVDD ? " and its pin" : "");
	}
	pins_record();
	gpio_output(PIN_RESET, false, PULL_NONE, 8);
	gpio_configure(PIN_INT, 0, PULL_UP, 8, false);
	wait_ms(1);
	if (WIRED->io_supply != NULL && !supply_on(WIRED->io_supply, 1800, &io_supply_at)) {
		return NO_CHIP;
	}
	if (WIRED->analog_supply != NULL && !supply_on(WIRED->analog_supply, WIRED->analog_mv, &analog_supply_at)) {
		return NO_CHIP;
	}
	if (HAS_AVDD) {
		gpio_output(PIN_AVDD, true, PULL_NONE, 8);
	}
	wait_ms(SUPPLY_SETTLE_MS);
	if (steps < 3) {
		return STEPS_MADE;
	}
	if (!quiet) {
		say("goodix: step 3: the reset let go after %u ms, the chip given %u ms\n", RESET_LOW_MS, RESET_WAIT_MS);
	}
	reset_pulse();
	if (steps < 4) {
		return STEPS_MADE;
	}
	if (!quiet) {
		say("goodix: step 4: the first transfers on the I2C bus (gpio%u, gpio%u): the chip's identity\n", PIN_SDA_BOARD,
		    PIN_SCL_BOARD);
	}
	if (!identify(IDENTITY_TRIES)) {
		return NO_CHIP;
	}
	return steps < 5 ? STEPS_MADE : READY;
}

static void
look(void)
{
	uint32_t reset_cfg = rd(GPIO_CFG(PIN_RESET)), reset_io = rd(GPIO_IO(PIN_RESET));

	say("goodix: touchscreen=-1: looking only\n");
	show_pins();
	if ((reset_cfg & CFG_OUTPUT) && !(reset_io & 2)) {
		say("goodix: the chip is held in reset as found (gpio%u drives low): it is not expected to answer\n", PIN_RESET);
	}
	say("goodix: step 4: the chip's identity, as it was left (steps 2 and 3, its power and its reset, are not made)\n");
	(void)identify(1);
	say("goodix: touchscreen=-1: nothing powered, configured or written\n");
}

/* ---- touches ------------------------------------------------------------------------------------------- */

static struct { bool down; uint32_t x, y; } contact[GOODIX_CONTACTS];
static struct { uint32_t looks, reports, bad, reads_failed, positions; } seen;

static unsigned
fingers_down(void)
{
	unsigned down = 0;

	for (unsigned id = 0; id < GOODIX_CONTACTS; id++) {
		down += contact[id].down;
	}
	return down;
}

struct goodix_frame {
	uint16_t active;
	uint16_t x[GOODIX_CONTACTS], y[GOODIX_CONTACTS];
};

static const char *decode_problem;

static bool
goodix_decode(uint8_t *buffer, unsigned touch_num, struct goodix_frame *frame)
{
	struct goodix_frame result = { 0 };
	uint16_t said = 0;
	unsigned total = 0;

	if (touch_num > contacts) {
		return false;
	}
	if (touch_num == 0) {
		*frame = result;
		return true;
	}
	for (unsigned i = 0; i < touch_num * GOODIX_SLOT_BYTES + 4; i++) {
		total += buffer[i];
	}
	if ((total & 0xff) != 0) {
		decode_problem = "checksum";
		return false;
	}
	for (unsigned i = 0; i < touch_num; i++) {
		const uint8_t *p = buffer + 2 + i * GOODIX_POINTER_BYTES;
		unsigned id = p[0] & 0x0f;
		uint32_t x = p[1] | (uint32_t)p[2] << 8;
		uint32_t y = p[3] | (uint32_t)p[4] << 8;

		if (id >= contacts || (said & (1u << id))) {
			decode_problem = "finger id";
			return false;
		}
		/* (a finger at the very edge can be reported a point past the panel: clamped below, not refused) */
		said |= (uint16_t)(1u << id);
		result.x[id] = (uint16_t)x;
		result.y[id] = (uint16_t)y;
		result.active |= (uint16_t)(1u << id);
	}
	*frame = result;
	return true;
}

static void
report(const struct goodix_frame *frame)
{
	for (uint32_t id = 0; id < GOODIX_CONTACTS; id++) {
		uint32_t x, y;

		if (!(frame->active & (1u << id))) {
			if (contact[id].down) {
				hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
				contact[id].down = false;
			}
			continue;
		}
		x = (uint32_t)frame->x[id] * 65535 / panel_x;
		y = (uint32_t)frame->y[id] * 65535 / panel_y;
		if (x > 65535) {
			x = 65535;
		}
		if (y > 65535) {
			y = 65535;
		}
		if (flip & 1) {
			x = 65535 - x;
		}
		if (flip & 2) {
			y = 65535 - y;
		}
		if (!contact[id].down) {
			if (trace && seen.positions < 40) {
				say("goodix: finger %u down at %u, %u (of %u x %u)\n", id, frame->x[id], frame->y[id], panel_x, panel_y);
			}
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
		seen.positions++;
	}
}

static void
release(void)
{
	const struct goodix_frame nobody = { 0 };

	report(&nobody);
}

/* One report: the header and first slot, then the rest if it says more than one finger. */
static bool
report_read(uint8_t *buffer, unsigned *touch_num, uint8_t *event_state)
{
	unsigned num;
	bool answered;

	*touch_num = 0;
	if (!regs_read(GOODIX_REG_COORDS, buffer, 4 + GOODIX_SLOT_BYTES)) {
		return false;
	}
	*event_state = buffer[0];
	if ((buffer[0] & GOODIX_TOUCH_EVENT) != GOODIX_TOUCH_EVENT) {
		return true;
	}
	num = buffer[1] & 0x0f;
	if (num > contacts) {
		return false;
	}
	if (num > 1) {
		answered = regs_read((uint16_t)(GOODIX_REG_COORDS + 4 + GOODIX_SLOT_BYTES),
		    buffer + 4 + GOODIX_SLOT_BYTES, (num - 1) * GOODIX_SLOT_BYTES);
		if (!answered) {
			return false;
		}
	}
	*touch_num = num;
	return true;
}

/* ---- the thread ------------------------------------------------------------------------------------------ */

static bool looking_only;
static struct { unsigned failures, resets; uint64_t last_good_us, last_failure_us; } trouble;

/*
 * A full power cycle of the controller: the analog supply off, a moment's rest, then the regular
 * power-up (supply, reset, identity).  The controller occasionally stops answering or returns
 * reports that fail their checksum; a reset pulse alone does not bring it back, but cutting its
 * LDO does.  Called from the polling thread, so it also unwedges a stuck I2C bus first.
 */
static bool
chip_power_cycle(unsigned attempt)
{
	enum bring_up made;

	power_off();
	wait_ms(50);
	{
		/* give SDA a few clocks if the controller was holding it low */
		unsigned clocks = 0;

		bus_apply_order();
		i2c_bus.found_cfg[0] = found_cfg[pin_index(i2c_bus.sda)];
		i2c_bus.found_cfg[1] = found_cfg[pin_index(i2c_bus.scl)];
		i2c_bus.found_io[0] = found_io[pin_index(i2c_bus.sda)];
		i2c_bus.found_io[1] = found_io[pin_index(i2c_bus.scl)];
		if (!i2c_gpio_level(i2c_bus.sda) || !i2c_gpio_level(i2c_bus.scl)) {
			bool came_back = i2c_gpio_unwedge(&i2c_bus, &clocks);

			i2c_gpio_give_back(&i2c_bus);
			say("goodix: recovery %u: the I2C bus %s after %u clocks\n", attempt,
			    came_back ? "came back" : "IS STILL NOT AT REST", clocks);
		}
	}
	made = bring_up(true);
	if (made != READY) {
		power_off();
		say("goodix: recovery %u: no answer after power cycle\n", attempt);
		return false;
	}
	trouble.failures = 0;
	trouble.resets = 0;
	trouble.last_good_us = now_us();
	seen.bad = 0;
	say("goodix: recovery %u: the touch screen is back\n", attempt);
	return true;
}


static bool
begin(void)
{
	__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		return false;
	}
	return true;
}

static void
done(void)
{
	__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
}

static void
heard(uint64_t now)
{
	trouble.failures = 0;
	trouble.last_good_us = now;
	if (trouble.resets != 0 && now - trouble.last_failure_us >= TROUBLE_FORGOTTEN_US) {
		trouble.resets = 0;
	}
}

static bool
poll_once(unsigned tick)
{
	uint8_t buffer[4 + GOODIX_SLOT_BYTES * GOODIX_CONTACTS], event_state = 0, clear = 0;
	struct goodix_frame frame;
	unsigned touch_num = 0;
	bool pending = !gpio_get(PIN_INT), down = fingers_down() != 0, got;
	uint64_t now;

	if (!pending && !down && tick % IDLE_LOOKS != 0) {
		return true;
	}
	seen.looks++;
	got = report_read(buffer, &touch_num, &event_state);
	now = now_us();
	if (got && (event_state & GOODIX_TOUCH_EVENT) == GOODIX_TOUCH_EVENT) {
		bool decoded = goodix_decode(buffer, touch_num, &frame);

		if (!decoded) {
			/*
			 * The report is read in two transfers (the header and first finger, then the rest when
			 * there are more). When the number of fingers changes between the two, the halves do not
			 * belong together: the checksum fails. The chip has the next report ready at once, so
			 * read it once more before counting this one as lost (a finger at the edge used to fail
			 * the range check here; it is clamped now).
			 */
			uint8_t again_state = 0;
			unsigned again_num = 0;

			goodix_wait_us(500);
			if (report_read(buffer, &again_num, &again_state) &&
			    (again_state & GOODIX_TOUCH_EVENT) == GOODIX_TOUCH_EVENT) {
				event_state = again_state;
				touch_num = again_num;
				now = now_us();
				decoded = goodix_decode(buffer, touch_num, &frame);
			}
		}
		if (decoded) {
			heard(now);
			seen.reports++;
			report(&frame);
			(void)regs_write(GOODIX_REG_COORDS, &clear, 1);
		} else {
			seen.bad++;
			trouble.last_failure_us = now;
			if (seen.bad <= 4) {
				say("goodix: a report that cannot be one: state 0x%02x, %u fingers, %s\n", event_state,
				    touch_num, decode_problem != NULL ? decode_problem : "unreadable");
			}
			(void)regs_write(GOODIX_REG_COORDS, &clear, 1);
			if (down && now - trouble.last_good_us >= LIFT_US) {
				say("goodix: nothing believable for %u ms with a finger down: lifted\n",
				    (unsigned)((now - trouble.last_good_us) / 1000));
				release();
			}
			if (++trouble.failures >= TROUBLE_LOOKS) {
				release();
				say("goodix: %u looks in a row without a report (%u reads failed in all); resets made for that before: %u of %u\n",
				    trouble.failures, seen.reads_failed, trouble.resets, TROUBLE_RESETS);
				if (trouble.resets++ >= TROUBLE_RESETS) {
					return false;
				}
				reset_pulse();
				if (!identify(IDENTITY_TRIES)) {
					return false;
				}
				trouble.failures = 0;
			}
		}
	} else if (got) {
		/* the chip answered: a run of failed looks ends here, even with no finger in this report */
		if (!down) {
			heard(now);
		} else {
			trouble.failures = 0;
		}
		if ((event_state & GOODIX_REQUEST_EVENT) == GOODIX_REQUEST_EVENT && seen.bad < 4) {
			say("goodix: firmware request event (state 0x%02x), ignored\n", event_state);
		}
		if (event_state != 0) {
			(void)regs_write(GOODIX_REG_COORDS, &clear, 1);
		}
	} else {
		seen.bad++;
		seen.reads_failed++;
		trouble.last_failure_us = now;
		if (seen.bad <= 4) {
			say("goodix: a report not read: %s\n", failed);
		}
		if (down && now - trouble.last_good_us >= LIFT_US) {
			say("goodix: nothing believable for %u ms with a finger down: lifted\n",
			    (unsigned)((now - trouble.last_good_us) / 1000));
			release();
		}
		if (++trouble.failures >= TROUBLE_LOOKS) {
			release();
			say("goodix: %u looks in a row without a report (%u reads failed in all); resets made for that before: %u of %u\n",
			    trouble.failures, seen.reads_failed, trouble.resets, TROUBLE_RESETS);
			if (trouble.resets++ >= TROUBLE_RESETS) {
				return false;
			}
			reset_pulse();
			if (!identify(IDENTITY_TRIES)) {
				return false;
			}
			trouble.failures = 0;
		}
	}
	if (tick % (60 * 1000 / POLL_MS) == 0) {
		say("goodix: so far %u reports in %u looks (%u without one, %u reads failed), %u finger positions; interrupt line reads %s\n",
		    seen.reports, seen.looks, seen.bad, seen.reads_failed, seen.positions, gpio_get(PIN_INT) ? "high" : "low");
	}
	return true;
}

static void
goodix_thread(__unused void *parameter, __unused wait_result_t result)
{
	bool supplied = WIRED->io_supply != NULL || WIRED->analog_supply != NULL;
	enum bring_up made;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (tlmm == 0) {
		say("goodix: the pins could not be mapped\n");
		thread_terminate(current_thread());
		return;
	}
	if (looking_only) {
		if (begin()) {
			look();
			done();
		}
		thread_terminate(current_thread());
		return;
	}
	if (supplied) {
		rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
		cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	if (!begin()) {
		thread_terminate(current_thread());
		return;
	}
	if (supplied && (rsc == 0 || cmd_db == 0)) {
		say("goodix: RPMh or its command database could not be mapped\n");
		made = NO_CHIP;
	} else {
		made = bring_up(false);
	}
	if (made != READY) {
		if (made == STEPS_MADE) {
			say("goodix: stopping here (goodix_steps=%u)\n", steps);
		} else {
			say("goodix: touch screen unavailable\n");
		}
		power_off();
		done();
		thread_terminate(current_thread());
		return;
	}
	done();
	say("goodix: step 5: touch screen ready, %u x %u, %u fingers; the interrupt line (gpio%u) is looked at every %u ms\n",
	    panel_x, panel_y, contacts, PIN_INT, POLL_MS);
	trouble.last_good_us = now_us();
	for (unsigned tick = 1; begin(); tick++) {
		if (!poll_once(tick)) {
			release();
			say("goodix: the chip does not come back; power-cycling it\n");
			{
				unsigned attempt = 1, wait = 1000;

				while (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
					if (chip_power_cycle(attempt++)) {
						break;
					}
					wait_ms(wait);
					if (wait < 10000) {
						wait += 1000;
					}
				}
				if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
					done();
					break;
				}
			}
		}
		done();
		wait_ms(POLL_MS);
	}
	thread_terminate(current_thread());
}

void
hakios_goodix_i2c_init(void)
{
	const struct hakios_board *b = hakios_board();
	int32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	looking_only = enabled == -1;
	if (b == NULL || b->pins.tlmm == 0) {
		say("goodix: disabled: the SoC file does not say where the pins are (pins { })\n");
		return;
	}
	if (WIRED->sda == WIRED->scl || WIRED->address == 0 || WIRED->interrupt == WIRED->reset) {
		say("goodix: disabled: the board file does not say how the controller is wired (touch-i2c { })\n");
		return;
	}
	if ((WIRED->io_supply != NULL || WIRED->analog_supply != NULL) && (b->rpmh.cmd_db == 0 || b->rpmh.rsc == 0)) {
		say("goodix: disabled: touch-i2c { } names a supply, and the SoC file does not say where RPMh is (rpmh { })\n");
		return;
	}
	if (WIRED->analog_supply != NULL && WIRED->analog_mv == 0) {
		say("goodix: disabled: touch-i2c { } names an analog supply without its voltage (analog-millivolts)\n");
		return;
	}
	contacts = WIRED->contacts;
	panel_x = WIRED->max_x;
	panel_y = WIRED->max_y;
	if (contacts == 0 || contacts > GOODIX_CONTACTS || panel_x == 0 || panel_y == 0 || panel_x > 0xffff || panel_y > 0xffff) {
		say("goodix: disabled: touch-i2c { } contacts %u and coordinates %u x %u are out of range\n", contacts, panel_x, panel_y);
		return;
	}
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	hakios_input_set_exit_fingers(contacts);
	PE_parse_boot_argn("goodix_trace", &trace, sizeof(trace));
	PE_parse_boot_argn("goodix_steps", &steps, sizeof(steps));
	if (steps == 0) {
		say("goodix: goodix_steps=0: nothing is done\n");
		return;
	}
	__atomic_store_n(&started, true, __ATOMIC_SEQ_CST);
	if (kernel_thread_start(goodix_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&started, false, __ATOMIC_SEQ_CST);
		say("goodix: cannot start the touch screen's thread\n");
	}
}

void
hakios_goodix_i2c_quiesce(void)
{
	unsigned clocks = 0;

	if (!__atomic_load_n(&started, __ATOMIC_SEQ_CST)) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 100 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(1000);
	}
	if (tlmm == 0) {
		return;
	}
	if (__atomic_load_n(&on_bus, __ATOMIC_SEQ_CST)) {
		bus_apply_order();
		i2c_gpio_stop(&i2c_bus);
		{
			unsigned si = pin_index(i2c_bus.sda), ci = pin_index(i2c_bus.scl);

			i2c_bus.found_cfg[0] = found_cfg[si];
			i2c_bus.found_cfg[1] = found_cfg[ci];
			i2c_bus.found_io[0] = found_io[si];
			i2c_bus.found_io[1] = found_io[ci];
		}
		i2c_gpio_give_back(&i2c_bus);
		__atomic_store_n(&on_bus, false, __ATOMIC_SEQ_CST);
		if (!i2c_gpio_level(i2c_bus.sda) || !i2c_gpio_level(i2c_bus.scl)) {
			bool came_back = i2c_gpio_unwedge(&i2c_bus, &clocks);

			i2c_gpio_give_back(&i2c_bus);
			if (came_back) {
				say("goodix: at the run's end: a transfer cut off: the bus came back after %u clocks\n", clocks);
			} else {
				say("goodix: at the run's end: a transfer cut off: THE I2C BUS IS NOT AT REST (gpio%u reads %u, gpio%u reads %u)\n",
				    i2c_bus.sda, i2c_gpio_level(i2c_bus.sda), i2c_bus.scl, i2c_gpio_level(i2c_bus.scl));
			}
		} else {
			say("goodix: at the run's end: a transfer cut off: ended, the bus at rest\n");
		}
	}
	if (__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		say("goodix: at the run's end: %u reports in %u looks\n", seen.reports, seen.looks);
	}
	power_off();
}
