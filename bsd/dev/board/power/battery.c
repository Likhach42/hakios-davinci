/*
 * The battery, as the phone's resident UEFI reports it (feature battery-uefi).
 *
 * On a phone whose charger is behind the audio DSP (qcom,battery-charger over PMIC GLINK) rather
 * than a fuel gauge of its own, the resident UEFI carries Qualcomm's charger drivers.  xnuloader owns that firmware context on core 0,
 * polls it, and publishes a read-only cache; XNU only consumes that cache.
 * Charger limits and JEITA protection therefore remain firmware-owned.
 *
 * What is read is only believed while it is new: a cache whose loader has stopped polling still looks whole, and
 * an audio DSP that has stopped answering simply says nothing more. The source in use that has said nothing new
 * for BATTERY_QUIET_SECONDS is taken for quiet: its temperature is no longer handed out (-273), which the
 * flashlight's guard takes for trouble (darwin_battery_went_quiet()), and this is said once, and once again when
 * it speaks again. A quiet audio DSP gives way to the loader's cache while that is new.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/loader.h>
#include <sys/board/drivers.h>
#include <sys/board/battery.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "battery_core.h"
/* what is said goes to the loader's log as it is said, and to the kernel's (board/log.h) */
#include "log.h"
#define printf darwin_say

#include "mmio.h"
/* the PMIC arbiter and its transfers (board/spmi.h); darwin_spmi_lock() is board/buttons.c's */
#include "spmi.h"

#define LOADER_BATTERY_MAGIC            0x2154544142574452ULL
#define LOADER_BATTERY_VERSION          1
#define LOADER_BATTERY_VALID            (1u << 0)
#define LOADER_BATTERY_PRESENT          (1u << 1)
#define LOADER_BATTERY_CHARGER_PRESENT  (1u << 2)
#define LOADER_BATTERY_VOLTAGE_VALID    (1u << 3)
#define LOADER_BATTERY_CHARGING         (1u << 4)
#define LOADER_BATTERY_SOC_ESTIMATED    (1u << 5)
#define LOADER_PAGE_SIZE                0x4000UL

struct loader_battery {
	uint64_t magic;
	uint32_t version, size;
	volatile uint32_t sequence;
	uint32_t flags;
	int32_t soc_percent, voltage_mv, current_ma, temperature_c;
	uint32_t charger_action, polls, failures, reserved;
};

static volatile struct loader_battery *shared_battery;
static int battery_soc_percent = -1, battery_voltage_mv = -1, battery_current_ma;
static int battery_temperature_c = -273, battery_present, battery_charger_present;
static int battery_charging, battery_soc_estimated, battery_charger_action = -1;
static uint64_t battery_updates, battery_failures;

SYSCTL_NODE(_kern, OID_AUTO, darwin, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "the values Darwin's drivers keep");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_soc, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_percent, 0, "battery state of charge, 0..100 percent, or -1 if unknown");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_voltage_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_voltage_mv, 0, "battery voltage in millivolts, or -1 if unknown");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_current_ma, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_current_ma, 0, "battery current reported by Qualcomm firmware, in milliamps");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_temperature_c, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_temperature_c, 0, "battery temperature reported by Qualcomm firmware, in Celsius");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_present, 0, "1 if Qualcomm firmware reports a battery");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_charger_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_present, 0, "1 if Qualcomm firmware reports an attached charger");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_charging, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charging, 0, "1 while an attached charger is charging a non-full battery");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_soc_estimated, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_estimated, 0, "1 only when SOC had to be estimated from voltage");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_charger_action, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_action, 0, "last Qualcomm charger action, for diagnostics");

/* what was loaded so far is loaded before what follows (the loader writes the cache on another core) */
static inline void
barrier(void)
{
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dmb ishld" ::: "memory");
#else
	__asm__ volatile ("" ::: "memory");     /* (the host tests on another processor) */
#endif
}

static bool
battery_snapshot(struct loader_battery *out)
{
	uint32_t before, after;

	for (unsigned retry = 0; retry < 4; retry++) {
		before = shared_battery->sequence;
		if (before & 1) continue;
		barrier();
		memcpy(out, (const void *)(uintptr_t)shared_battery, sizeof(*out));
		barrier();
		after = shared_battery->sequence;
		if (before == after && !(after & 1)) return true;
	}
	return false;
}

static int battery_source_dsp, battery_source_qg;

/*
 * When the source in use last said something new (mach_absolute_time): the loader's cache when its polls or its
 * sequence have moved on since the last look, the audio DSP's battery manager at every report. Written under
 * battery_report_lock; read without it (a 64-bit word: read whole).
 */
#define BATTERY_QUIET_SECONDS   60
static uint64_t battery_fresh_at;
static bool battery_heard;              /* the source in use has said something in this run */
static bool battery_quiet_said;         /* that it went quiet was said, and not yet that it speaks again */
static bool battery_dsp_gave_way;       /* the audio DSP went quiet and the loader's cache was passed on again */
static uint32_t loader_polls, loader_sequence;  /* the cache's at the last whole look */

static const char *
battery_source_name(void)
{
	return battery_source_dsp ? "the audio DSP's battery manager" : "xnuloader's cache";
}

/* nothing new from the source in use for BATTERY_QUIET_SECONDS, at `now` */
static bool
battery_silent_at(uint64_t now)
{
	uint64_t limit, fresh_at = __atomic_load_n(&battery_fresh_at, __ATOMIC_RELAXED);

	nanoseconds_to_absolutetime(BATTERY_QUIET_SECONDS * NSEC_PER_SEC, &limit);
	return __atomic_load_n(&battery_heard, __ATOMIC_RELAXED) && now > fresh_at && now - fresh_at >= limit;
}

/* The same, and said when it changes: once on going quiet, once on speaking again. */
static bool
battery_quiet(void)
{
	bool quiet = battery_silent_at(mach_absolute_time());

	if (__atomic_exchange_n(&battery_quiet_said, quiet, __ATOMIC_RELAXED) != quiet) {
		if (quiet) {
			printf("battery: nothing new from %s for %d s: the battery's temperature is taken for unknown until there is\n",
			    battery_source_name(), BATTERY_QUIET_SECONDS);
		} else {
			printf("battery: %s has news again: the battery's temperature is known again (%d C)\n", battery_source_name(),
			    battery_temperature_c);
		}
	}
	return quiet;
}

/*
 * A temperature that no cell has -- a thermistor open or shorted, a word of the firmware's status that is something
 * else (the loader passes it on unchecked), a number of the DSP's near the int's end -- is not a temperature: it is
 * taken for "not known" (-273). Taken as it was, a cell said to be at -400 C was cool enough for the flashlight's
 * guard, one at 6553 C kept the light off for good, and one near the int's end was multiplied past it for Darwin.
 */
#define BATTERY_COLDEST_C       (-40)
#define BATTERY_HOTTEST_C       100
static bool battery_temperature_was_known;      /* a temperature that can be was taken in this run */

static int
battery_plausible_c(int c)
{
	if (c < BATTERY_COLDEST_C || c > BATTERY_HOTTEST_C) {
		return -273;
	}
	__atomic_store_n(&battery_temperature_was_known, true, __ATOMIC_RELAXED);
	return c;
}

/* for others in the kernel (the flashlight's thermal guard): -273 while it is not known, or no longer */
int
darwin_battery_temperature(void)
{
	return battery_quiet() ? -273 : battery_temperature_c;
}

/*
 * For the flashlight's guard: a temperature known earlier in this run is no longer reported -- its source went
 * quiet holding one, or what it says now cannot be a temperature (battery_plausible_c()). Never true where no
 * battery was ever heard of, nor where no temperature that can be was ever said.
 */
bool
darwin_battery_went_quiet(void)
{
	return __atomic_load_n(&battery_temperature_was_known, __ATOMIC_RELAXED) &&
	       (battery_quiet() || battery_temperature_c == -273);
}

static int battery_shown_tenths = -1;   /* what iOS is shown, tenths of a percent (-1: nothing yet) */
/*
 * Boot-arg battery_shown=N (a test): iOS is shown N percent whatever the cell says, the rest (voltage, current, the
 * charger, the temperature) as it is -- for iOS's own low-battery alert at 19, an alert to look at on purpose
 * (the Metal plug-in's binning once left one out of most frames while a finger moved on it). The log's battery lines say N
 * as well.
 */
static uint32_t battery_shown_override = ~0u;

SYSCTL_INT(_kern_darwin, OID_AUTO, battery_shown, CTLFLAG_RD | CTLFLAG_LOCKED, &battery_shown_tenths, 0,
    "the charge iOS is shown, tenths of a percent: the firmware's when the voltage agrees, else the voltage's (-1 if none)");


/*
 * How long the charge lasts, for Darwin's power source to say beside the percentage (battery_core.h has what is
 * said when; after the idea of the OnePlus Nord 2 port's piece 0701). The current of every reading that is handed
 * on, the loader's or the audio DSP's, goes into the one average; the charge is the gauge's count of it, or the full
 * charge the gauge has learnt at the percentage shown -- so a phone whose only source is the loader's cache, which
 * has neither, is never told a time, and one whose audio DSP reports is.
 * Boot-arg battery_time=0: nothing is averaged and nothing of it is said to Darwin, whose power source is then as
 * it was before this (no TimeRemaining, AvgTimeToEmpty or AvgTimeToFull at all).
 */
static struct bat_time battery_time;
static uint32_t battery_time_wanted = ~0u;      /* (~0: the boot-arg is not read yet) */
static int battery_minutes = BAT_TIME_UNKNOWN, battery_average_ma;
static int battery_time_said_way = 2;           /* which way the charge went when a time was last said in the log */
static int battery_full_uah;                    /* (below, with the audio DSP's other figures) */

SYSCTL_INT(_kern_darwin, OID_AUTO, battery_minutes, CTLFLAG_RD | CTLFLAG_LOCKED, &battery_minutes, 0,
    "minutes until the battery is empty, or full while it takes charge; -1 not known, -2 not worked out (battery_time=0)");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_average_ma, CTLFLAG_RD | CTLFLAG_LOCKED, &battery_average_ma, 0,
    "the battery's current averaged over about a minute, in milliamps, more than 0 while it takes charge");

/* What is handed on gets its minutes, and the average its look. Under battery_report_lock, as all of a report. */
static void
battery_time_tell(struct darwin_battery_state *state)
{
	uint64_t now_ns;
	int way, minutes;

	if (battery_time_wanted == ~0u) {
		battery_time_wanted = 1;
		PE_parse_boot_argn("battery_time", &battery_time_wanted, sizeof(battery_time_wanted));
	}
	if (!battery_time_wanted) {
		state->minutes_to_empty = state->minutes_to_full = battery_minutes = BAT_TIME_OFF;
		return;
	}
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	way = bat_time_way(state->external, state->status);
	bat_time_look(&battery_time, way, state->current_ua, now_ns / NSEC_PER_MSEC);
	/* (no battery: no time. The average is the look's own way, which is this reading's unless its current cannot be) */
	minutes = state->present && battery_time.way == way ? bat_time_minutes(&battery_time,
	    bat_time_charge_uah(state->charge_uah, state->full_uah > 0 ? state->full_uah : battery_full_uah,
	    state->percent_hundredths), state->full_uah > 0 ? state->full_uah : battery_full_uah) : BAT_TIME_UNKNOWN;
	battery_average_ma = battery_time.average_ua / 1000;
	if (minutes >= 0 && battery_time_said_way != way) {
		/* (once each time the charge turns: what Darwin is told can be read beside it, userland's battery_test) */
		battery_time_said_way = way;
		printf("battery: at %d mA on average, %d min until it is %s: said to Darwin from here on\n", battery_average_ma,
		    minutes, way > 0 ? "full" : "empty");
	}
	battery_minutes = minutes;
	state->minutes_to_empty = way < 0 ? minutes : BAT_TIME_UNKNOWN;
	state->minutes_to_full = way > 0 ? minutes : BAT_TIME_UNKNOWN;
}

/*
 * DarwinBatteryReport() takes one caller at a time, and two threads call it: the loader's readings here and the audio DSP's
 * battery manager (darwin_battery_report()). Both at once had the service's properties replaced under the other's
 * update, or two power sources made at the first reading. The lock is held around each report, and the readings
 * here look again under it whether the DSP has taken over. The values kept for the sysctls and for the flashlight's
 * guard are taken under it too, with the look at which source is in use: the loader's readings took theirs after
 * the look, unlocked, and a report of the DSP's that came in between -- its first, or its first after it had gone
 * quiet -- was written over by the cache's, the DSP then the source and its temperature, its charge not the ones
 * kept until it reported again.
 */
static LCK_GRP_DECLARE(battery_lock_group, "hakios-battery");
static LCK_MTX_DECLARE(battery_report_lock, &battery_lock_group);
extern void darwin_tl(const char *format, ...) __printflike(1, 2);

/*
 * The firmware's reading as iOS's power source wants it (iokit/Kernel/BoardBattery.cpp): the charge judged by
 * darwin_battery_core.h, the current the other way round (iOS's is more than 0 while the battery takes charge), and
 * charging only while charge goes in -- on a computer's port the phone can draw more than the port gives, and is
 * then on a charger and not charging, as iOS says of a battery on hold. Not while the audio DSP's battery manager
 * reports (darwin_battery_report): it knows better.
 */
static void
battery_tell_ios(const struct loader_battery *sample)
{
	const int mv = (sample->flags & LOADER_BATTERY_VOLTAGE_VALID) ? sample->voltage_mv : -1;
	const int external = (sample->flags & LOADER_BATTERY_CHARGER_PRESENT) != 0;
	/* (a current that cannot be is none: battery_core.h, BAT_MOST_MA) */
	const int ma = sample->current_ma >= -BAT_MOST_MA && sample->current_ma <= BAT_MOST_MA ? sample->current_ma : 0;
	const int gaining = external && ma < BAT_GAINING_MA;
	struct darwin_battery_state state;

	if (battery_source_dsp) {
		return;
	}
	battery_shown_tenths = bat_shown_tenths(battery_shown_tenths,
	    bat_estimate_tenths(sample->soc_percent, (sample->flags & LOADER_BATTERY_SOC_ESTIMATED) != 0, mv, ma), gaining);
	if (battery_shown_override <= 100) {
		battery_shown_tenths = (int)battery_shown_override * 10;
	}
	memset(&state, 0, sizeof(state));
	state.percent_hundredths = battery_shown_tenths * 10;
	state.voltage_uv = mv > 0 ? mv * 1000 : 0;
	state.current_ua = -ma * 1000;
	state.temperature_hundredths = battery_plausible_c(sample->temperature_c) * 100;
	state.present = (sample->flags & LOADER_BATTERY_PRESENT) != 0;
	state.external = external;
	/* (POWER_SUPPLY_STATUS_*: charging 1, discharging 2, not charging 3, full 4) */
	state.status = !external ? 2 : gaining ? 1 : battery_shown_tenths >= 1000 ? 4 : 3;
	lck_mtx_lock(&battery_report_lock);
	if (!battery_source_dsp) {
		/* The QG's raw linear percentage is rough (it said 33% while the status bar drew 13%), so for QG report
		 * the smoothed charge iOS is shown; the loader cache's own figure is kept as reported. */
		if (battery_source_qg && battery_shown_tenths >= 0) {
			battery_soc_percent = (battery_shown_tenths + 5) / 10;
		}
		battery_time_tell(&state);
		DarwinBatteryReport(&state);
	}
	lck_mtx_unlock(&battery_report_lock);
	{
		uint64_t now_ns;

		/* (a line a look, beside the thermal ones: darwin/tools/frames.py shows what the battery did in each phase) */
		absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
		darwin_tl("tl: b at %llu shown %d mv %d ma %d c %d external %d\n", now_ns / 1000, battery_shown_tenths, mv,
		    -ma, battery_plausible_c(sample->temperature_c), external);
	}
}

/* board/pmic_adc.c: the battery's temperature measured by the PMIC's ADC, tenths of a degree; false: not known */
extern bool darwin_pmic_adc_battery(int *dc);

/* ---- the PMIC's own fuel gauge: PM6150's QG over SPMI (feature battery-qg) ----------------------------- */

/*
 * The QG block at slave << 8 | 0x48 (qgauge@4800): its filtered voltage and current samples are little endian;
 * Linux's qcom_qg.c (drivers/power/supply/qcom_qg.c) gives the conversions. Its current is the opposite sign of
 * battery.c's (positive while charging there), so it is negated here to keep this file's discharge-positive way.
 * The QG knows no charger and no temperature; a net current into the cell is taken for a charger charging it.
 */
#define BATTERY_QG_REG_AVG_VOLTAGE      0x80
#define BATTERY_QG_REG_AVG_CURRENT      0x82
#define BATTERY_QG_REG_LAST_VOLTAGE     0xc0
#define BATTERY_QG_REG_LAST_CURRENT     0xc2

static struct darwin_spmi battery_qg_arb;
static uint32_t battery_qg_channel;
static bool battery_qg_mapped, battery_qg_said;
static int battery_qg_min_mv = 3400, battery_qg_max_mv = 4400;
static const char *battery_qg_name = "the PMIC's QG";
static uint64_t battery_qg_reads, battery_qg_failures;

static const char *
battery_qg_read_regs(uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem;

	darwin_spmi_lock();
	problem = darwin_spmi_read(darwin_spmi_observer(&battery_qg_arb, battery_qg_channel), reg, bytes, count);
	darwin_spmi_unlock();
	return problem;
}


/* ---- the PM6150's charger (SMB5: charger@1000 on SPMI slave 0) ------------------------------------------ */

/*
 * Linux's drivers/power/supply/qcom_smbx.c (pm8150b_match_data, smb5_init_seq): the charger block is at
 * 0x1000 in the PM6150's SPMI register space, its registers span pages 0x10..0x16 (one arbiter channel
 * each, slave 0). Without this the phone runs on the bootloader's last state: no charge enable, USB input
 * suspended and a 500 mA input limit, so on a computer's port the battery only drains. Every write goes
 * through the arbiter like the QG's reads; a page that is not ours to write is left alone.
 */
#define BATTERY_CHARGER_FIRST_PAGE      0x10
#define BATTERY_CHARGER_PAGES           8

static bool battery_charger_pages[BATTERY_CHARGER_PAGES];
static uint32_t battery_charger_channel[BATTERY_CHARGER_PAGES];
static vm_offset_t battery_charger_write[BATTERY_CHARGER_PAGES];
static bool battery_charger_ok;
static uint32_t battery_charger_failures;
static bool battery_charger_usb_online;
static int battery_charger_state;

static const char *
battery_charger_read16(uint16_t addr, uint8_t *value)
{
	unsigned page = (addr >> 8) - BATTERY_CHARGER_FIRST_PAGE;
	const char *problem;

	if (page >= BATTERY_CHARGER_PAGES || !battery_charger_pages[page]) {
		return "no channel";
	}
	darwin_spmi_lock();
	problem = darwin_spmi_read(darwin_spmi_observer(&battery_qg_arb, battery_charger_channel[page]),
	    (uint8_t)addr, value, 1);
	darwin_spmi_unlock();
	return problem;
}

static bool
battery_charger_update16(uint16_t addr, uint8_t mask, uint8_t value)
{
	unsigned page = (addr >> 8) - BATTERY_CHARGER_FIRST_PAGE;
	uint8_t now, want, back = 0;
	const char *problem;

	if (page >= BATTERY_CHARGER_PAGES || battery_charger_write[page] == 0) {
		return false;
	}
	darwin_spmi_lock();
	problem = darwin_spmi_read(darwin_spmi_observer(&battery_qg_arb, battery_charger_channel[page]),
	    (uint8_t)addr, &now, 1);
	if (problem == NULL) {
		want = (uint8_t)((now & ~mask) | (value & mask));
		if (want != now) {
			problem = darwin_spmi_write(battery_charger_write[page], (uint8_t)addr, want);
			if (problem == NULL) {
				problem = darwin_spmi_read(darwin_spmi_observer(&battery_qg_arb,
				    battery_charger_channel[page]), (uint8_t)addr, &back, 1);
			}
			if (problem == NULL && back != want) {
				problem = "did not read back";
			}
		}
	}
	darwin_spmi_unlock();
	if (problem != NULL) {
		battery_charger_failures++;
		if (battery_charger_failures <= 8) {
			printf("battery: charger 0x%04x mask 0x%02x <- 0x%02x: %s\n", addr, mask, value & mask, problem);
		}
		return false;
	}
	return true;
}

/* Mask write to a command register whose bits self-clear (CMD_HVDCP_2): no read-back equality check. */
static void
battery_charger_cmd16(uint16_t addr, uint8_t mask, uint8_t value)
{
	unsigned page = (addr >> 8) - BATTERY_CHARGER_FIRST_PAGE;
	uint8_t now;
	const char *problem;

	if (page >= BATTERY_CHARGER_PAGES || battery_charger_write[page] == 0) {
		return;
	}
	darwin_spmi_lock();
	problem = darwin_spmi_read(darwin_spmi_observer(&battery_qg_arb, battery_charger_channel[page]),
	    (uint8_t)addr, &now, 1);
	if (problem == NULL) {
		uint8_t want = (uint8_t)((now & ~mask) | (value & mask));

		problem = darwin_spmi_write(battery_charger_write[page], (uint8_t)addr, want);
	}
	darwin_spmi_unlock();
	if (problem != NULL) {
		battery_charger_failures++;
		printf("battery: charger cmd 0x%04x <- 0x%02x: %s\n", addr, value & mask, problem);
	}
}

/* What the charger's own status says: USB power present, and its charging state (STATUS_1 bits 2:0). */
static void
battery_charger_status(void)
{
	uint8_t path = 0, status = 0;

	if (battery_charger_read16(0x110b, &path) != NULL) {
		return;
	}
	if (battery_charger_read16(0x1006, &status) != NULL) {
		return;
	}
	battery_charger_usb_online = (path & 0x10) != 0 && (path & 0x01) != 0;
	battery_charger_state = status & 0x07;
}

static void
battery_charger_init(void)
{
	static const struct { uint16_t addr; uint8_t mask, val; } seq[] = {
		{ 0x1340, 0x01, 0x00 },         /* USBIN_CMD_IL: not suspended */
		{ 0x1544, 0x12, 0x10 },         /* TYPE_C_MODE_CFG: try sink */
		{ 0x1546, 0x07, 0x10 },         /* VCONN control, as mainline (source bit; outside the 3-bit mask) */
		{ 0x154c, 0x01, 0x01 },         /* debug access source, unoriented */
		{ 0x1550, 0x04, 0x04 },         /* exit state: selected source upper ref */
		{ 0x1358, 0x80, 0x00 },         /* TYPE_C_CFG: no APSD start on CC */
		{ 0x154a, 0x1f, 0x17 },         /* debug access sink */
		{ 0x1153, 0x02, 0x00 },         /* OTG_CFG: VBUS under software control */
		{ 0x107d, 0xff, 250 },          /* recharge at 98% SOC */
		{ 0x1042, 0x01, 0x01 },         /* CHARGING_ENABLE_CMD: charging enabled */
		{ 0x135b, 0xc0, 0x40 },         /* HVDCP_PULSE_COUNT_MAX: QC2 pulse ceiling 9 V (not 12 V) */
		{ 0x1360, 0xff, 3 },            /* USBIN_ADAPTER_ALLOW: USBIN_ADAPTER_ALLOW_5V_OR_9V (5 V and 9 V allowed) */
		{ 0x1362, 0x6c, 0x4c },         /* USBIN_OPTIONS_1_CFG: HVDCP_EN + AUTH_ALG + BC1P2 auto, no HVDCP autonomous */
		{ 0x1366, 0x01, 0x01 },         /* USBIN_ICL_OPTIONS: USBIN_MODE_CHG */
		{ 0x1342, 0x01, 0x00 },         /* CMD_ICL_OVERRIDE: off */
		{ 0x1065, 0x10, 0x00 },         /* USBIN_LOAD_CFG: no ICL override after APSD */
		{ 0x1653, 0xff, 0x00 },         /* SNARL_BARK_BITE_WD_CFG: watchdog off */
		{ 0x1651, 0xc2, 0x00 },         /* WD_CFG: watchdog off */
		{ 0x1380, 0x9c, 0x9c },         /* USBIN_AICL_OPTIONS_CFG: AICL on */
		{ 0x1070, 0xff, 122 },          /* FLOAT_VOLTAGE_CFG: 4.4 V (mainline's formula) */
		{ 0x1061, 0xff, 39 },           /* FAST_CHARGE_CURRENT_CFG: 1.95 A at 50 mA a step */
		{ 0x1370, 0xff, 30 },           /* USBIN_CURRENT_LIMIT_CFG: 1.5 A, AICL ramps from here */
		{ 0x1661, 0x03, 0x00 },         /* AICL_RERUN_TIME_CFG: 3 s */
	};
	uint32_t enabled = 1;
	uint8_t before[4] = { 0 }, after[4] = { 0 };
	unsigned mapped = 0, applied = 0;

	if (battery_qg_arb.core == 0) {
		return;
	}
	/* charger_init=0: leave the PM6150's charger as the bootloader made it (default 1: apply SMB5's init). */
	if (PE_parse_boot_argn("charger_init", &enabled, sizeof(enabled)) && enabled == 0) {
		printf("battery: charger_init=0: the PM6150's charger left as the bootloader made it\n");
		return;
	}
	for (unsigned p = 0; p < BATTERY_CHARGER_PAGES; p++) {
		uint16_t id = (uint16_t)(BATTERY_CHARGER_FIRST_PAGE + p);
		int ch = darwin_spmi_find(&battery_qg_arb, id, NULL);

		if (ch < 0) {
			continue;
		}
		battery_charger_channel[p] = (uint32_t)ch;
		battery_charger_pages[p] = true;
		mapped++;
		if (darwin_spmi_channel_owner(&battery_qg_arb, (uint32_t)ch) == battery_qg_arb.system) {
			battery_charger_write[p] = darwin_spmi_map_write(&battery_qg_arb, (uint32_t)ch);
		}
	}
	if (mapped == 0) {
		printf("battery: no charger channels of the PM6150 found\n");
		return;
	}
	(void)battery_charger_read16(0x1006, &before[0]);
	(void)battery_charger_read16(0x1007, &before[1]);
	(void)battery_charger_read16(0x110b, &before[2]);
	(void)battery_charger_read16(0x1107, &before[3]);
	for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
		if (battery_charger_update16(seq[i].addr, seq[i].mask, seq[i].val)) {
			applied++;
		}
	}
	(void)battery_charger_read16(0x1006, &after[0]);
	(void)battery_charger_read16(0x1007, &after[1]);
	(void)battery_charger_read16(0x110b, &after[2]);
	(void)battery_charger_read16(0x1107, &after[3]);
	battery_charger_status();
	battery_charger_ok = true;
	printf("battery: PM6150 charger: %u channels, %u of %u writes; status %02x/%02x path %02x icl %02x -> "
	    "status %02x/%02x path %02x icl %02x (USB %s, state %d)\n", mapped, applied,
	    (unsigned)(sizeof(seq) / sizeof(seq[0])), before[0], before[1], before[2], before[3],
	    after[0], after[1], after[2], after[3], battery_charger_usb_online ? "present" : "no",
	    battery_charger_state);
}

/*
 * QC 9 V (HVDCP) charge profile for an 18 W adapter (9 V 2 A label): PMIC runs APSD/auth, we send FORCE_9V once and limit currents.
 * Register addresses and sequence follow Xiaomi's downstream PM6150/SMB5 driver (smb5-reg.h, smb5-lib.c):
 *   USBIN_OPTIONS_1_CFG  0x1362: HVDCP_EN 0x04, HVDCP_AUTH_ALG 0x40, BC1P2 auto detect 0x08 (set once in charger_init)
 *   USBIN_ADAPTER_ALLOW  0x1360: USBIN_ADAPTER_ALLOW_5V_OR_9V = 3 (set once in charger_init, not toggled per poll)
 *   HVDCP_PULSE_MAX      0x135B: bits 7:6 = 0x40 (QC2 pulse count capped at 9 V, set once in charger_init)
 *   CMD_HVDCP_2          0x1343: FORCE_9V bit 0x10 (self-clearing; stock sends it from hvdcp_3p0_auth_done)
 *   APSD_STATUS          0x1307: APSD_DTC_STATUS_DONE 0x01, QC_CHARGER 0x02
 *   APSD_RESULT          0x1308: mask 0x7f; SMB5 table values: SDP 0x01, OCP 0x02, CDP 0x04, DCP 0x08,
 *                        FLOAT 0x10, HVDCP2 0x28, HVDCP3 0x48 (0x00 while a detection cycle is running)
 *   QC_CHANGE_STATUS     0x1309: bit 1 (0x02) = VBUS is at 9 V
 *   DCDC_FSW_SEL         0x1150: switcher frequency byte from smb5-lib's table (5 V 600 kHz -> 15, 9 V 1050 kHz -> 8)
 *   FAST_CHARGE_CURRENT  0x1061: 50 mA a step (hardware max 3.5 A);  USBIN_CURRENT_LIMIT_CFG 0x1370: 50 mA a step
 *   BAT_TEMP_STATUS      0x100D: hard hot/cold (and AFP) bits 0x0f, soft hot/cold bits 0x30
 *
 * Policy: the PMIC's own APSD/HVDCP engine does plug-in detection and authentication. We never write APSD_RERUN and
 * never toggle HVDCP_EN or adapter allowance in the poll (manual rerun + disabling HVDCP mid-handshake read a stale
 * DONE bit with result 0x00 and power-cycled USBIN on a live host). Like downstream hvdcp_3p0_auth_done, we send
 * FORCE_9V once per poll (at most 3 per attach) only AFTER APSD is DONE with a QC result while QC_9V is not yet set.
 * Elevated current/FSW limits are applied only when QC_9V is confirmed this tick, and written only on change.
 */
static int battery_qc_icl_ma = -1, battery_qc_fccc_ma = -1, battery_qc_fsw = -1;

static bool
battery_qc_on(void)
{
	static int cached = -1;

	if (cached < 0) {
		uint32_t en = 1;

		/* charger_qc=0: this driver sends no FORCE_9V and changes no current limits or switcher frequency (PMIC stays on charger_init's base setup; default 1: stock FORCE_9V after QC APSD with a thermal/SOC-limited profile on confirmed 9 V). */
		if (PE_parse_boot_argn("charger_qc", &en, sizeof(en)) && en == 0) {
			cached = 0;
		} else {
			cached = 1;
		}
	}
	return cached != 0;
}

static void
battery_qc_limits(int icl_ma, int fccc_ma, uint8_t temp_st, const char *why, bool force)
{
	if (!force && icl_ma == battery_qc_icl_ma && fccc_ma == battery_qc_fccc_ma) {
		return;
	}
	bool ok_icl = battery_charger_update16(0x1370, 0xff, (uint8_t)(icl_ma / 50));
	bool ok_fccc = battery_charger_update16(0x1061, 0xff, (uint8_t)(fccc_ma / 50));

	if (ok_icl) {
		battery_qc_icl_ma = icl_ma;
	}
	if (ok_fccc) {
		battery_qc_fccc_ma = fccc_ma;
	}
	printf("battery: qc: %s: ICL=%d mA, FCCC=%d mA (temp_st=0x%02x)\n", why, icl_ma, fccc_ma, (unsigned)temp_st);
}

/* Pure charge profile decision (host-tested): elevated limits only on confirmed 9 V in the normal temp window. */
static void
battery_qc_policy_values(int soc, bool nine_v, uint8_t temp_st, int *icl_out, int *fccc_out)
{
	if (soc < 0) soc = 0;
	if (soc > 100) soc = 100;
	if (!nine_v) {
		*icl_out = 1500, *fccc_out = 1950;
	} else if ((temp_st & 0x0f) != 0) {
		*icl_out = 1000, *fccc_out = 1000;
	} else if ((temp_st & 0x30) != 0) {
		*icl_out = 1500, *fccc_out = 1600;
	} else {
		/* 9 V 2 A adapter ceiling on input (2.0 A, with AICL on); cell FCCC up to 3.2 A (~14 W into cell) with SOC taper */
		*icl_out = 2000;
		*fccc_out = soc < 60 ? 3200 : soc < 80 ? 2400 : 1600;
	}
}

/* APSD classification (downstream smb5-lib.c): QC_CHARGER status bit means HVDCP; result 0x28/0x48 = HVDCP2/HVDCP3. */
static bool
battery_qc_result_is_qc(uint8_t apsd_st, uint8_t res)
{
	res &= 0x7f;
	return (apsd_st & 0x02) != 0 || res == 0x28 || res == 0x48;
}

/* Pure passive tick decision from status registers already read (host-tested): no register side effects here. */
static void
battery_qc_passive_decision(bool usb_online, bool st_ok, uint8_t apsd_st, uint8_t apsd_res, uint8_t qc_st,
    int soc, bool temp_ok, uint8_t temp_st, int *icl_out, int *fccc_out, uint8_t *fsw_out, bool *nine_v_out)
{
	uint8_t ts = temp_ok ? temp_st : (uint8_t)0x10;  /* unknown temperature status -> soft thermal limit */
	bool nine_v = usb_online && st_ok && (apsd_st & 0x01) != 0 &&
	    battery_qc_result_is_qc(apsd_st, apsd_res) && (qc_st & 0x02) != 0;

	*nine_v_out = nine_v;
	*fsw_out = nine_v ? 8 : 15;                     /* 9 V: 1050 kHz (8); otherwise 5 V: 600 kHz (15) */
	battery_qc_policy_values(soc, nine_v, ts, icl_out, fccc_out);
}

/*
 * Stock FORCE_9V (CMD_HVDCP_2 0x1343, bit 0x10), as smb5's hvdcp_3p0_auth_done handler sends it for QC2:
 * only AFTER APSD is DONE with a non-zero QC result (never rerunning or interrupting APSD), only while
 * QC_9V is not confirmed, and at most BATTERY_QC_FORCE_9V_MAX_TRIES times per USB attach.
 */
#define BATTERY_QC_FORCE_9V_MAX_TRIES 3
static int battery_qc_force_tries;

static bool
battery_qc_should_force_9v(bool usb_online, bool st_ok, uint8_t apsd_st, uint8_t apsd_res, uint8_t qc_st, int tries)
{
	if (!usb_online || !st_ok || tries < 0 || tries >= BATTERY_QC_FORCE_9V_MAX_TRIES) {
		return false;
	}
	if (!(apsd_st & 0x01) || (apsd_res & 0x7f) == 0 || !battery_qc_result_is_qc(apsd_st, apsd_res)) {
		return false;
	}
	return (qc_st & 0x02) == 0;
}

static void
battery_hvdcp_poll(int soc)
{
	if (!battery_qc_on() || !battery_charger_ok) {
		return;
	}
	battery_charger_status();

	uint8_t apsd_st = 0, res = 0, qc_st = 0, ts = 0;
	bool st_ok = battery_charger_read16(0x1307, &apsd_st) == NULL &&
	    battery_charger_read16(0x1308, &res) == NULL &&
	    battery_charger_read16(0x1309, &qc_st) == NULL;
	bool temp_ok = battery_charger_read16(0x100d, &ts) == NULL;

	/* Reset the per-attach FORCE_9V budget when USB goes away or a completed APSD proves a non-QC source. */
	if (!battery_charger_usb_online || (st_ok && !(apsd_st & 0x01)) ||
	    (st_ok && (res & 0x7f) != 0 && !battery_qc_result_is_qc(apsd_st, res))) {
		battery_qc_force_tries = 0;
	}

	if (battery_qc_should_force_9v(battery_charger_usb_online, st_ok, apsd_st, res, qc_st, battery_qc_force_tries)) {
		battery_qc_force_tries++;
		battery_charger_cmd16(0x1343, 0x10, 0x10);      /* CMD_HVDCP_2: FORCE_9V (self-clearing) */
		printf("battery: qc: APSD done QC (st=0x%02x res=0x%02x qc_st=0x%02x), sent FORCE_9V (%d/%d)\n",
		    (unsigned)apsd_st, (unsigned)(res & 0x7f), (unsigned)qc_st,
		    battery_qc_force_tries, BATTERY_QC_FORCE_9V_MAX_TRIES);
	}

	int icl = 1500, fccc = 1950;
	uint8_t fsw = 15;
	bool nine_v = false;

	battery_qc_passive_decision(battery_charger_usb_online, st_ok, apsd_st, res, qc_st,
	    soc, temp_ok, ts, &icl, &fccc, &fsw, &nine_v);

	const char *why = nine_v ? "9V profile (PMIC confirmed 9 V)"
	    : !battery_charger_usb_online ? "USB offline (5 V limits)"
	    : !st_ok ? "status read failed (5 V limits)"
	    : !(apsd_st & 0x01) || (res & 0x7f) == 0 ? "APSD in progress (5 V limits)"
	    : !battery_qc_result_is_qc(apsd_st, res) ? "non-QC source (5 V limits)"
	    : "QC adapter still on 5 V (5 V limits)";

	{
		static int last_qc_key = -1;
		int key = ((int)apsd_st << 24) | ((int)(res & 0x7f) << 16) | ((int)qc_st << 8) |
		    (nine_v ? 0x80 : 0) | (st_ok ? 0x40 : 0) | (battery_charger_usb_online ? 0x20 : 0);

		if (key != last_qc_key) {
			last_qc_key = key;
			printf("battery: qc: status APSD st=0x%02x res=0x%02x qc_st=0x%02x -> %s (usb_online=%d nine_v=%d)\n",
			    (unsigned)apsd_st, (unsigned)(res & 0x7f), (unsigned)qc_st, why,
			    (int)battery_charger_usb_online, nine_v ? 1 : 0);
		}
	}
	battery_qc_limits(icl, fccc, temp_ok ? ts : (uint8_t)0x10, why, false);
	if (fsw != battery_qc_fsw) {
		if (battery_charger_update16(0x1150, 0xff, fsw)) {
			battery_qc_fsw = fsw;
			printf("battery: qc: FSW %s (reg 0x1150=%u), APSD st=0x%02x res=0x%02x qc_st=0x%02x\n",
			    nine_v ? "9 V 1050 kHz" : "5 V 600 kHz", (unsigned)fsw,
			    (unsigned)apsd_st, (unsigned)res, (unsigned)qc_st);
		}
	}
}

/* One survey of the gauge, in the loader's sample layout so the rest of the driver treats both alike. */
static bool
battery_qg_sample(struct loader_battery *sample)
{
	uint8_t regs[4];
	const char *problem;
	uint16_t vraw;
	int16_t iraw;
	uint64_t mv64;
	int mv, ma, soc, span;

	problem = battery_qg_read_regs(BATTERY_QG_REG_AVG_VOLTAGE, regs, sizeof(regs));
	if (problem != NULL) {
		battery_qg_failures++;
		if (battery_qg_failures <= 4) printf("battery: %s: %s\n", battery_qg_name, problem);
		return false;
	}
	vraw = (uint16_t)(regs[0] | (uint16_t)regs[1] << 8);
	iraw = (int16_t)(regs[2] | (uint16_t)regs[3] << 8);
	if (vraw == 0 || vraw == 0xffff) {
		/* (the last ADC sample, as Linux's VOLTAGE_NOW reads it, if the filtered one is empty) */
		problem = battery_qg_read_regs(BATTERY_QG_REG_LAST_VOLTAGE, regs, sizeof(regs));
		if (problem == NULL) {
			vraw = (uint16_t)(regs[0] | (uint16_t)regs[1] << 8);
			iraw = (int16_t)(regs[2] | (uint16_t)regs[3] << 8);
		}
	}
	mv64 = (uint64_t)vraw * 194637ull / 1000000ull;
	if (problem != NULL || vraw == 0 || vraw == 0xffff || mv64 < 2500 || mv64 > 5500) {
		battery_qg_failures++;
		if (battery_qg_failures <= 4) {
			printf("battery: %s: no usable voltage (raw %u, %s; bytes %02x %02x %02x %02x)\n", battery_qg_name, vraw,
			    problem != NULL ? problem : "out of range", regs[0], regs[1], regs[2], regs[3]);
		}
		return false;
	}
	mv = (int)mv64;
	ma = (int)(((int64_t)iraw * 152588ll) / 1000000ll);
	if (ma > BAT_MOST_MA || ma < -BAT_MOST_MA) ma = 0;
	span = battery_qg_max_mv - battery_qg_min_mv;
	if (mv <= battery_qg_min_mv) soc = 0;
	else if (mv >= battery_qg_max_mv) soc = 100;
	else soc = (int)(((uint64_t)(mv - battery_qg_min_mv) * 100 + (uint64_t)span / 2) / (uint64_t)span);
	memset(sample, 0, sizeof(*sample));
	sample->magic = LOADER_BATTERY_MAGIC;
	sample->version = LOADER_BATTERY_VERSION;
	sample->size = sizeof(*sample);
	sample->flags = LOADER_BATTERY_VALID | LOADER_BATTERY_PRESENT | LOADER_BATTERY_VOLTAGE_VALID |
	    LOADER_BATTERY_SOC_ESTIMATED;
	sample->soc_percent = soc;
	sample->voltage_mv = mv;
	sample->current_ma = ma;
	sample->temperature_c = -273;
	sample->charger_action = ~0u;
	if (battery_charger_ok) {
		battery_charger_status();
		if (battery_charger_usb_online) {
			sample->flags |= LOADER_BATTERY_CHARGER_PRESENT;
		}
		/* POWER_SUPPLY_STATUS: 1 charging = trickle/pre/fast/fullon/taper (states 0..4) */
		if (battery_charger_usb_online && battery_charger_state <= 4 && ma < BAT_GAINING_MA) {
			sample->flags |= LOADER_BATTERY_CHARGING;
		}
	} else if (ma < BAT_GAINING_MA) {
		sample->flags |= LOADER_BATTERY_CHARGER_PRESENT | LOADER_BATTERY_CHARGING;
	}
	battery_qg_reads++;
	return true;
}

static bool
battery_qg_init(void)
{
	const struct darwin_board *board = darwin_board();
	int channel;

	if (board == NULL || board->battery_qg.peripheral == 0) {
		printf("battery: this board's board file names no fuel gauge (battery-qg { })\n");
		return false;
	}
	if (board->battery_qg.name != NULL) battery_qg_name = board->battery_qg.name;
	if (board->battery_qg.min_mv != 0 && board->battery_qg.max_mv > board->battery_qg.min_mv) {
		battery_qg_min_mv = board->battery_qg.min_mv;
		battery_qg_max_mv = board->battery_qg.max_mv;
	}
	if (!darwin_spmi_map(&battery_qg_arb)) {
		printf("battery: no PMIC arbiter for %s (spmi { } of the SoC file; version %#x)\n", battery_qg_name, battery_qg_arb.version);
		return false;
	}
	channel = darwin_spmi_find(&battery_qg_arb, board->battery_qg.peripheral, NULL);
	if (channel < 0) {
		printf("battery: no channel of the arbiter is %s (slave %u, registers %#x)\n", battery_qg_name,
		    board->battery_qg.peripheral >> 8, (board->battery_qg.peripheral & 0xff) << 8);
		return false;
	}
	battery_qg_channel = (uint32_t)channel;
	battery_qg_mapped = true;
	printf("battery: %s (slave %u, registers %#x, channel %d): read over SPMI\n", battery_qg_name,
	    board->battery_qg.peripheral >> 8, (board->battery_qg.peripheral & 0xff) << 8, channel);
	return true;
}

/*
 * A look at the loader's cache, or at the PMIC's fuel gauge where the cache says nothing (a loader whose UEFI
 * charger protocols answer nothing, as on davinci). The cache is new when the loader has polled since the last
 * look (its polls or its sequence moved on; the loader polls every 5 seconds while the kernel runs, except while
 * the kernel's own UFS list is in). While the audio DSP's battery manager reports, the cache is only looked at:
 * the DSP knows better, unless it has gone quiet while the cache is new -- then the cache is passed on again,
 * until the DSP speaks again.
 */
static void
battery_poll(void)
{
	struct loader_battery sample;
	bool fresh, from_qg, taken_over = false;

	memset(&sample, 0, sizeof(sample));
	from_qg = false;
	if (shared_battery != NULL && battery_snapshot(&sample) && sample.magic == LOADER_BATTERY_MAGIC &&
	    sample.version == LOADER_BATTERY_VERSION && sample.size >= sizeof(sample) &&
	    (sample.flags & LOADER_BATTERY_VALID) && (sample.flags & LOADER_BATTERY_PRESENT) &&
	    sample.soc_percent >= 0 && sample.soc_percent <= 100 &&
	    (!(sample.flags & LOADER_BATTERY_VOLTAGE_VALID) ||
	     (sample.voltage_mv >= 2500 && sample.voltage_mv <= 5000))) {
		/* (the loader's cache: its own values) */
	} else {
		battery_failures++;
		if (!battery_qg_mapped || !battery_qg_sample(&sample)) {
			return;
		}
		from_qg = true;
	}
	bool adc_ok = false;
	{
		int adc_dc;

		if (darwin_pmic_adc_battery(&adc_dc)) {
			sample.temperature_c = (adc_dc + (adc_dc < 0 ? -5 : 5)) / 10;
			adc_ok = true;
		}
	}
	lck_mtx_lock(&battery_report_lock);
	if (from_qg) {
		fresh = true;
	} else {
		fresh = loader_polls != sample.polls || loader_sequence != sample.sequence || !battery_heard;
		loader_polls = sample.polls;
		loader_sequence = sample.sequence;
	}
	if (battery_source_dsp && fresh && battery_silent_at(mach_absolute_time())) {
		battery_source_dsp = 0;
		battery_dsp_gave_way = taken_over = true;
		/* (what is shown goes on from the DSP's last figure, not from the cache's of before the DSP spoke) */
		battery_shown_tenths = battery_soc_percent * 10;
	}
	if (battery_source_dsp) {
		lck_mtx_unlock(&battery_report_lock);
		return;
	}
	if (fresh || adc_ok) {
		__atomic_store_n(&battery_fresh_at, mach_absolute_time(), __ATOMIC_RELAXED);
		__atomic_store_n(&battery_heard, true, __ATOMIC_RELAXED);
	}
	/* (under the lock, with the look above: see battery_report_lock) */
	battery_source_qg = from_qg;
	battery_soc_percent = sample.soc_percent;
	battery_voltage_mv = (sample.flags & LOADER_BATTERY_VOLTAGE_VALID) ? sample.voltage_mv : -1;
	battery_current_ma = sample.current_ma;
	battery_temperature_c = battery_plausible_c(sample.temperature_c);
	battery_present = (sample.flags & LOADER_BATTERY_PRESENT) != 0;
	battery_charger_present = (sample.flags & LOADER_BATTERY_CHARGER_PRESENT) != 0;
	battery_charging = (sample.flags & LOADER_BATTERY_CHARGING) != 0;
	battery_soc_estimated = (sample.flags & LOADER_BATTERY_SOC_ESTIMATED) != 0;
	battery_charger_action = (int)sample.charger_action;
	battery_updates++;
	lck_mtx_unlock(&battery_report_lock);
	if (from_qg && !battery_qg_said) {
		battery_qg_said = true;
		printf("battery: %s reads %d mV, %d mA, %d%%%s (%llu QG reads, %llu failed)\n", battery_qg_name,
		    sample.voltage_mv, sample.current_ma, sample.soc_percent,
		    (sample.flags & LOADER_BATTERY_CHARGER_PRESENT) ? " charging" : "", battery_qg_reads, battery_qg_failures);
	}
	if (taken_over) {
		/* (this says it, not battery_quiet(): the source is another now, and it is not quiet) */
		__atomic_store_n(&battery_quiet_said, false, __ATOMIC_RELAXED);
		printf("battery: nothing new from the audio DSP's battery manager for %d s: xnuloader's cache, which is new, is "
		    "passed on again\n", BATTERY_QUIET_SECONDS);
	}
	battery_tell_ios(&sample);
	battery_hvdcp_poll(sample.soc_percent);
}

/*
 * What the audio DSP's battery manager says (bsd/dev/board/adsp.c, with adsp=1 unless battmgr=0):
 * the values that Android shows, from where Android takes them. They are kept here for the sysctls
 * and passed on to the power source that Darwin reads (iokit/Kernel/BoardBattery.cpp).
 */
static int battery_design_uah, battery_cycles;  /* (and battery_full_uah, above) */

SYSCTL_INT(_kern_darwin, OID_AUTO, battery_full_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_full_uah, 0, "the battery's full charge as the fuel gauge has learnt it, in uAh (0 if unknown)");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_design_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_design_uah, 0, "the battery's charge as designed, in uAh (0 if unknown)");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_cycles, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_cycles, 0, "the battery's charge cycles (0 if unknown)");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_from_dsp, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_source_dsp, 0, "1 when the values come from the audio DSP's battery manager");
SYSCTL_INT(_kern_darwin, OID_AUTO, battery_from_qg, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_source_qg, 0, "1 when the values come from the PMIC's fuel gauge over SPMI");

void
darwin_battery_report(const struct darwin_battery_state *b)
{
	int percent = (b->percent_hundredths + 50) / 100;
	const int hundredths = b->temperature_hundredths;
	struct darwin_battery_state told = *b;  /* what is handed on: the DSP's, and how long the charge lasts */
	bool back;

	/* (under the lock, as the loader's readings: see battery_report_lock) */
	lck_mtx_lock(&battery_report_lock);
	battery_soc_percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
	battery_voltage_mv = b->voltage_uv / 1000;
	battery_current_ma = b->current_ua / 1000;
	/*
	 * (looked at before it is rounded: near the int's end, adding to it went past. Rounded half away from 0: C's division
	 * goes toward 0, and + 50 made -1.00 C 0 C, -40.00 C -39 C)
	 */
	battery_temperature_c = hundredths >= BATTERY_COLDEST_C * 100 && hundredths <= BATTERY_HOTTEST_C * 100 ?
	    battery_plausible_c((hundredths + (hundredths < 0 ? -50 : 50)) / 100) : -273;
	battery_present = b->present != 0;
	battery_charger_present = b->external != 0;
	battery_charging = b->status == 1;      /* POWER_SUPPLY_STATUS_CHARGING */
	battery_soc_estimated = 0;
	battery_charger_action = b->status;
	if (b->full_uah > 0) {
		battery_full_uah = b->full_uah;
	}
	if (b->design_uah > 0) {
		battery_design_uah = b->design_uah;
	}
	if (b->cycles > 0) {
		battery_cycles = b->cycles;
	}
	back = !battery_source_dsp && battery_dsp_gave_way;
	battery_dsp_gave_way = false;
	battery_source_dsp = 1;
	__atomic_store_n(&battery_fresh_at, mach_absolute_time(), __ATOMIC_RELAXED);
	__atomic_store_n(&battery_heard, true, __ATOMIC_RELAXED);
	battery_updates++;
	battery_time_tell(&told);
	DarwinBatteryReport(&told);
	lck_mtx_unlock(&battery_report_lock);
	if (back) {
		printf("battery: the audio DSP's battery manager speaks again: its readings are passed on again\n");
	}
	(void)battery_quiet();          /* (that it speaks again, if it had gone quiet) */
}

void
darwin_battery_source_lost(const char *why)
{
	struct darwin_battery_state told;

	lck_mtx_lock(&battery_report_lock);
	if (!battery_source_dsp) {
		lck_mtx_unlock(&battery_report_lock);
		return;
	}
	memset(&told, 0, sizeof(told));
	told.percent_hundredths = battery_soc_percent * 100;
	told.voltage_uv = battery_voltage_mv * 1000;
	told.temperature_hundredths = battery_temperature_c > -273 ? battery_temperature_c * 100 : 2500;
	told.present = battery_present;
	told.external = 0;
	told.status = 3;                        /* POWER_SUPPLY_STATUS_NOT_CHARGING */
	told.full_uah = battery_full_uah;
	told.design_uah = battery_design_uah;
	told.cycles = battery_cycles;
	battery_charger_present = 0;
	battery_charging = 0;
	battery_current_ma = 0;
	battery_charger_action = 3;
	battery_time_tell(&told);
	DarwinBatteryReport(&told);
	lck_mtx_unlock(&battery_report_lock);
	printf("battery: %s: its last charge (%d%%) is kept, the port and the charging are no longer said to be as it last said\n",
	    why, battery_soc_percent);
}

static void
battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (unsigned tick = 0;; tick++) {
		battery_poll();
		(void)battery_quiet();  /* (said here too: nothing else may ask) */
		if (tick % 12 == 0) {
			printf("battery: SOC=%d%%%s, V=%d mV, I=%d mA, T=%d C, battery=%d charger=%d charging=%d "
			    "action=%d (%llu reads, %llu failed%s)\n", battery_soc_percent,
			    battery_soc_estimated ? " (voltage estimate)" : "", battery_voltage_mv,
			    battery_current_ma, battery_temperature_c, battery_present, battery_charger_present,
			    battery_charging, battery_charger_action, battery_updates, battery_failures,
			    battery_source_qg ? ", QG fallback" : "");
		}
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

void
darwin_battery_init(void)
{
	uint32_t enabled = 0;
	uint64_t shared_pa = 0;
	vm_offset_t page;
	thread_t thread;
	bool uefi = darwin_board_has(DARWIN_HAS_BATTERY_UEFI), qg = darwin_board_has(DARWIN_HAS_BATTERY_QG);

	if (!uefi && !qg) return;
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) return;
	PE_parse_boot_argn("battery_shown", &battery_shown_override, sizeof(battery_shown_override));
	if (qg) {
		if (battery_qg_init() && darwin_board()->battery_qg.peripheral == 0x048) {
			battery_charger_init();
		}
	}
	if (uefi) {
		/* battery_shared_pa=ADDRESS: the page the loader shares the charger's state in (the loader gives it) */
		if (!PE_parse_boot_argn("battery_shared_pa", &shared_pa, sizeof(shared_pa)) || shared_pa == 0) {
			printf("battery: xnuloader did not provide battery_shared_pa\n");
		} else {
			page = ml_io_map((vm_offset_t)(shared_pa & ~(LOADER_PAGE_SIZE - 1)), LOADER_PAGE_SIZE);
			shared_battery = (volatile struct loader_battery *)(page + (shared_pa & (LOADER_PAGE_SIZE - 1)));
			if (shared_battery->magic != LOADER_BATTERY_MAGIC || shared_battery->version != LOADER_BATTERY_VERSION ||
			    shared_battery->size < sizeof(struct loader_battery)) {
				printf("battery: bad xnuloader cache at %#llx (magic %#llx version %u size %u)\n", shared_pa,
				    shared_battery->magic, shared_battery->version, shared_battery->size);
				shared_battery = NULL;
			} else {
				printf("battery: Qualcomm UEFI cache at pa %#llx; polling every 5 seconds\n", shared_pa);
			}
		}
	}
	if (shared_battery == NULL && !battery_qg_mapped) return;
	if (shared_battery == NULL) {
		printf("battery: polling the fuel gauge every 5 seconds\n");
	}
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
