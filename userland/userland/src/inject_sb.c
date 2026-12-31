/*
 * libhakios-sb.dylib: code of ours inside SpringBoard (see inject.c for how it gets there).
 *
 *   - The phone is "activated". SpringBoard asks mobileactivationd, which is not running (and
 *     could not talk to Apple anyway); without an answer it treats the device as bricked and
 *     shows the first-boot setup ("hello") instead of the lock screen.
 *   - The setup assistant is never needed, whatever the reason: nobody is going to go through
 *     it here.
 *   - SpringBoard starts a few seconds late where the kernel's boot-args say so (sb_delay=N;
 *     "xl run" does for the phone). /private/var is empty at every boot, so the applications
 *     are registered anew each time, one after another; one that is registered after
 *     SpringBoard has laid out the home screen ends up on a later page, and which one that is
 *     differs from boot to boot. On the phone that happens; under QEMU, where everything takes
 *     five times as long, it does not -- and there the delay is harmful: for a reason not yet
 *     found the window server then never takes our touch screen service for its own.
 *     (A wrapper program in the launchd job would be the obvious way to wait; launchd panics
 *     the system when a system job runs anything that is not Apple's.)
 *   - The picture SpringBoard keeps of an application that leaves the screen (for the application
 *     switcher and the next launch) is saved as JPEG or PNG, not as an ASTC texture: see
 *     snapshot_output_format().
 *   - Where CoreAnimation draws with its software renderer (QEMU; the phone without gpu=1) the
 *     "vibrant" views draw their content as it is: see plain_vibrancy().
 *   - A press of the side button that is long over is not taken for a long press (Siri) because
 *     SpringBoard was busy waking the display: see lock_long_press().
 *   - A long press on the lock screen's wallpaper does not open the poster switcher, which the
 *     window server here shows as a black screen (16.5; iOS 27 opens it): see poster_switcher_allowed().
 *   - Darwin notifications as a remote control, for scripts (rwtouch notify NAME):
 *       com.hakios.unlock      what the lock screen does after "swipe up to open"
 *       com.hakios.layers      write down the layers SpringBoard has on the screen: see layers()
 *       com.hakios.switcher    open the switcher of running applications: see switcher()
 *     In any other program given this library (INJECT in build.sh) only the last of them is
 *     answered, with that program's layers.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CGGeometry.h>
#include <IOKit/IOKitLib.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <mach/mach_time.h>
#include <notify.h>
#include <pthread.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <math.h>
#include <stdarg.h>
#include <sys/stat.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include <time.h>

/* where what is said goes: the standard error, which is the console's for SpringBoard (an application's is nowhere) */
static int say_fd = 2;

static void
say(const char *format, ...)
{
	char line[1280];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = sizeof(line) - 1;
	}
	write(say_fd, line, (size_t)n);
}

/*
 * Boot-arg touch_lat=1: a line for every turn of SpringBoard's main run loop -- when it woke up (a
 * touch, a timer, the display link ...), when CoreAnimation's commit of what that turn changed
 * began and when it was done (our observers just before and after its own, of order 2000000), in
 * microseconds of mach_absolute_time, as the other "tl:" lines (tools/latency.py, tools/frames.py):
 *   tl: a WOKE COMMIT DONE
 * (a commit with nothing in it takes some microseconds; one that sends changes, a good deal more)
 * In another program (LAYERS=NAME, root26-darwin.sh) the same, as "tl: o PID WOKE COMMIT DONE", for the turns that
 * took 4 ms or more or whose commit took 1 ms or more: where an application's own main thread held its frames back
 * (Settings' list stopped for 100 to 230 ms after a fling, the window server given nothing to draw)
 */
#define CA_COMMIT_ORDER 2000000
static uint64_t main_woke, commit_began;
static bool main_other;
static mach_timebase_info_data_t timebase;

static uint64_t
now_us(void)
{
	return mach_absolute_time() * timebase.numer / timebase.denom / 1000;
}

static void
main_loop_turn(__unused CFRunLoopObserverRef observer, CFRunLoopActivity activity, void *info)
{
	if (activity == kCFRunLoopAfterWaiting) {
		main_woke = now_us();
	} else if (activity == kCFRunLoopBeforeWaiting && info == NULL) {
		commit_began = now_us();
	} else if (activity == kCFRunLoopBeforeWaiting && main_woke != 0) {
		uint64_t done = now_us();

		if (!main_other) {
			say("tl: a %llu %llu %llu\n", main_woke, commit_began, done);
		} else if (done - main_woke >= 4000 || (commit_began >= main_woke && done - commit_began >= 1000)) {
			say("tl: o %d %llu %llu %llu\n", getpid(), main_woke, commit_began, done);
		}
		main_woke = 0;
	}
}

static void
watch_main_loop(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	const char *arg;

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0 || (arg = strstr(args, "touch_lat=1")) == NULL ||
	    (arg != args && arg[-1] != ' ')) {
		return;
	}
	mach_timebase_info(&timebase);
	CFRunLoopAddObserver(CFRunLoopGetMain(), CFRunLoopObserverCreate(NULL, kCFRunLoopAfterWaiting, true, LONG_MIN,
	    main_loop_turn, NULL), kCFRunLoopCommonModes);
	CFRunLoopAddObserver(CFRunLoopGetMain(), CFRunLoopObserverCreate(NULL, kCFRunLoopBeforeWaiting, true, CA_COMMIT_ORDER - 1,
	    main_loop_turn, NULL), kCFRunLoopCommonModes);
	{
		CFRunLoopObserverContext after = { .info = (void *)1 };

		CFRunLoopAddObserver(CFRunLoopGetMain(), CFRunLoopObserverCreate(NULL, kCFRunLoopBeforeWaiting, true,
		    CA_COMMIT_ORDER + 1, main_loop_turn, &after), kCFRunLoopCommonModes);
	}
}

/*
 * "rwtouch open BUNDLE": the application with that bundle identifier opened, by name and not by where its icon is
 * (rc.jobs.fps tapped "the third row's second icon", which on this phone's home screen is Games, not Settings: the
 * runs that were to measure Settings' list measured Games crashing and the home screen under the swipes). rwtouch
 * writes the identifier to OPEN_REQUEST and posts com.hakios.open; LSApplicationWorkspace opens it, as a tap would.
 */
#define OPEN_REQUEST "/private/var/tmp/hakios-open"

static void
open_requested(void)
{
	char bundle[256];
	int fd = open(OPEN_REQUEST, O_RDONLY);
	ssize_t n = fd >= 0 ? read(fd, bundle, sizeof(bundle) - 1) : -1;
	Class workspace = objc_getClass("LSApplicationWorkspace");
	CFStringRef name;
	BOOL opened = NO;

	if (fd >= 0) {
		close(fd);
	}
	while (n > 0 && (bundle[n - 1] == '\n' || bundle[n - 1] == ' ')) {
		n--;
	}
	if (n <= 0 || workspace == Nil) {
		say("hakios: open: nothing to open (%s: %s)\n", OPEN_REQUEST, workspace == Nil ? "no LSApplicationWorkspace" : "empty");
		return;
	}
	bundle[n] = 0;
	name = CFStringCreateWithCString(NULL, bundle, kCFStringEncodingUTF8);
	if (name == NULL) {
		return;
	}
	/* (LSApplicationWorkspace's answer inside SpringBoard was NO and nothing opened: SpringBoard's own way first,
	 * -[UIApplication launchApplicationWithIdentifier:suspended:], which SpringBoard implements; then FrontBoard's
	 * service, which SpringBoard serves) */
	const char *how = "nothing";
	id app = ((id (*)(Class, SEL))objc_msgSend)(objc_getClass("UIApplication"), sel_registerName("sharedApplication"));
	SEL launch = sel_registerName("launchApplicationWithIdentifier:suspended:");
	if (app != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(app, sel_registerName("respondsToSelector:"), launch)) {
		opened = ((BOOL (*)(id, SEL, id, BOOL))objc_msgSend)(app, launch, (id)name, NO);
		how = "launchApplicationWithIdentifier:suspended:";
	}
	Class fbs = objc_getClass("FBSSystemService");
	if (!opened && fbs != Nil) {
		id service = ((id (*)(Class, SEL))objc_msgSend)(fbs, sel_registerName("sharedService"));
		SEL open = sel_registerName("openApplication:options:withResult:");
		if (service != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(service, sel_registerName("respondsToSelector:"), open)) {
			((void (*)(id, SEL, id, id, id))objc_msgSend)(service, open, (id)name, nil, nil);
			opened = YES;           /* (asked: its answer comes later, to no one) */
			how = "FBSSystemService";
		}
	}
	id w = ((id (*)(Class, SEL))objc_msgSend)(workspace, sel_registerName("defaultWorkspace"));
	if (!opened && w != nil) {
		opened = ((BOOL (*)(id, SEL, id))objc_msgSend)(w, sel_registerName("openApplicationWithBundleID:"), (id)name);
		how = "LSApplicationWorkspace";
	}
	say("hakios: open: %s %s (%s)\n", bundle, opened ? "opened" : "NOT opened", how);
	CFRelease(name);
}

/* ---- methods of SpringBoard's classes, replaced --------------------------------------------------- */

extern const void *_dyld_get_shared_cache_range(size_t *length);

#include "coremotion_fix.h"
#define CACHE_BASE 0x180000000UL                /* where the cache was built to be, before the slide */

static uintptr_t slide;

/*
 * Replace -[CLASS SELECTOR] (or +[CLASS SELECTOR]: `kind` is that first character), whose code must now
 * be at the build's verified unslid address `expected` (what a replacement does depends on what the
 * original did). The original goes into *original_out (when that is not NULL) before the replacement is
 * set, because another thread can call the replacement at once; returns whether it was replaced.
 * (dyld interposing of the C functions underneath does not reach calls made from inside the
 * shared cache: there one library branches straight into the other.)
 */
static bool
replace_method_of_kind(char kind, const char *class_name, const char *selector, uintptr_t expected, IMP replacement,
    IMP *original_out)
{
	Class cls = objc_getClass(class_name);
	Method method = cls == NULL ? NULL : kind == '+' ? class_getClassMethod(cls, sel_registerName(selector)) :
	    class_getInstanceMethod(cls, sel_registerName(selector));
	IMP original = method ? method_getImplementation(method) : NULL;

	if (original == NULL || (uintptr_t)original != expected + slide) {
		say("hakios: %c[%s %s]: found %#lx, expected %#lx; left alone\n", kind, class_name, selector,
		    original ? (uintptr_t)original - slide : 0, expected);
		return false;
	}
	if (original_out != NULL) {
		*original_out = original;
	}
	method_setImplementation(method, replacement);
	return true;
}

static bool
replace_method(const char *class_name, const char *selector, uintptr_t expected, IMP replacement, IMP *original_out)
{
	return replace_method_of_kind('-', class_name, selector, expected, replacement, original_out);
}

/* replace a method by name alone, for classes whose addresses are not pinned to one Darwin build */
static bool
replace_method_by_name(char kind, const char *class_name, const char *selector, IMP replacement, IMP *original_out)
{
	Class cls = objc_getClass(class_name);
	Method method = cls == NULL ? NULL : kind == '+' ? class_getClassMethod(cls, sel_registerName(selector)) :
	    class_getInstanceMethod(cls, sel_registerName(selector));
	IMP original = method != NULL ? method_getImplementation(method) : NULL;

	if (original == NULL) {
		return false;
	}
	if (original_out != NULL) {
		*original_out = original;
	}
	method_setImplementation(method, replacement);
	return true;
}

/* UIKitCore 24B119 (iOS 27.2); the values below are unslid IMPs from its dyld shared cache. */
#if defined(HAKIOS_IOS27)
#define UIDeviceBatteryLevelIMP             0x1855c6becUL
#define UIDeviceBatteryStateIMP             0x184c6c448UL
#define UIBatteryViewShowsPercentageIMP     0x184dd3838UL
#define UIBatteryViewSetShowsPercentageIMP  0x1847a8908UL
#define UIBatteryViewShouldShowBoltIMP      0x184d8deacUL
#define UIBatteryViewChargePercentIMP       0x184a90bbcUL
#define UIBatteryViewSetChargePercentIMP    0x184e58184UL
#else
#define UIDeviceBatteryLevelIMP             0x1897021b0UL
#define UIDeviceBatteryStateIMP             0x189209794UL
#define UIBatteryViewShowsPercentageIMP     0x189a9370cUL
#define UIBatteryViewSetShowsPercentageIMP  0x18926e150UL
#define UIBatteryViewShouldShowBoltIMP      0x189203e28UL
#define UIBatteryViewChargePercentIMP       0x189a935d8UL
#define UIBatteryViewSetChargePercentIMP    0x18928d310UL
#endif

/* SpringBoard's methods kept behind their build's IMP check; 24B119's addresses as found in its cache. */
#if defined(HAKIOS_IOS27)
#define SB_SWITCHER_WALLPAPER_OVERLAY_IMP   0x2272a7ef8UL
#define CS_BATTERY_RING_LEVEL_IMP           0x226d6d274UL
#define SIRI_PREWARM_ORB_IMP                0x226749a6cUL
#else
#define SB_SWITCHER_WALLPAPER_OVERLAY_IMP   0x1c4af7860UL
#define CS_BATTERY_RING_LEVEL_IMP           0x1c48c2cf4UL
#define SIRI_PREWARM_ORB_IMP                0x1f0144c30UL
#endif

/*
 * -[SBLockdownManager _setupActivationState] asks MobileActivation and keeps the answer in the
 * int at +8: 2 = activated, 1 = not, 3 = unknown; it stays 0 when there is no answer.
 */
#define LOCKDOWN_STATE(manager)         (*(int *)((char *)(manager) + 8))
#define LOCKDOWN_ACTIVATED              2

static void
setup_activation_state(id self, __unused SEL selector)
{
	LOCKDOWN_STATE(self) = LOCKDOWN_ACTIVATED;
}

/* -[SBSetupManager _setSetupRequiredReason:]: 0 = no need for the setup assistant */
static void (*original_set_setup_required_reason)(id self, SEL selector, long reason);
static int setup_wanted;                /* boot-arg setup=1: SpringBoard shows the setup assistant when it is not done */

static void
set_setup_required_reason(id self, SEL selector, long reason)
{
	if (reason != 0) {
		say("hakios: SpringBoard wants the setup assistant (reason %ld); not here\n", reason);
	}
	original_set_setup_required_reason(self, selector, 0);
}

/*
 * +[XBApplicationSnapshotManifestImpl _outputFormatForSnapshot:] chooses the file format of the picture
 * SpringBoard takes of an application that leaves the screen: 0 = PNG, 1 and 2 = ATX (an ASTC texture),
 * 3 = JPEG. A device with a wide colour display that can decode ASTC gets ATX, and Darwin compresses it on
 * the processor: fast with the vector code of Apple's cores, but here it takes one core more than ten
 * seconds per picture (under QEMU; seconds on the phone) -- and all that time the application waits for
 * the answer, until the watchdog for scene updates (10 s, there is no setting to scale it) kills it:
 * no application survived going to the background. JPEG takes a fraction of a second; it has no
 * transparency, so a picture that needs it becomes a PNG (which is what Darwin itself does on a device
 * without ASTC).
 */
#define SNAPSHOT_FORMAT_PNG             0
#define SNAPSHOT_FORMAT_JPEG            3

static long
snapshot_output_format(__unused id self, __unused SEL selector, id snapshot)
{
	SEL opaque = sel_registerName("isImageOpaque");

	if (snapshot != NULL && class_getInstanceMethod(object_getClass(snapshot), opaque) != NULL &&
	    ((BOOL (*)(id, SEL))objc_msgSend)(snapshot, opaque)) {
		return SNAPSHOT_FORMAT_JPEG;
	}
	return SNAPSHOT_FORMAT_PNG;
}

/* ---- battery state from the Qualcomm charger stack --------------------------------------------------- */

/*
 * Darwin reads battery level through UIDevice.batteryLevel and UIDevice.batteryState; SpringBoard's
 * status bar reads it the same way via SBBatteryController. Where the battery has no power source
 * of its own in the kernel (battery=1, the loader's way through Qualcomm's UEFI charger protocols),
 * we hook the UIDevice accessors to return what XNU publishes as kern.hakios.battery_soc (0..100)
 * and kern.hakios.battery_charging.
 * When the sysctl is missing (battery=1 not in boot-args, or the driver never started) we hand
 * back the value the real implementation computed; the status bar then shows whatever Darwin last
 * knew, which is better than crashing.
 * With adsp=1 the battery is a power source (the service HakiosBattery, an IOPMPowerSource:
 * iokit/Kernel/BoardBattery.cpp), which powerd reads like an iPhone's own, and from it Darwin knows
 * everything by itself; once that service is there, the hooks hand everything to Darwin's own code.
 */
static float  (*original_battery_level)(id self, SEL sel);
static long   (*original_battery_state)(id self, SEL sel);
static BOOL   (*original_battery_view_shows_percentage)(id self, SEL sel);
static void   (*original_battery_view_set_shows_percentage)(id self, SEL sel, BOOL shows);
static BOOL   (*original_battery_view_should_show_bolt)(id self, SEL sel);
static double (*original_battery_view_charge_percent)(id self, SEL sel);
static void   (*original_battery_view_set_charge_percent)(id self, SEL sel, double p);
static double (*original_ring_charging_level)(id self, SEL sel);

static int
sysctl_int(const char *name)
{
	int value = -1;
	size_t size = sizeof(value);

	sysctlbyname(name, &value, &size, NULL, 0);
	return value;
}

/* Is the battery a power source that Darwin reads by itself (see above)? Once it is, it stays one. */
static bool
battery_power_source(void)
{
	static bool found;
	io_service_t service;

	if (!found && (service = IOServiceGetMatchingService(0, IOServiceMatching("HakiosBattery"))) != 0) {
		IOObjectRelease(service);
		found = true;
	}
	return found;
}

/* UIDevice.batteryLevel: 0.0..1.0; -1.0 if monitoring not enabled */
static float
battery_level(id self, SEL sel)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	if (soc < 0 || soc > 100 || battery_power_source()) {
		return original_battery_level ? original_battery_level(self, sel) : -1.0f;
	}
	return (float)soc / 100.0f;
}

/* UIDevice.batteryState: 0=unknown 1=unplugged 2=charging 3=full */
static long
battery_state(id self, SEL sel)
{
	int charging = sysctl_int("kern.hakios.battery_charging");
	int present = sysctl_int("kern.hakios.battery_present");
	int plugged = sysctl_int("kern.hakios.battery_charger_present");
	int soc = sysctl_int("kern.hakios.battery_soc");

	if (charging == -1 || present == -1 || plugged == -1 || soc < 0 || soc > 100 || battery_power_source()) {
		return original_battery_state ? original_battery_state(self, sel) : 0;
	}
	if (!present) return 0;
	if (plugged && soc >= 100) return 3;
	return charging ? 2 : 1;
}

/*
 * UIKitCore's status-bar view has its own presentation policy, separate from UIDevice. With the power
 * source it is Darwin's own again: the switch Battery Percentage in Settings > Battery, which the image
 * turns on (SBShowBatteryPercentage in userland/var/mobile/Library/Preferences/com.apple.springboard.plist).
 */
static BOOL
battery_view_shows_percentage(id self, SEL sel)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	if (soc >= 0 && soc <= 100 && !battery_power_source()) return YES;
	return original_battery_view_shows_percentage ? original_battery_view_shows_percentage(self, sel) : NO;
}

static void
battery_view_set_shows_percentage(id self, SEL sel, BOOL shows)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	original_battery_view_set_shows_percentage(self, sel, (soc >= 0 && soc <= 100 && !battery_power_source()) ? YES : shows);
}

static BOOL
battery_view_should_show_bolt(id self, SEL sel)
{
	int charging = sysctl_int("kern.hakios.battery_charging");
	int present = sysctl_int("kern.hakios.battery_present");
	int plugged = sysctl_int("kern.hakios.battery_charger_present");

	if (charging != -1 && present != -1 && plugged != -1 && !battery_power_source()) return charging && present && plugged;
	return original_battery_view_should_show_bolt ? original_battery_view_should_show_bolt(self, sel) : NO;
}

/*
 * The actual number the status bar draws. _UIBatteryView keeps the fill fraction (0.0..1.0) in
 * chargePercent; it is set through setChargePercent: and read back for layout. Darwin feeds it from
 * BatteryCenter / IOPowerSources, which is empty on this phone, so without us it sits near zero
 * (the "1%" the user saw). We override both sides: setChargePercent: so the stored value is ours
 * no matter who writes it, and the getter so any layout path that reads it agrees.
 */
static double
battery_view_charge_percent(id self, SEL sel)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	if (soc >= 0 && soc <= 100 && !battery_power_source()) return (double)soc / 100.0;
	return original_battery_view_charge_percent ? original_battery_view_charge_percent(self, sel) : 0.0;
}

static void
battery_view_set_charge_percent(id self, SEL sel, double p)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	original_battery_view_set_charge_percent(self, sel, (soc >= 0 && soc <= 100 && !battery_power_source()) ? (double)soc / 100.0 : p);
}

/* The big charging ring on the lock screen (CoverSheet) reads its fill level the same way. */
static double
ring_charging_level(id self, SEL sel)
{
	int soc = sysctl_int("kern.hakios.battery_soc");

	if (soc >= 0 && soc <= 100 && !battery_power_source()) return (double)soc / 100.0;
	return original_ring_charging_level ? original_ring_charging_level(self, sel) : 0.0;
}

/* Keep SpringBoard's normal battery observers awake while the XNU cache changes. Posted on the main queue, as
 * UIDevice and its observers expect, but driven by a background timer so a busy main queue cannot stop it. */
static bool battery_notify_pending;
static void battery_notify_tick(void *context);

static void
battery_post_notifications(void *context)
{
	Class uidev = objc_getClass("UIDevice");
	Class notification_center = objc_getClass("NSNotificationCenter");
	id device = uidev ? ((id (*)(Class, SEL))objc_msgSend)(uidev, sel_registerName("currentDevice")) : nil;
	id center = notification_center ? ((id (*)(Class, SEL))objc_msgSend)(notification_center,
	    sel_registerName("defaultCenter")) : nil;

	(void)context;
	if (center != nil && !battery_power_source()) {
		SEL post = sel_registerName("postNotificationName:object:");
		((void (*)(id, SEL, id, id))objc_msgSend)(center, post,
		    (id)CFSTR("UIDeviceBatteryLevelDidChangeNotification"), device);
		((void (*)(id, SEL, id, id))objc_msgSend)(center, post,
		    (id)CFSTR("UIDeviceBatteryStateDidChangeNotification"), device);
	}
	__atomic_store_n(&battery_notify_pending, false, __ATOMIC_RELAXED);
}

static void
battery_notify_tick(void *context)
{
	(void)context;
	if (!__atomic_exchange_n(&battery_notify_pending, true, __ATOMIC_RELAXED)) {
		dispatch_async_f(dispatch_get_main_queue(), NULL, battery_post_notifications);
	}
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
	    battery_notify_tick);
}

static void
battery_notify_start(void)
{
	if (!__atomic_exchange_n(&battery_notify_pending, true, __ATOMIC_RELAXED)) {
		dispatch_async_f(dispatch_get_main_queue(), NULL, battery_post_notifications);
	}
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
	    battery_notify_tick);
}

/* ---- the lock screen's clock without a GPU ------------------------------------------------------- */

#define HAKIOS_GL "/hakios/lib/libhakios-gl.dylib"

/* Does the window server draw with OpenGL ES? The same question, asked the same way, as opengl_es() in inject.c. */
static bool
gpu_draws(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	const char *argument;
	io_service_t gpu;

	if (access(HAKIOS_GL, R_OK) != 0) {
		return false;
	}
	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0) {
		for (argument = arguments; (argument = strstr(argument, "gl=")) != NULL; argument += 3) {
			if (argument == arguments || argument[-1] == ' ') {
				return argument[3] != '0';
			}
		}
	}
	gpu = IOServiceGetMatchingService(0, IOServiceMatching("HakiosGPU"));
	if (gpu != 0) {
		IOObjectRelease(gpu);
	}
	return gpu != 0;
}

/*
 * The clock of the lock screen is a "vibrant" view (BSUIVibrancyEffectView in BaseBoardUI): its
 * digits are not drawn, they are a mask -- a copy of them through a colour matrix that keeps red
 * as alpha -- through which the filter vibrantColorMatrix lets the wallpaper behind come out
 * lighter; and a gradient over the whole screen, red at the top, tones the wallpaper down the
 * same way. On the GPU that is what is seen (eagl.c draws the two filters). CoreAnimation's
 * software renderer shows neither: the digits come out red, and the top of the wallpaper as it
 * was. Why was not found out; that renderer is in QuartzCore, not here.
 * Such views have a switch, the user default BSUIVibrancyEffectViewDisabled: with it they show
 * their content as it is drawn, the clock in plain white. It is set for this run of SpringBoard
 * alone (nothing is written), and only where the software renderer draws.
 */
static void
plain_vibrancy(void)
{
	if (gpu_draws()) {
		return;
	}
	CFPreferencesSetAppValue(CFSTR("BSUIVibrancyEffectViewDisabled"), kCFBooleanTrue, kCFPreferencesCurrentApplication);
	say("hakios: SpringBoard: no GPU draws, vibrant views are plain (the lock screen's clock is white)\n");
}

/*
 * iOS 27 draws the large lock-screen clock through CoverSheetKit's glass title view (a SwiftUI
 * TitleLabelView).  CoreAnimation's software renderer skips that path, so with gpu=0 the date
 * appears but the time digits do not.  Ask CoverSheetKit for the non-glass title label when no
 * GPU draws, and force usesGlassMaterial to NO on the time element as a belt-and-suspenders.
 * Boot-arg clock_glass=1: leave CoverSheetKit's choice as it was.
 */
static bool boot_arg_is_set(const char *word);

static BOOL (*original_prominent_allow_glass)(id, SEL);
static void (*original_text_set_uses_glass)(id, SEL, BOOL);
static void (*original_time_set_uses_glass)(id, SEL, BOOL);
static bool clock_glass_done;
static unsigned clock_glass_logs;

static BOOL
prominent_allow_glass(id self, SEL selector)
{
	if (!boot_arg_is_set("clock_glass=1") && !gpu_draws()) {
		if (clock_glass_logs++ < 4) {
			say("hakios: clock glass: _shouldAllowGlassMaterials -> NO (no GPU draws)\n");
		}
		return NO;
	}
	return original_prominent_allow_glass != NULL ? original_prominent_allow_glass(self, selector) : NO;
}

static void
text_set_uses_glass(id self, SEL selector, BOOL material)
{
	if (!boot_arg_is_set("clock_glass=1") && !gpu_draws()) {
		if (clock_glass_logs++ < 12) {
			say("hakios: clock glass: %s setUsesGlassMaterial:%d -> 0\n", object_getClassName(self), material);
		}
		material = NO;
	}
	if (original_text_set_uses_glass != NULL) {
		original_text_set_uses_glass(self, selector, material);
	}
}

static void
time_set_uses_glass(id self, SEL selector, BOOL material)
{
	if (!boot_arg_is_set("clock_glass=1") && !gpu_draws()) {
		if (clock_glass_logs++ < 12) {
			say("hakios: clock glass: %s setUsesGlassMaterial:%d -> 0\n", object_getClassName(self), material);
		}
		material = NO;
	}
	if (original_time_set_uses_glass != NULL) {
		original_time_set_uses_glass(self, selector, material);
	}
}

static void
clock_glass_hooks(void)
{
	bool allow = false, text = false, time = false;

	if (clock_glass_done || objc_getClass("CSProminentDisplayViewController") == NULL) {
		return;
	}
	clock_glass_done = true;
	if (boot_arg_is_set("clock_glass=1")) {
		say("hakios: clock glass: left as it was (clock_glass=1)\n");
		return;
	}
	if (gpu_draws()) {
		say("hakios: clock glass: GPU draws; CoverSheetKit glass left on\n");
		return;
	}
	allow = replace_method_by_name('+', "CSProminentDisplayViewController", "_shouldAllowGlassMaterials",
	    (IMP)prominent_allow_glass, (IMP *)&original_prominent_allow_glass);
	text = replace_method_by_name('-', "CSProminentTextElementView", "setUsesGlassMaterial:",
	    (IMP)text_set_uses_glass, (IMP *)&original_text_set_uses_glass);
	time = replace_method_by_name('-', "CSProminentTimeView", "setUsesGlassMaterial:",
	    (IMP)time_set_uses_glass, (IMP *)&original_time_set_uses_glass);
	say("hakios: clock glass: non-glass lock-screen clock hooks: _shouldAllowGlassMaterials %s, text %s, time %s\n",
	    allow ? "ok" : "NO", text ? "ok" : "NO", time ? "ok" : "NO");
}

/* ---- the side button's long press ---------------------------------------------------------------- */

/*
 * -[SBLockHardwareButton longPress:] is what the side button's long press recognizer calls: Siri
 * (here, its "turn on Siri" sheet, nobody having turned it on). The recognizer is a timer of
 * SpringBoard's own: started when the main thread sees the press, stopped when it sees the release
 * -- and a release it has not got round to is no release. A press of the side button with the
 * display off wakes the display from inside the handling of that very press, which on an iPhone
 * takes no time. Here it takes as long as the software renderer needs for the first picture of the
 * lock screen: a tenth of a second on the phone, a second under QEMU. That is longer than a long
 * press, so there every wake by the button (and by a tap, which is a press of that button made in
 * inject.c) ended with Siri's sheet over the lock screen, however short the press had been.
 * Where the button's events come from -- inject.c, in backboardd -- it is known whether the button
 * is still held; a long press of a button that is not is dropped here.
 */
#define GESTURE_BEGAN                   1       /* UIGestureRecognizerState */
#define GESTURE_ENDED                   3       /* and cancelled, failed after it */

static void (*original_lock_long_press)(id self, SEL selector, id recognizer);

static bool
lock_button_held(void)
{
	static int token = NOTIFY_TOKEN_INVALID;
	uint64_t state = 0;

	if (token == NOTIFY_TOKEN_INVALID && notify_register_check("com.hakios.button.lock", &token) != NOTIFY_STATUS_OK) {
		token = NOTIFY_TOKEN_INVALID;
		return true;
	}
	/* 1 = released; held, or not known: as SpringBoard has it */
	return notify_get_state(token, &state) != NOTIFY_STATUS_OK || state != 1;
}

static void
lock_long_press(id self, SEL selector, id recognizer)
{
	static bool dropping;
	SEL state_selector = sel_registerName("state");
	long state = recognizer != NULL && class_getInstanceMethod(object_getClass(recognizer), state_selector) != NULL ?
	    ((long (*)(id, SEL))objc_msgSend)(recognizer, state_selector) : 0;

	if (state == GESTURE_BEGAN) {
		dropping = !lock_button_held();
		if (dropping) {
			say("hakios: SpringBoard: a long press of the side button, which was released long ago: dropped\n");
		}
	}
	if (dropping) {
		if (state >= GESTURE_ENDED) {
			dropping = false;
		}
		return;
	}
	original_lock_long_press(self, selector, recognizer);
}

/* ---- the wallpaper: PosterBoard's first poster and the default wallpaper ---------------------------- */

/*
 * Darwin 26/27 wallpaper is a poster of PosterBoard's, and the first one is made when the setup assistant
 * finishes -- which never runs here (refused above). PosterBoard will not make a default one on an iPhone by
 * itself, so the lock and home screens stay black. Ask PosterBoardServices' PRSService to prewarm (which
 * starts PosterBoard and lets its role coordinators make the first posters), then ask SpringBoard's
 * +[SBSUIWallpaperService restoreDefaultWallpaper], as Settings' "restore the default wallpaper" does.
 * On a slow single core PosterBoard may start minutes after the first request, so the request is retried from a
 * background timer (never the main queue, which can stay busy or blocked for a long time during startup).
 * Boot-arg sb_wallpaper=0: do not.
 */
static bool sb_prewarm_answered, sb_poster_started;
static unsigned sb_prewarm_tries, sb_restore_tries;
static void sb_restore_wallpaper(void *context);
static unsigned long long main_probes_answered;

static void
sb_prewarm_done(void *context)
{
	(void)context;
	if (!__atomic_exchange_n(&sb_prewarm_answered, true, __ATOMIC_RELAXED)) {
		say("hakios: SpringBoard: PosterBoard: prewarm answered\n");
	}
}

static void
sb_wake_posterboard(void *context)
{
	Class service_class = objc_getClass("PRSService");
	SEL prewarm = sel_registerName("prewarmWithCompletion:");
	id service;

	(void)context;
	if (service_class == Nil) {
		if (sb_prewarm_tries++ == 0) say("hakios: SpringBoard: no PRSService\n");
		return;
	}
	if (!class_respondsToSelector(service_class, prewarm)) {
		if (sb_prewarm_tries++ == 0) {
			say("hakios: SpringBoard: no -[PRSService prewarmWithCompletion:]; PosterBoard is not woken\n");
		}
		return;
	}
	service = ((id (*)(id, SEL))objc_msgSend)(((id (*)(Class, SEL))objc_msgSend)(service_class, sel_registerName("alloc")),
	    sel_registerName("init"));
	sb_prewarm_tries++;
	say("hakios: SpringBoard: PosterBoard: prewarm asked #%u (%s)\n", sb_prewarm_tries,
	    service != nil ? "service" : "no service");
	if (service != nil) {
		((void (*)(id, SEL, void (^)(void)))objc_msgSend)(service, prewarm, ^{
			sb_prewarm_done(NULL);
		});
	}
}

static void
sb_restore_wallpaper(void *context)
{
	Class service = objc_getClass("SBSUIWallpaperService");
	SEL restore = sel_registerName("restoreDefaultWallpaper");

	(void)context;
	sb_restore_tries++;
	if (service != Nil && class_getClassMethod(service, restore) != NULL) {
		((void (*)(Class, SEL))objc_msgSend)(service, restore);
		say("hakios: SpringBoard: default wallpaper: asked #%u (SBSUIWallpaperService)\n", sb_restore_tries);
	} else {
		say("hakios: SpringBoard: no +[SBSUIWallpaperService restoreDefaultWallpaper] (%s)\n",
		    service != Nil ? "method missing" : "no service class");
	}
}

/* Every 5 s on a global queue: wake PosterBoard (again every 30 s while it has not answered), then wait until
 * SpringBoard's main queue is running and ask for the default wallpaper every 15 s. PosterBoard may take a long
 * time to set up the first poster after the request, so earlier requests can find nothing to do yet. The retry
 * timer stops as soon as libhakios-wallpaper (in CollectionsPoster) posts com.hakios.wallpaper.started, or after
 * ten requests: libhakios-poster redirects every provider to CollectionsPoster, so no Aegir/Photos extension is
 * started by the requests. */
static void
sb_wallpaper_tick(void *context)
{
	static unsigned ticks, ui_ticks, wake_ticks;

	(void)context;
	ticks++;
	if (!__atomic_load_n(&sb_poster_started, __ATOMIC_RELAXED)) {
		if (ticks == 2 || (sb_prewarm_tries > 0 && ticks >= wake_ticks + 6 && sb_prewarm_tries < 8)) {
			wake_ticks = ticks;
			sb_wake_posterboard(NULL);
		}
	}
	if (__atomic_load_n(&sb_poster_started, __ATOMIC_RELAXED)) {
		say("hakios: SpringBoard: wallpaper: CollectionsPoster is running; the retry timer stops after %u requests\n",
		    sb_restore_tries);
		return;
	}
	if (__atomic_load_n(&main_probes_answered, __ATOMIC_RELAXED) > 0) {
		ui_ticks++;
		if (ui_ticks >= 2 && ((ui_ticks - 2) % 3) == 0 && sb_restore_tries < 6) {
			sb_restore_wallpaper(NULL);
		}
		if (sb_restore_tries >= 6) {
			say("hakios: SpringBoard: wallpaper: %u default requests made; the retry timer stops\n", sb_restore_tries);
			return;
		}
	} else if (ticks >= 120) {
		say("hakios: SpringBoard: wallpaper: the UI never started; the timer stops\n");
		return;
	}
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
	    sb_wallpaper_tick);
}

/* ---- the lock screen's clock: diagnostics, and a timer if CoreAnimation's display link never fires -- */

/*
 * SBFLockScreenDateViewController asks SBUIPreciseClockTimer (SpringBoardUIServices) for minute updates. That
 * timer drives a CADisplayLink on the main run loop; on this port the callbacks have been seen not to arrive,
 * leaving the clock frozen at the minute it first appeared. Here the methods are watched by name (no build
 * addresses), and if no display link tick is seen for half a second a main-queue timer calls _handleTimePassed
 * and updateTimeNow on the date view controllers seen, so the minute changes as on a phone.
 */
static unsigned clock_dl_ticks, clock_dl_said, clock_handle_said, clock_update_said, clock_logs;
static void *clock_controllers[4];
static unsigned clock_controllers_n;
static bool clock_hooks_done;

static void (*original_clock_on_display_link)(id, SEL, id);
static void (*original_clock_handle_time_passed)(id, SEL);
static void (*original_clock_update_display_link)(id, SEL);
static void (*original_clock_view_will_appear)(id, SEL, BOOL);
static void (*original_clock_view_did_disappear)(id, SEL, BOOL);
static void (*original_clock_start_update_timer)(id, SEL);
static void (*original_clock_stop_update_timer)(id, SEL);
static void (*original_clock_update_time_now)(id, SEL);
static void (*original_clock_set_date_provider)(id, SEL, id);

static void
clock_capture(id self)
{
	for (unsigned i = 0; i < clock_controllers_n; i++) {
		if (clock_controllers[i] == (void *)self) {
			return;
		}
	}
	if (clock_controllers_n < sizeof(clock_controllers) / sizeof(clock_controllers[0])) {
		clock_controllers[clock_controllers_n++] = (void *)self;
	}
}

static void
clock_on_display_link(id self, SEL selector, id link)
{
	clock_dl_ticks++;
	if (clock_dl_said++ < 6) {
		say("hakios: clock: _onDisplayLink: tick %u (%s)\n", clock_dl_ticks, object_getClassName(self));
	}
	if (original_clock_on_display_link != NULL) {
		original_clock_on_display_link(self, selector, link);
	}
}

static void
clock_handle_time_passed(id self, SEL selector)
{
	if (clock_handle_said++ < 6) {
		say("hakios: clock: _handleTimePassed called\n");
	}
	if (original_clock_handle_time_passed != NULL) {
		original_clock_handle_time_passed(self, selector);
	}
}

static void
clock_update_display_link(id self, SEL selector)
{
	if (clock_handle_said++ < 6) {
		say("hakios: clock: _updateDisplayLink called\n");
	}
	if (original_clock_update_display_link != NULL) {
		original_clock_update_display_link(self, selector);
	}
}

static void
clock_view_will_appear(id self, SEL selector, BOOL appear)
{
	clock_capture(self);
	if (clock_logs++ < 12) {
		say("hakios: clock: date view controller %p viewWillAppear:%d\n", (void *)self, appear);
	}
	if (original_clock_view_will_appear != NULL) {
		original_clock_view_will_appear(self, selector, appear);
	}
}

static void
clock_view_did_disappear(id self, SEL selector, BOOL appear)
{
	if (clock_logs++ < 12) {
		say("hakios: clock: date view controller %p viewDidDisappear:%d\n", (void *)self, appear);
	}
	if (original_clock_view_did_disappear != NULL) {
		original_clock_view_did_disappear(self, selector, appear);
	}
}

static void
clock_start_update_timer(id self, SEL selector)
{
	clock_capture(self);
	if (clock_logs++ < 12) {
		say("hakios: clock: date view controller %p _startUpdateTimer\n", (void *)self);
	}
	if (original_clock_start_update_timer != NULL) {
		original_clock_start_update_timer(self, selector);
	}
}

static void
clock_stop_update_timer(id self, SEL selector)
{
	if (clock_logs++ < 12) {
		say("hakios: clock: date view controller %p _stopUpdateTimer\n", (void *)self);
	}
	if (original_clock_stop_update_timer != NULL) {
		original_clock_stop_update_timer(self, selector);
	}
}

static void
clock_update_time_now(id self, SEL selector)
{
	clock_capture(self);
	if (clock_update_said++ < 8) {
		say("hakios: clock: updateTimeNow on %p\n", (void *)self);
	}
	if (original_clock_update_time_now != NULL) {
		original_clock_update_time_now(self, selector);
	}
}

static void
clock_set_date_provider(id self, SEL selector, id provider)
{
	clock_capture(self);
	if (clock_logs++ < 12) {
		say("hakios: clock: date view controller %p setDateProvider:%s\n", (void *)self,
		    provider != nil ? object_getClassName(provider) : "nil");
	}
	if (original_clock_set_date_provider != NULL) {
		original_clock_set_date_provider(self, selector, provider);
	}
}

static void
clock_watch_install(void)
{
	if (clock_hooks_done) {
		return;
	}
	Class date = objc_getClass("SBFLockScreenDateViewController");
	Class timer = objc_getClass("SBUIPreciseClockTimer");

	if (date == Nil || timer == Nil) {
		return;
	}
	clock_hooks_done = true;
	replace_method_by_name('-', "SBUIPreciseClockTimer", "_onDisplayLink:", (IMP)clock_on_display_link,
	    (IMP *)&original_clock_on_display_link);
	replace_method_by_name('-', "SBUIPreciseClockTimer", "_handleTimePassed", (IMP)clock_handle_time_passed,
	    (IMP *)&original_clock_handle_time_passed);
	replace_method_by_name('-', "SBUIPreciseClockTimer", "_updateDisplayLink", (IMP)clock_update_display_link,
	    (IMP *)&original_clock_update_display_link);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "viewWillAppear:", (IMP)clock_view_will_appear,
	    (IMP *)&original_clock_view_will_appear);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "viewDidDisappear:", (IMP)clock_view_did_disappear,
	    (IMP *)&original_clock_view_did_disappear);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "_startUpdateTimer", (IMP)clock_start_update_timer,
	    (IMP *)&original_clock_start_update_timer);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "_stopUpdateTimer", (IMP)clock_stop_update_timer,
	    (IMP *)&original_clock_stop_update_timer);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "updateTimeNow", (IMP)clock_update_time_now,
	    (IMP *)&original_clock_update_time_now);
	replace_method_by_name('-', "SBFLockScreenDateViewController", "setDateProvider:", (IMP)clock_set_date_provider,
	    (IMP *)&original_clock_set_date_provider);
	say("hakios: clock: watching SBUIPreciseClockTimer and SBFLockScreenDateViewController (%s)\n", "by name");
}

static bool clock_main_pending;
static void clock_fallback_tick(void *context);

/* Runs on SpringBoard's main queue: UIKit and the date view controllers are only ever touched here. */
static void
clock_fallback_main(void *context)
{
	static unsigned last_ticks, quiet;
	Class timer_class = objc_getClass("SBUIPreciseClockTimer");
	id timer = nil;
	time_t now = time(NULL);

	(void)context;
	clock_watch_install();
	unsigned ticks = __atomic_load_n(&clock_dl_ticks, __ATOMIC_RELAXED);
	if (ticks == last_ticks) {
		quiet++;
		if (timer_class != Nil && class_getClassMethod(timer_class, sel_registerName("sharedInstance")) != NULL) {
			timer = ((id (*)(Class, SEL))objc_msgSend)(timer_class, sel_registerName("sharedInstance"));
		}
		if (timer != nil && class_getInstanceMethod(object_getClass(timer), sel_registerName("_handleTimePassed")) != NULL) {
			((void (*)(id, SEL))objc_msgSend)(timer, sel_registerName("_handleTimePassed"));
		}
		for (unsigned i = 0; i < clock_controllers_n; i++) {
			id controller = (id)clock_controllers[i];

			if (controller != nil && class_getInstanceMethod(object_getClass(controller), sel_registerName("updateTimeNow")) != NULL) {
				((void (*)(id, SEL))objc_msgSend)(controller, sel_registerName("updateTimeNow"));
			}
		}
		if (quiet == 1 || quiet == 4 || quiet == 20) {
			say("hakios: clock: display link silent (%u ticks seen), forcing minute updates (time %ld)\n", ticks, (long)now);
		}
	} else {
		quiet = 0;
	}
	last_ticks = ticks;
	if (clock_logs < 16 && (clock_logs == 0 || (now % 5) == 0)) {
		clock_logs++;
		say("hakios: clock: time %ld, display link ticks %u, handlers %u, date controllers %u, hooks %s\n", (long)now, ticks,
		    original_clock_handle_time_passed != NULL ? 1u : 0u, clock_controllers_n, clock_hooks_done ? "installed" : "waiting");
	}
	__atomic_store_n(&clock_main_pending, false, __ATOMIC_RELAXED);
}

/* Driven from a global queue, so a stalled main queue is detected and logged rather than silently stopping
 * the timer; the work itself is only posted to the main queue, one at a time. */
static void
clock_fallback_tick(void *context)
{
	(void)context;
	if (!__atomic_exchange_n(&clock_main_pending, true, __ATOMIC_RELAXED)) {
		dispatch_async_f(dispatch_get_main_queue(), NULL, clock_fallback_main);
	}
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 500 * NSEC_PER_MSEC), dispatch_get_global_queue(0, 0), NULL,
	    clock_fallback_tick);
}

/* ---- main-queue watchdog: says whether SpringBoard's main queue is running ---------------------------------- */

static unsigned long long main_probes_sent;
static time_t main_stall_began;
static unsigned main_stall_logged;
static void main_queue_probe(void *context);

static void
main_watchdog_tick(void *context)
{
	static unsigned long long last_answered;
	unsigned long long answered = __atomic_load_n(&main_probes_answered, __ATOMIC_RELAXED);
	time_t now = time(NULL);

	(void)context;
	main_probes_sent++;
	dispatch_async_f(dispatch_get_main_queue(), NULL, main_queue_probe);
	if (answered == last_answered) {
		if (main_stall_began == 0) {
			main_stall_began = now;
		}
		if (main_stall_logged == 0 || (unsigned long)(now - main_stall_began) >= main_stall_logged + 30) {
			unsigned stalled = main_stall_began != 0 ? (unsigned)(now - main_stall_began) : 0;
			main_stall_logged = stalled + 1;
			say("hakios: SpringBoard: main queue stalled %u s: probes %llu/%llu, clock ticks %u, handlers %u, date controllers %u\n",
			    stalled, answered, main_probes_sent, __atomic_load_n(&clock_dl_ticks, __ATOMIC_RELAXED),
			    original_clock_handle_time_passed != NULL ? 1u : 0u, clock_controllers_n);
		}
	} else if (main_stall_began != 0) {
		say("hakios: SpringBoard: main queue recovered after %u s (%llu probes answered)\n",
		    (unsigned)(now - main_stall_began), answered);
		main_stall_began = 0;
		main_stall_logged = 0;
	}
	last_answered = answered;
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
	    main_watchdog_tick);
}

static void
main_queue_probe(void *context)
{
	(void)context;
	__atomic_add_fetch(&main_probes_answered, 1, __ATOMIC_RELAXED);
}

static void
main_watchdog_start(void)
{
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 30 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
	    main_watchdog_tick);
}

/* ---- remote control ------------------------------------------------------------------------------ */

#define UNLOCK_SOURCE_COVER_SHEET       24      /* what the lock screen itself passes */

static void
unlock(void)
{
	Class cls = objc_getClass("SBLockScreenManager");
	SEL shared = sel_registerName("sharedInstance"), locked = sel_registerName("isUILocked");
	SEL unlock_ui = sel_registerName("unlockUIFromSource:withOptions:");
	id manager;

	if (cls == NULL || class_getClassMethod(cls, shared) == NULL || class_getInstanceMethod(cls, locked) == NULL ||
	    class_getInstanceMethod(cls, unlock_ui) == NULL) {
		say("hakios: unlock: SBLockScreenManager is not what it was\n");
		return;
	}
	manager = ((id (*)(Class, SEL))objc_msgSend)(cls, shared);
	if (manager == NULL) {
		say("hakios: unlock: no lock screen manager yet\n");
	} else if (!((BOOL (*)(id, SEL))objc_msgSend)(manager, locked)) {
		say("hakios: unlock: not locked\n");
	} else {
		BOOL done = ((BOOL (*)(id, SEL, long, id))objc_msgSend)(manager, unlock_ui, UNLOCK_SOURCE_COVER_SHEET, NULL);

		say("hakios: unlock: asked, answer %d\n", done);
	}
}

/*
 * The poster switcher: on Darwin 16 a long press on the lock screen's wallpaper shrinks it into a
 * row of posters to choose from or customize. The row is PosterBoard's, an application scene of
 * that process which the lock screen hosts (CSPosterSwitcherViewController, a CALayerHost of the
 * context of PosterBoard's window over an opaque black layer). PosterBoard does lay it out -- its
 * window has the posters, "Customize" and "+", the hosted context is that window's, the scene is
 * in the foreground -- but the window server draws nothing of that context, with either
 * renderer, so what is left is the black layer under it, until a swipe up takes the switcher
 * away. Why is not known: the display is not in secure mode, SpringBoard counts the user as
 * authenticated, the same nesting of hosted contexts works for the wallpaper itself.
 * Until it is, the switcher is not offered, the way SpringBoard itself withholds it where it has
 * none (an iPad, Guided Access): its policy says the capability is not there, and the long press
 * does nothing.
 *
 * iOS 27 (HAKIOS_POSTER_SWITCHER=1, darwin/userland/inj26.sh): offered as iOS offers it. There the long
 * press restarted SpringBoard ("process was nil" in -[SBApplicationSceneUpdateTransaction
 * _notifyObserversOfClientConnection:]) as long as PosterBoard ran as a system daemon, a process
 * FrontBoard did not know; it is a launch angel again (darwin/tools/mkimage26.py), started in the user's
 * domain as on an iPhone, and the switcher opens: the row of posters with "Customize" and "+", and a
 * swipe up takes it away. Boot-arg poster_switcher=0 withholds it, poster_switcher=1 offers it.
 */
#ifndef HAKIOS_POSTER_SWITCHER
#define HAKIOS_POSTER_SWITCHER  0
#endif
static BOOL (*original_poster_switcher_allowed)(id self, SEL selector, id *explanation);

static BOOL
poster_switcher_allowed(id self, SEL selector, id *explanation)
{
	static int wanted = -1;         /* offered as iOS offers it: HAKIOS_POSTER_SWITCHER, or boot-arg poster_switcher=0/1 */

	if (wanted < 0) {
		char args[1024] = "";
		size_t size = sizeof(args) - 1;
		const char *at = NULL;

		wanted = HAKIOS_POSTER_SWITCHER;
		if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0) {
			for (at = strstr(args, "poster_switcher="); at != NULL && at != args && at[-1] != ' ';
			    at = strstr(at + 1, "poster_switcher=")) {
			}
		}
		if (at != NULL && (at[16] == '0' || at[16] == '1')) {
			wanted = at[16] == '1';
		}
	}
	if (wanted && original_poster_switcher_allowed != NULL) {
		return original_poster_switcher_allowed(self, selector, explanation);
	}
	if (explanation != NULL) {
		*explanation = (id)CFSTR("the poster switcher is not shown here (see inject_sb.c)");
	}
	return NO;
}

/*
 * What SpringBoard has put on the screen, as CoreAnimation has it: every layer of every window, a
 * line each -- class and name, place, opacity, what it shows (an image, a colour, another
 * process's layers), and what is done to it: its filters by type with their inputs, in order,
 * the compositing filter, the mask. That is where a picture that comes out wrong on one renderer
 * and right on another is described: the same description goes to both.
 */
#define SEND(type, object, name)        ((type (*)(id, SEL))objc_msgSend)((id)(object), sel_registerName(name))
#define SEND1(type, object, name, argument_type, argument) \
	((type (*)(id, SEL, argument_type))objc_msgSend)((id)(object), sel_registerName(name), argument)

static const char *layers_of = "";               /* in another program than SpringBoard: " of" and its name */

static const char *
text_of(id object)
{
	id text = object ? SEND(id, object, "description") : NULL;

	return text ? SEND(const char *, text, "UTF8String") : "-";
}

/*
 * The switcher of running applications lays a wash of wallpaper over every card behind the front
 * one, above the dimming: -[SBAppSwitcherPageView _createOrDestroyWallpaperOverlayView] makes it,
 * PaperBoardUI fills it from the image provider of the wallpaper, and the result is drawn at about
 * fifteen per cent (the layer tree: SBWallpaperEffectView at opacity 0.1497 -> PBUIFakeBlurView ->
 * PBUIWallpaperView -> PBUISnapshotReplicaView -> a UIImageView).
 *
 * Here there is no picture of the wallpaper to put in it. The wallpaper itself is drawn live by
 * PosterBoard, in another process, and hosted into SpringBoard's layer tree; SpringBoard has no
 * bitmap of it, and nothing ever bakes one -- after three and a half minutes of an idle phone
 * /var/mobile/Library holds sixty directories and not one of them is PaperBoard, PosterBoard or
 * Wallpaper. So the provider hands over a placeholder: 846 x 1827 pixels of one colour,
 * (179, 77, 179), which CoreAnimation compresses to ASTC and draws over the two cards on the left
 * at 14.9 per cent. That is what made them purple instead of merely dimmed.
 *
 * The dimming itself is right and stays: two draws of a flat black at 11.4 per cent, which is the
 * shadow one expects to see. Only the wash is left out, because a wash of a colour that is not the
 * wallpaper's is worse than no wash at all. When something here can give PaperBoardUI a real
 * picture of the wallpaper, this hook is what should go -- and until then switcher_wallpaper=1
 * among the boot-args puts it back as Darwin asks for it, so that whoever works on the wallpaper can
 * see at once whether their picture arrives, without rebuilding an image to find out.
 */
static void (*original_switcher_wallpaper_overlay)(id self, SEL selector);

static void
switcher_wallpaper_overlay(id self, SEL selector)
{
	static int wanted = -1;         /* boot-arg switcher_wallpaper=1: have it back, placeholder and all */
	static unsigned told;

	if (wanted < 0) {
		char args[1024] = "";
		size_t size = sizeof(args) - 1;
		const char *at;

		wanted = sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 &&
		    (at = strstr(args, "switcher_wallpaper=1")) != NULL && (at == args || at[-1] == ' ');
	}
	if (told++ == 0) {
		say("hakios: the switcher's wash of wallpaper is %s\n", wanted ?
		    "drawn as Darwin asks (switcher_wallpaper=1)" : "left out: there is no picture of the wallpaper for it");
	}
	if (wanted) {
		original_switcher_wallpaper_overlay(self, selector);
	}
}

/*
 * SIRI'S ORB, which is where SpringBoard dies on this port.
 *
 * -[SpringBoard applicationDidFinishLaunching:] builds the banner manager, which builds
 * SBAssistantController, which builds Siri's presentation controller, whose -prewarmOrbViewShaders
 * makes a SUICOrbView whose -_updateMetalTextureRasterSize: asks Metal for something Metal will not
 * give: _MTLReportFailure, then abort. 48 times in the boot of 21 October, every 8.3 seconds, with
 * backboardd alive throughout for the first time.
 *
 * The message Metal reported is in none of our logs -- SpringBoard's own os_log output never
 * reaches them, where backboardd's did -- so this stands one frame above the fall and says what the
 * process has to work with: whether MTLCreateSystemDefaultDevice() answers in SpringBoard at all,
 * and with which class. That one line separates two very different diseases: our device never
 * reaching this process, and our device reaching it and refusing something.
 *
 * With siri_orb=0 among the boot-args the prewarm is skipped. That fixes nothing and is not meant
 * to: it asks what SpringBoard does NEXT, which is the only way to see the wall behind this one
 * while this one still stands.
 */
static void (*original_prewarm_orb_view_shaders)(id self, SEL selector);

static bool
boot_arg_is_set(const char *word)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	const char *at;

	return sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 &&
	    (at = strstr(args, word)) != NULL && (at == args || at[-1] == ' ');
}

static void
prewarm_orb_view_shaders(id self, SEL selector)
{
	static int skip = -1;
	id (*create)(void) = (id (*)(void))dlsym(RTLD_DEFAULT, "MTLCreateSystemDefaultDevice");
	id device = create ? create() : nil;

	if (skip < 0) {
		skip = boot_arg_is_set("siri_orb=0");
	}
	if (create == NULL) {
		say("hakios: Siri's orb: MTLCreateSystemDefaultDevice is not even a symbol here\n");
	} else {
		say("hakios: Siri's orb prewarms its shaders; MTLCreateSystemDefaultDevice() = %s\n",
		    device ? object_getClassName(device) : "nil");
	}
	if (skip) {
		say("hakios: Siri's orb: the prewarm is skipped (siri_orb=0), so what follows is the next wall\n");
		return;
	}
	original_prewarm_orb_view_shaders(self, selector);
	say("hakios: Siri's orb: the prewarm RETURNED -- it did not abort this time\n");
}

/*
 * SiriUIActivation arrives only when SpringBoard first wants Siri, which is after everything else
 * this library replaces at startup. So this waits for the class rather than for a named image: the
 * notifier runs once per image already loaded and once per image afterwards, and the first time the
 * class is there the replacement goes in.
 */
static void clock_glass_hooks(void);

static void
image_added(__unused const struct mach_header *header, __unused intptr_t image_slide)
{
	static bool tried;      /* (once: an address that did not match the first time will not match on a later image) */

	clock_glass_hooks();
	if (tried || objc_getClass("SiriPresentationViewController") == NULL) {
		return;
	}
	tried = true;
	replace_method("SiriPresentationViewController", "prewarmOrbViewShaders", SIRI_PREWARM_ORB_IMP, (IMP)prewarm_orb_view_shaders,
	    (IMP *)&original_prewarm_orb_view_shaders);
	say("hakios: Siri's orb: the prewarm is %s\n",
	    original_prewarm_orb_view_shaders ? "watched" : "NOT watched (the address moved)");
}

static void
layer_filter(id filter, const char *what, int depth)
{
	static const char *const inputs[] = { "inputColorMatrix", "inputRadius", "inputAmount", "inputColor", "inputAngle",
		                              "inputPremultipliedValues", "inputNormalizeEdges", "inputReversed" };
	char line[1024];
	size_t n;

	if (!class_respondsToSelector(object_getClass(filter), sel_registerName("type"))) {
		say("hakios: layers%s: %*s  %s %s\n", layers_of, 2 * depth, "", what, text_of(filter));     /* a name alone */
		return;
	}
	n = (size_t)snprintf(line, sizeof(line), "%s %s \"%s\"%s", what, text_of(SEND(id, filter, "type")),
	    text_of(SEND(id, filter, "name")), SEND(BOOL, filter, "isEnabled") ? "" : " (disabled)");
	for (size_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]) && n < sizeof(line); i++) {
		id key = SEND1(id, objc_getClass("NSString"), "stringWithUTF8String:", const char *, inputs[i]);
		id value = SEND1(id, filter, "valueForKey:", id, key);
		float m[20];

		if (value == NULL) {
			continue;
		}
		if (i == 0 && class_respondsToSelector(object_getClass(value), sel_registerName("CAColorMatrixValue"))) {
			SEND1(void, value, "getValue:", void *, m);
			n += (size_t)snprintf(line + n, sizeof(line) - n, " %s [%.3g %.3g %.3g %.3g %.3g | %.3g %.3g %.3g %.3g %.3g | "
			    "%.3g %.3g %.3g %.3g %.3g | %.3g %.3g %.3g %.3g %.3g]", inputs[i], m[0], m[1], m[2], m[3], m[4], m[5], m[6],
			    m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14], m[15], m[16], m[17], m[18], m[19]);
		} else {
			n += (size_t)snprintf(line + n, sizeof(line) - n, " %s %s", inputs[i], text_of(value));
		}
	}
	say("hakios: layers%s: %*s  %s\n", layers_of, 2 * depth, "", line);
}

/* (what snprintf says it would have written, held to the buffer: else the next size left wraps round) */
#define HELD_MORE(n) ((n) = (n) >= sizeof(more) ? sizeof(more) - 1 : (n))
/*
 * How deep layer_line() goes: each level is a frame of more than a kilobyte and a half (more, flat) on the main
 * thread's stack, which is 1 MB; a tree (or a chain of masks) deeper than this is said to be, not walked.
 */
#define LAYERS_DEPTH_MAX 128

static void
layer_line(id layer, const char *role, int depth)
{
	struct { double x, y, w, h; } frame = SEND(typeof(frame), layer, "frame");
	const char *class_name = object_getClassName(layer);
	id contents = SEND(id, layer, "contents"), filters = SEND(id, layer, "filters"), mask = SEND(id, layer, "mask");
	id compositing = SEND(id, layer, "compositingFilter"), sublayers = SEND(id, layer, "sublayers");
	id background = SEND(id, layer, "backgroundFilters");
	void *colour = SEND(void *, layer, "backgroundColor");
	char more[1024] = "";
	size_t n = 0;

	if (SEND(BOOL, layer, "isHidden")) {
		n += (size_t)snprintf(more + n, sizeof(more) - n, " HIDDEN"); HELD_MORE(n);
	}
	if (contents != NULL) {
		id text = (id)CFCopyDescription((CFTypeRef)contents);
		const char *from = text_of(text);
		char flat[300];
		size_t k = 0;

		/*
		 * What a CGImage says about itself runs over several lines -- its colour space, how big
		 * it is, how its pixels are laid out -- and all of that is worth having on the one line,
		 * because the size and the colour space are the first things to look at when a picture
		 * comes out wrong. Every run of spaces and newlines becomes one space.
		 */
		while (from != NULL && *from != 0 && k + 1 < sizeof(flat)) {
			if (*from == ' ' || *from == '\n' || *from == '\t' || *from == '\r') {
				if (k > 0 && flat[k - 1] != ' ') {
					flat[k++] = ' ';
				}
				from++;
				continue;
			}
			flat[k++] = *from++;
		}
		flat[k] = 0;
		n += (size_t)snprintf(more + n, sizeof(more) - n, " contents %s", flat); HELD_MORE(n);
		CFRelease((CFTypeRef)text);
	}
	if (contents != NULL && class_respondsToSelector(object_getClass(layer), sel_registerName("contentsMultiplyColor")) &&
	    SEND(void *, layer, "contentsMultiplyColor") != NULL) {
		id text = (id)CFCopyDescription(SEND(void *, layer, "contentsMultiplyColor"));
		const char *numbers = strstr(text_of(text), "( ");

		n += (size_t)snprintf(more + n, sizeof(more) - n, " times %.40s", numbers ? numbers : "?"); HELD_MORE(n);
		CFRelease((CFTypeRef)text);
	}
	if (colour != NULL) {
		id text = (id)CFCopyDescription(colour);
		const char *numbers = strstr(text_of(text), "( ");

		n += (size_t)snprintf(more + n, sizeof(more) - n, " colour %.40s", numbers ? numbers : "?"); HELD_MORE(n);
		CFRelease((CFTypeRef)text);
	}
	if (strcmp(class_name, "CAPortalLayer") == 0) {
		n += (size_t)snprintf(more + n, sizeof(more) - n, " PORTAL of %p%s%s", (void *)SEND(id, layer, "sourceLayer"),
		    SEND(BOOL, layer, "hidesSourceLayer") ? " (hides it)" : "", SEND(BOOL, layer, "matchesOpacity") ? " (its opacity)" : ""); HELD_MORE(n);
	} else if (strcmp(class_name, "CABackdropLayer") == 0) {
		n += (size_t)snprintf(more + n, sizeof(more) - n, " BACKDROP group \"%s\" scale %g%s", text_of(SEND(id, layer, "groupName")),
		    SEND(double, layer, "scale"), SEND(BOOL, layer, "captureOnly") ? " (capture only)" : ""); HELD_MORE(n);
	} else if (strcmp(class_name, "CAGradientLayer") == 0) {
		struct { double x, y; } from = SEND(typeof(from), layer, "startPoint"), to = SEND(typeof(to), layer, "endPoint");
		id colours = SEND(id, layer, "colors");

		n += (size_t)snprintf(more + n, sizeof(more) - n, " GRADIENT %s from %g,%g to %g,%g at %.40s:", text_of(SEND(id, layer, "type")),
		    from.x, from.y, to.x, to.y, text_of(SEND(id, layer, "locations"))); HELD_MORE(n);
		for (long i = 0; colours != NULL && i < SEND(long, colours, "count") && n < sizeof(more); i++) {
			id text = (id)CFCopyDescription((CFTypeRef)SEND1(id, colours, "objectAtIndex:", long, i));
			const char *numbers = strstr(text_of(text), "( ");

			n += (size_t)snprintf(more + n, sizeof(more) - n, " %.30s", numbers ? numbers : "?"); HELD_MORE(n);
			CFRelease((CFTypeRef)text);
		}
	} else if (strcmp(class_name, "CAShapeLayer") == 0) {
		void *stroke = SEND(void *, layer, "strokeColor"), *fill = SEND(void *, layer, "fillColor");
		id text_stroke = stroke ? (id)CFCopyDescription(stroke) : NULL, text_fill = fill ? (id)CFCopyDescription(fill) : NULL;
		const char *ns = text_stroke ? strstr(text_of(text_stroke), "( ") : NULL, *nf = text_fill ? strstr(text_of(text_fill), "( ") : NULL;

		n += (size_t)snprintf(more + n, sizeof(more) - n, " SHAPE line %g stroke %.30s fill %.30s ends %g-%g", SEND(double, layer,
		    "lineWidth"), ns ? ns : "-", nf ? nf : "-", SEND(double, layer, "strokeStart"), SEND(double, layer, "strokeEnd")); HELD_MORE(n);
		if (text_stroke != NULL) {
			CFRelease((CFTypeRef)text_stroke);
		}
		if (text_fill != NULL) {
			CFRelease((CFTypeRef)text_fill);
		}
	} else if (strcmp(class_name, "CALayerHost") == 0) {
		n += (size_t)snprintf(more + n, sizeof(more) - n, " HOST of context %#x%s%s", SEND(unsigned, layer, "contextId"),
		    SEND(BOOL, layer, "inheritsSecurity") ? " (inherits security)" : "",
		    SEND(BOOL, layer, "rendersAsynchronously") ? " (asynchronously)" : ""); HELD_MORE(n);
	}
	{
		/* the view a layer belongs to, which is the only thing that names a layer UIKit left
		   unnamed -- and the switcher's wash of wallpaper is such a layer */
		id delegate = SEND(id, layer, "delegate");

		if (delegate != NULL) {
			n += (size_t)snprintf(more + n, sizeof(more) - n, " of %s", object_getClassName(delegate)); HELD_MORE(n);
		}
	}
	{
		id keys = SEND(id, layer, "animationKeys");

		if (SEND(BOOL, layer, "shouldRasterize")) {
			n += (size_t)snprintf(more + n, sizeof(more) - n, " RASTERIZED"); HELD_MORE(n);
		}
		for (long i = 0; keys != NULL && i < SEND(long, keys, "count") && n < sizeof(more); i++) {
			n += (size_t)snprintf(more + n, sizeof(more) - n, "%s%s", i == 0 ? " ANIMATIONS " : ",",
			    text_of(SEND1(id, keys, "objectAtIndex:", long, i))); HELD_MORE(n);
		}
	}
	say("hakios: layers%s: %*s%s%s %p \"%s\" %g,%g %gx%g opacity %g%s\n", layers_of, 2 * depth, "", role, class_name, (void *)layer,
	    text_of(SEND(id, layer, "name")), frame.x, frame.y, frame.w, frame.h, (double)SEND(float, layer, "opacity"), more);
	for (long i = 0; filters != NULL && i < SEND(long, filters, "count"); i++) {
		layer_filter(SEND1(id, filters, "objectAtIndex:", long, i), "filter", depth);
	}
	for (long i = 0; background != NULL && i < SEND(long, background, "count"); i++) {
		layer_filter(SEND1(id, background, "objectAtIndex:", long, i), "background filter", depth);
	}
	if (compositing != NULL) {
		layer_filter(compositing, "compositing filter", depth);
	}
	if (depth >= LAYERS_DEPTH_MAX && (mask != NULL || (sublayers != NULL && SEND(long, sublayers, "count") > 0))) {
		say("hakios: layers%s: %*s  (its mask and sublayers left out: deeper than %d)\n", layers_of, 2 * depth, "",
		    LAYERS_DEPTH_MAX);
		return;
	}
	if (mask != NULL) {
		layer_line(mask, "MASK ", depth + 1);
	}
	for (long i = 0; sublayers != NULL && i < SEND(long, sublayers, "count"); i++) {
		layer_line(SEND1(id, sublayers, "objectAtIndex:", long, i), "", depth + 1);
	}
}

/* Every WKWebView under a view: whether WebKit takes it for one in the background, its web process and whether that answers. */
static void
web_views(id view, int depth)
{
	Class web = objc_getClass("WKWebView");
	id subviews;
	bool is_web = false;

	if (view == NULL || depth > 40) {
		return;
	}

	for (Class c = object_getClass(view); web != NULL && c != NULL && !is_web; c = class_getSuperclass(c)) {
		is_web = c == web;
	}
	if (is_web) {
		SEL background = sel_registerName("_isBackground"), pid = sel_registerName("_webProcessIdentifier");
		SEL responsive = sel_registerName("_webProcessIsResponsive");

		say("hakios: layers%s: a WKWebView %p: in the background %s, web process %d, responsive %s, in a window %s, hidden %s\n",
		    layers_of, (void *)view, class_respondsToSelector(object_getClass(view), background) ?
		    (SEND(BOOL, view, "_isBackground") ? "YES" : "no") : "?", class_respondsToSelector(object_getClass(view), pid) ?
		    SEND(int, view, "_webProcessIdentifier") : -1, class_respondsToSelector(object_getClass(view), responsive) ?
		    (SEND(BOOL, view, "_webProcessIsResponsive") ? "yes" : "NO") : "?", SEND(id, view, "window") ? "yes" : "NO",
		    SEND(BOOL, view, "isHidden") ? "YES" : "no");
	}
	subviews = SEND(id, view, "subviews");
	for (long i = 0; subviews != NULL && i < SEND(long, subviews, "count"); i++) {
		web_views(SEND1(id, subviews, "objectAtIndex:", long, i), depth + 1);
	}
}

static void
layers(void)
{
	Class window = objc_getClass("UIWindow");
	SEL all = sel_registerName("allWindowsIncludingInternalWindows:onlyVisibleWindows:");
	id windows = window && class_getClassMethod(window, all) ? ((id (*)(Class, SEL, BOOL, BOOL))objc_msgSend)(window, all, 1, 1) : NULL;
	id application = SEND(id, objc_getClass("UIApplication"), "sharedApplication");
	id authentication = application && class_respondsToSelector(object_getClass(application),
	    sel_registerName("authenticationController")) ? SEND(id, application, "authenticationController") : NULL;

	say("hakios: layers%s: %ld windows\n", layers_of, windows ? SEND(long, windows, "count") : 0L);
	if (authentication != NULL) {
		/* (each asked only where the controller has it: Darwin 27's has no inSecureDisplayMode, and asking it ended
		 * SpringBoard, an unrecognized selector, at every com.hakios.layers) */
		Class controller = object_getClass(authentication);
		int authenticated = class_respondsToSelector(controller, sel_registerName("isAuthenticated")) ?
		    SEND(BOOL, authentication, "isAuthenticated") : -1;
		int passcode = class_respondsToSelector(controller, sel_registerName("hasPasscodeSet")) ?
		    SEND(BOOL, authentication, "hasPasscodeSet") : -1;
		int secure = class_respondsToSelector(controller, sel_registerName("inSecureDisplayMode")) ?
		    SEND(BOOL, authentication, "inSecureDisplayMode") : -1;

		say("hakios: layers: the user is %s, %s passcode, the display %s\n",
		    authenticated < 0 ? "?" : authenticated ? "authenticated" : "NOT authenticated",
		    passcode < 0 ? "? a" : passcode ? "a" : "no", secure < 0 ? "? in secure mode" : secure ? "in secure mode" : "not in secure mode");
	}
	for (long i = 0; windows != NULL && i < SEND(long, windows, "count"); i++) {
		id w = SEND1(id, windows, "objectAtIndex:", long, i);
		id scene = class_respondsToSelector(object_getClass(w), sel_registerName("windowScene")) ? SEND(id, w, "windowScene") : NULL;
		id context = class_respondsToSelector(object_getClass(w), sel_registerName("_boundContext")) ? SEND(id, w, "_boundContext") : NULL;

		say("hakios: layers%s: window %s level %g, context %#x (%ssecure, %u commits), scene %s (activation state %ld)\n",
		    layers_of, object_getClassName(w), SEND(double, w, "windowLevel"), context ? SEND(unsigned, context, "contextId") : 0,
		    context && SEND(BOOL, context, "isSecure") ? "" : "not ", context ? (unsigned)SEND(unsigned long long, context, "commitId") : 0,
		    scene ? text_of(SEND(id, scene, "_persistenceIdentifier")) : "none", scene ? SEND(long, scene, "activationState") : -1L);
		layer_line(SEND(id, w, "layer"), "", 1);
	}
	if (application != NULL) {
		say("hakios: layers%s: the application's state %ld (0 active, 1 inactive, 2 in the background)\n", layers_of,
		    SEND(long, application, "applicationState"));
	}
	for (long i = 0; windows != NULL && i < SEND(long, windows, "count"); i++) {
		web_views(SEND1(id, windows, "objectAtIndex:", long, i), 0);
	}
	say("hakios: layers%s: end\n", layers_of);
}

/*
 * The switcher of running applications, on the notification com.hakios.switcher (rwtouch notify).
 * A drag up from the bottom edge is the way to it on a phone, but the touches a script puts in do
 * not reach Darwin's system gestures -- nothing comes of such a drag, not even going home -- and two
 * presses of the home button only go home (there is no home button on a phone of this shape, and
 * what is sent as one goes home and no more). SpringBoard opens it itself for anything that is
 * not a gesture (a hardware keyboard, accessibility): SBMainSwitcherControllerCoordinator, which
 * is one for the whole program, takes "activate the main switcher not interactively, from this
 * source". The source is an analytics label; zero is "none", which is what the ones that have no
 * gesture behind them pass.
 * As it stands this is not enough: with three applications running it answers that it took the
 * request (source 0, animated and not animated alike) and the screen does not change -- the
 * application in front stays, and SpringBoard says nothing more. So the switcher still cannot be
 * reached from a script; what is left to try is the transition with a window scene
 * (_activateSwitcherValidatorWithEventLabel:animated:windowScene:), which is what its own
 * gestures use.
 */
static void
switcher(void)
{
	Class coordinator = objc_getClass("SBMainSwitcherControllerCoordinator");
	SEL activate = sel_registerName("activateMainSwitcherNoninteractivelyWithSource:animated:");
	/* (any program can post the notification: what this build's SpringBoard has not got is not asked of it) */
	id shared = coordinator != NULL && class_getClassMethod(coordinator, sel_registerName("sharedInstance")) != NULL ?
	    SEND(id, coordinator, "sharedInstance") : NULL;
	Method method = shared != NULL ? class_getInstanceMethod(object_getClass(shared), activate) : NULL;
	char source_type[2] = "", animated_type[2] = "";

	if (method == NULL) {
		say("hakios: the switcher: %s has no %s\n",
		    coordinator != NULL ? "SBMainSwitcherControllerCoordinator" : "nothing", sel_getName(activate));
		return;
	}
	/* the source is passed as an integer and animated as a BOOL: a method that takes anything else is left alone */
	method_getArgumentType(method, 2, source_type, sizeof(source_type));
	method_getArgumentType(method, 3, animated_type, sizeof(animated_type));
	if (method_getNumberOfArguments(method) != 4 || source_type[0] == 0 || strchr("qQlLiI", source_type[0]) == NULL ||
	    (animated_type[0] != 'B' && animated_type[0] != 'c')) {
		say("hakios: the switcher: %s takes %s here; left alone\n", sel_getName(activate),
		    method_getTypeEncoding(method) != NULL ? method_getTypeEncoding(method) : "?");
		return;
	}
	say("hakios: the switcher: opening it (%s, %s)\n", object_getClassName(shared),
	    method_getTypeEncoding(method) != NULL ? method_getTypeEncoding(method) : "?");
	/*
	 * It answers whether it took the request. The source is an analytics label and not every one
	 * of them is allowed from every state, so they are tried in turn until one is taken.
	 */
	/*
	 * Not animated: the animated one is taken and then nothing comes of it -- the transition it
	 * starts is the gesture's to carry, and there is no gesture here.
	 */
	for (long source = 0; source < 10; source++) {
		BOOL taken = ((BOOL (*)(id, SEL, long, BOOL))objc_msgSend)(shared, activate, source, NO);

		say("hakios: the switcher: from source %ld: %s\n", source, taken ? "taken" : "refused");
		if (taken) {
			return;
		}
	}
}

/*
 * Control Center's glyphs whole from its first frames. Its modules and their parts fade in as it
 * comes down: opacity animations, mostly springs that take up to a second to settle at 1. While a
 * layer's opacity is below 1, the window server's OpenGL ES renderer draws the vibrant glyphs in it
 * from a flattened copy that lacks the strokes composited against what is behind them, and draws them
 * whole only at full opacity: the strokes of the media controls, orientation lock, screen mirroring
 * and Focus came in only when the springs had settled, at the end of the presentation. (On an iPhone
 * they are whole all along.) So in Control Center's window an opacity animation is replaced with an
 * eased-out fade of cc_fade=MS between the same values: the modules still fade in and out, and are at
 * full opacity, glyphs whole, after a few frames. Off by default (Darwin's own animations stay as they
 * are; the real fix belongs in the drawing, not in the animations): a workaround, for checks only.
 */
#define CC_FADE_MS      0
static void (*original_add_animation_cc)(id self, SEL selector, id animation, id key);
static double cc_fade_s = CC_FADE_MS / 1000.0;
static unsigned cc_fades;

static bool
in_control_center(id layer)
{
	for (int depth = 0; layer != NULL && depth < 64; depth++) {
		id delegate = SEND(id, layer, "delegate");

		if (delegate != NULL && strcmp(object_getClassName(delegate), "SBControlCenterWindow") == 0) {
			return true;
		}
		layer = SEND(id, layer, "superlayer");
	}
	return false;
}

static void
add_animation_cc(id self, SEL selector, id animation, id key)
{
	Class basic = objc_getClass("CABasicAnimation");
	id path = animation != NULL && class_respondsToSelector(object_getClass(animation), sel_registerName("keyPath")) ?
	    SEND(id, animation, "keyPath") : NULL;

	if (path != NULL && strcmp(text_of(path), "opacity") == 0 &&
	    class_respondsToSelector(object_getClass(animation), sel_registerName("fromValue")) && in_control_center(self)) {
		id fade = SEND1(id, basic, "animationWithKeyPath:", id, path);
		id ease = SEND1(id, objc_getClass("CAMediaTimingFunction"), "functionWithName:", id,
		    SEND1(id, objc_getClass("NSString"), "stringWithUTF8String:", const char *, "easeOut"));

		SEND1(void, fade, "setFromValue:", id, SEND(id, animation, "fromValue"));
		SEND1(void, fade, "setToValue:", id, SEND(id, animation, "toValue"));
		SEND1(void, fade, "setByValue:", id, SEND(id, animation, "byValue"));
		SEND1(void, fade, "setAdditive:", BOOL, SEND(BOOL, animation, "isAdditive"));
		SEND1(void, fade, "setBeginTime:", double, SEND(double, animation, "beginTime"));
		SEND1(void, fade, "setFillMode:", id, SEND(id, animation, "fillMode"));
		SEND1(void, fade, "setRemovedOnCompletion:", BOOL, SEND(BOOL, animation, "isRemovedOnCompletion"));
		SEND1(void, fade, "setDelegate:", id, SEND(id, animation, "delegate"));
		SEND1(void, fade, "setDuration:", double, cc_fade_s);
		SEND1(void, fade, "setTimingFunction:", id, ease);
		if (cc_fades++ < 3) {
			say("hakios: Control Center: an opacity animation of %.3f s (%s) made a fade of %.3f s\n",
			    SEND(double, animation, "duration"), object_getClassName(animation), cc_fade_s);
		}
		animation = fade;
	}
	original_add_animation_cc(self, selector, animation, key);
}

static void
control_center_fades(const char *arguments)
{
	const char *setting = strstr(arguments, "cc_fade=");
	Method add = class_getInstanceMethod(objc_getClass("CALayer"), sel_registerName("addAnimation:forKey:"));

	if (setting != NULL) {
		cc_fade_s = atof(setting + 8) / 1000.0;
	}
	if (cc_fade_s <= 0 || add == NULL) {
		return;
	}
	original_add_animation_cc = (void (*)(id, SEL, id, id))method_getImplementation(add);
	method_setImplementation(add, (IMP)add_animation_cc);
}

/*
 * Open the tweak loader of the package manager's prefix, when there is one. Nothing here depends on
 * it: without a prefix (or without ElleKit in it) the file is not there and this does nothing.
 * Whether its tweaks are opened is the loader's to say: not with the boot-arg notweaks=1, nor in a
 * SpringBoard started after one that did not get far past opening them (components/tweaks/inject_tweaks.c).
 */
#define HAKIOS_TWEAK_LOADER    "/hakios/lib/libhakios-tweaks.dylib"

static void
load_tweaks(void)
{
	struct stat st;

	if (stat("/var/jb/usr/lib/TweakInject", &st) != 0) {
		return;                 /* no package manager's prefix here, so no tweaks */
	}
	if (dlopen(HAKIOS_TWEAK_LOADER, RTLD_NOW | RTLD_GLOBAL) == NULL) {
		say("hakios: the tweak loader %s: %s\n", HAKIOS_TWEAK_LOADER, dlerror());
	} else {
		say("hakios: tweaks: %s opened\n", HAKIOS_TWEAK_LOADER);
	}
}

/*
 * The frame rates SpringBoard's display links ask for. After a page of the home screen settles, something of
 * SpringBoard's goes on drawing at exactly 30 a second for most of a second (its run loop and the window server's
 * frames 33.3 ms apart, tl: a and tl: g). It is UIKit's: the display link of UIViewInProcessAnimationManager, which
 * runs the animations done in the application's own process, asks for 20..30. With dl_max=1 (the default) the rates
 * asked of that one are dropped and it runs at the panel's rate; on an iPhone with ProMotion the lower rate saves
 * power, here the panel refreshes at 120 whatever is drawn. The other display links keep what they ask (the clock's
 * 10 and 60, the motion effects' 32): run at 120 they woke SpringBoard six times as often for nothing.
 * With touch_lat=1 every display link made and every rate asked of one is said ("hakios: display link ...").
 */
typedef struct {
	float minimum, maximum, preferred;
} frame_rate_range;

static id (*original_display_link_with)(id self, SEL selector, id target, SEL action);
static void (*original_set_fps)(id self, SEL selector, long fps);
static void (*original_set_range)(id self, SEL selector, frame_rate_range range);
static bool dl_say, dl_max = true;
static unsigned dl_said;
#define DL_SAY_MAX 300
#define DL_FULL_FOR "UIViewInProcessAnimationManager"
static char dl_full;                    /* the key of the mark a display link made for DL_FULL_FOR carries */

/* (a mark on the link itself: UIKit makes one of these for every animation, and a list of them filled up at once) */
static bool
full_rate(id link)
{
	return dl_max && objc_getAssociatedObject(link, &dl_full) != NULL;
}

static const char *
caller(const void *address, char *buffer, size_t size)
{
	Dl_info info;
	const char *image;

	if (dladdr(address, &info) == 0 || info.dli_fname == NULL) {
		snprintf(buffer, size, "%p", address);
		return buffer;
	}
	image = strrchr(info.dli_fname, '/') ? strrchr(info.dli_fname, '/') + 1 : info.dli_fname;
	snprintf(buffer, size, "%s+%#lx", image, (unsigned long)((uintptr_t)address - (uintptr_t)info.dli_fbase));
	return buffer;
}

static id
display_link_with(id self, SEL selector, id target, SEL action)
{
	id link = original_display_link_with(self, selector, target, action);
	char who[256];

	if (link != NULL && target != NULL && strcmp(object_getClassName(target), DL_FULL_FOR) == 0) {
		objc_setAssociatedObject(link, &dl_full, (id)kCFBooleanTrue, OBJC_ASSOCIATION_ASSIGN);
	}
	if (dl_say && dl_said++ < DL_SAY_MAX) {
		say("hakios: display link %p made for -[%s %s] by %s\n", (void *)link, target ? object_getClassName(target) : "nil",
		    action ? sel_getName(action) : "", caller(__builtin_return_address(0), who, sizeof(who)));
	}
	return link;
}

/*
 * iOS 27 runs SpringBoard's own animations through AnimationKit (InProcessAnimationManager), whose display links it makes
 * itself (not through +displayLinkWithTarget:selector:, so never marked above) and asks a rate by the animation's speed:
 * a page of the home screen settling after the finger is lifted asked for 20..120, 30 a second, and went at exactly 30
 * (frames 33.3 ms apart, the window server's work 3 ms of them, 27.11: animA). That is ProMotion's power saving --
 * UIKit's C2LowRefreshRateEnabled -- on a panel that refreshes at 120 whatever is drawn, and the phone it passes for
 * has a 60 Hz panel and no lower rates at all. So a display link AnimationKit sets a rate on is marked as UIKit's in-process
 * one is, and runs at the panel's rate (dl_max=1, the default).
 */
static void
mark_animationkit_link(id link, const void *caller_address)
{
	Dl_info info;

	if (dl_max && link != NULL && !full_rate(link) && dladdr(caller_address, &info) != 0 && info.dli_fname != NULL &&
	    strstr(info.dli_fname, "/AnimationKit.framework/") != NULL) {
		objc_setAssociatedObject(link, &dl_full, (id)kCFBooleanTrue, OBJC_ASSOCIATION_ASSIGN);
	}
}

static void
set_fps(id self, SEL selector, long fps)
{
	char who[256];

	mark_animationkit_link(self, __builtin_return_address(0));

	if (dl_say && dl_said++ < DL_SAY_MAX) {
		say("hakios: display link %p asked for %ld a second%s by %s\n", (void *)self, fps, full_rate(self) ? " (dropped)" : "",
		    caller(__builtin_return_address(0), who, sizeof(who)));
	}
	original_set_fps(self, selector, full_rate(self) ? 0 : fps);
}

static void
set_range(id self, SEL selector, frame_rate_range range)
{
	char who[256];

	mark_animationkit_link(self, __builtin_return_address(0));

	if (dl_say && dl_said++ < DL_SAY_MAX) {
		say("hakios: display link %p asked for %.0f..%.0f, %.0f a second%s by %s\n", (void *)self, range.minimum,
		    range.maximum, range.preferred, full_rate(self) ? " (dropped)" : "", caller(__builtin_return_address(0), who, sizeof(who)));
	}
	if (full_rate(self)) {
		range = (frame_rate_range){ 0, 0, 0 };
	}
	original_set_range(self, selector, range);
}

static bool
boot_arg(const char *arguments, const char *name)
{
	const char *at = strstr(arguments, name);

	return at != NULL && (at == arguments || at[-1] == ' ');
}

/*
 * The animations SpringBoard hands the window server (an application opening from its icon and closing to it, the
 * home screen coming back, folders): the window server moves them at the rate each asks for (CAAnimation's
 * preferredFrameRateRange). Through Metal (the plug-in) it keeps to that, and what asks for nothing went at 24 a
 * second -- frames exactly 41.7 ms apart with the GPU 0.3 ms busy each; through OpenGL ES it did not. With anim_max=1
 * every animation added to a layer of SpringBoard's asks for 80..120 (a copy of it: one already added is read-only,
 * and setting it raised). touch_lat=1 says the first ones and what they asked.
 */
static void (*original_add_animation)(id self, SEL selector, id animation, id key);
static unsigned anim_said;

static void
add_animation_full_rate(id self, SEL selector, id animation, id key)
{
	SEL range_of = sel_registerName("preferredFrameRateRange"), set_range_of = sel_registerName("setPreferredFrameRateRange:");

	if (animation != NULL && class_respondsToSelector(object_getClass(animation), set_range_of)) {
		frame_rate_range asked = ((frame_rate_range (*)(id, SEL))objc_msgSend)(animation, range_of);

		if (dl_say && anim_said++ < 40) {
			say("hakios: animation %s (%s) asked for %.0f..%.0f, %.0f a second\n", object_getClassName(animation),
			    key != NULL ? text_of(key) : "", asked.minimum, asked.maximum, asked.preferred);
		}
		if (asked.maximum == 0 || asked.maximum < 120 || asked.minimum < 80) {
			id copy = SEND(id, animation, "copy");

			((void (*)(id, SEL, frame_rate_range))objc_msgSend)(copy, set_range_of, (frame_rate_range){ 80, 120, 120 });
			original_add_animation(self, selector, copy, key);
			SEND(void, copy, "release");
			return;
		}
	}
	original_add_animation(self, selector, animation, key);
}

static void
animation_rates(const char *arguments)
{
	Method add = class_getInstanceMethod(objc_getClass("CALayer"), sel_registerName("addAnimation:forKey:"));

	if (!boot_arg(arguments, "anim_max=1") || add == NULL) {
		return;
	}
	original_add_animation = (void (*)(id, SEL, id, id))method_getImplementation(add);
	method_setImplementation(add, (IMP)add_animation_full_rate);
	say("hakios: SpringBoard's animations ask for 80..120 a second (anim_max=1)\n");
}

/* two type encodings alike but for the offsets and sizes in them, which are the compiler's to choose */
static bool
same_types(const char *a, const char *b)
{
	if (a == NULL || b == NULL) {
		return false;
	}
	for (;;) {
		while (*a >= '0' && *a <= '9') a++;
		while (*b >= '0' && *b <= '9') b++;
		if (*a != *b) {
			return false;
		}
		if (*a == 0) {
			return true;
		}
		a++, b++;
	}
}

static void
display_link_rates(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	Class link = objc_getClass("CADisplayLink");
	Method made, fps, range;

	if (link == NULL || sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) != 0) {
		return;
	}
	dl_say = boot_arg(arguments, "touch_lat=1");
	dl_max = !boot_arg(arguments, "dl_max=0");
	animation_rates(arguments);
	if (!dl_say && !dl_max) {
		return;
	}
	/* (in each, the original is kept before the replacement is set: another thread can call it at once) */
	if ((made = class_getClassMethod(link, sel_registerName("displayLinkWithTarget:selector:"))) != NULL) {
		original_display_link_with = (id (*)(id, SEL, id, SEL))method_getImplementation(made);
		method_setImplementation(made, (IMP)display_link_with);
	}
	if ((fps = class_getInstanceMethod(link, sel_registerName("setPreferredFramesPerSecond:"))) != NULL) {
		original_set_fps = (void (*)(id, SEL, long))method_getImplementation(fps);
		method_setImplementation(fps, (IMP)set_fps);
	}
	/* set_range takes the range as three floats by value: with any other argument it would pass on garbage */
	if ((range = class_getInstanceMethod(link, sel_registerName("setPreferredFrameRateRange:"))) != NULL &&
	    !same_types(method_getTypeEncoding(range), "v28@0:8{CAFrameRateRange=fff}16")) {
		say("hakios: display links: -setPreferredFrameRateRange: takes %s here, not a CAFrameRateRange; left alone\n",
		    method_getTypeEncoding(range) != NULL ? method_getTypeEncoding(range) : "?");
		range = NULL;
	}
	if (range != NULL) {
		original_set_range = (void (*)(id, SEL, frame_rate_range))method_getImplementation(range);
		method_setImplementation(range, (IMP)set_range);
	}
	say("hakios: display links: made %s, fps %s, range %s%s\n", made ? "ok" : "NO", fps ? "ok" : "NO", range ? "ok" : "NO",
	    dl_max ? "; " DL_FULL_FOR "'s at the panel's rate (dl_max=1)" : "");
}

/*
 * UIKit's focus system in SpringBoard: its updates do nothing. With a hardware keyboard connected -- a Bluetooth
 * game pad in its keyboard mode is one -- UIKit moves focus with the keys, and while the home screen's pages scroll it
 * looks for the item to focus over and over (-[UIFocusSystem _updateFocusUpdateThrottle], updateFocusIfNeeded:
 * -[UIFocusUpdateContext nextFocusedItem], the deepest preferred focusable item searched through every icon): 48 % of
 * the main thread's samples in its turns of 30 ms and more, frames of 25 to 60 ms as a page swipe begins and ends, and
 * 0.6 to 1.1 s more of SpringBoard's processor time in ten swipes than with the pad off (28.11, waitstack=sbfull).
 * The keys still work in SpringBoard and in the applications, whose focus is their own; what is lost is moving
 * between the home screen's icons with the arrow keys. Boot-arg sb_focus=1: as it was.
 */
static void
focus_update_nothing(__unused id self, __unused SEL selector)
{
}

static void
focus_updates_off(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	Class focus = objc_getClass("UIFocusSystem");
	static const char *const selectors[] = { "updateFocusIfNeeded", "_updateFocusUpdateThrottle" };
	unsigned done = 0;

	if (focus == NULL || (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && boot_arg(arguments, "sb_focus=1"))) {
		return;
	}
	for (unsigned i = 0; i < sizeof(selectors) / sizeof(selectors[0]); i++) {
		Method m = class_getInstanceMethod(focus, sel_registerName(selectors[i]));

		if (m != NULL) {
			method_setImplementation(m, (IMP)focus_update_nothing);
			done++;
		}
	}
	say("hakios: SpringBoard's focus system updates nothing (%u of 2 methods; sb_focus=1: as it was)\n", done);
}

/*
 * The home screen's pages without the work of a swipe's start and end. SpringBoardHome keeps icon views for the grid
 * cells in view and a few "prefetched" past them (-[SBIconListView setCellVisibility:visibleGridCellIndexes:
 * prefetchedGridCellIndexes:]): a page's icon views go back to a pool as it scrolls away and are made anew as it
 * comes back -- 20 to 40 ms each here, an icon's gesture recognizers, label, image and, for a widget, its controller
 * and scene -- in the update cycle's idle time while the page moves (-[SBFolderView _updateCycleIdleUntil:] ->
 * _prefetchNextIconIfPossible:) or as the cells come into view; and every icon's content visibility goes "visible
 * (transitioning)" as a swipe begins and back as it settles, and a page's out of view "hidden", each change taking a
 * widget through its appearance and its scene's settings (-[SBHWidgetStackViewController viewIsAppearing:],
 * -[CHUISWidgetHostViewController setPresentationMode:], setAnimationsPaused:, -[FBScene updateSettings...]). On the
 * phone that was a turn of 35 to 60 ms of the main thread as the pan began and frames of 25 to 60 ms through and after
 * the swipe (28.11, waitstack=sbfull waitstack_ms=6). So, for the home screen (root folder) pages:
 *   - every cell counted prefetched: icon views made once and kept;
 *   - while the folder itself is visible, a page and its icons scrolled out of view stay "visible", and no icon goes
 *     "visible (transitioning)" (an application in front still hides them, through the folder's own visibility);
 *   - no idle-time prefetching, which has nothing left to make.
 * Ten swipes there and back: frames over 20 ms 33-35 (930-993 ms in them) -> 15 (465 ms), the way back with none.
 * (Tried and left: keeping the neighbouring pages in view, -additionalPartialPagesToKeepVisible 1, which made the Today
 * view's widgets anew at each return to the first page, 400 ms; prefetching while settled, which moved the work to
 * the swipe's end; every cell counted in view, which kept the clock and widgets of the page out of view drawing.)
 * Boot-arg sb_pages=0: as it was.
 */
typedef struct { unsigned long location, length; } index_range;
static Class root_folder_view, icon_view_class;
static id every_cell;
static SEL icon_location;
static void (*original_set_cell_visibility)(id, SEL, long, id, id);
static void (*original_idle_until)(id, SEL, uint64_t);
static void (*original_update_visible_cells)(id, SEL, BOOL, long, id);
static void (*original_set_icon_visibility)(id, SEL, long);
static void (*original_set_list_visibility)(id, SEL, long);
static long updating_cells_visibility = -1;     /* (the folder's own visibility, inside the class method below; main thread) */

static bool
is_root_folder_view(id self)
{
	for (Class c = object_getClass(self); c != NULL && root_folder_view != NULL; c = class_getSuperclass(c)) {
		if (c == root_folder_view) {
			return true;
		}
	}
	return false;
}

static void
set_cell_visibility(id self, SEL selector, long cells, id visible, id prefetched)
{
	id location = ((id (*)(id, SEL))objc_msgSend)(self, icon_location);

	if (location != nil && CFGetTypeID((CFTypeRef)location) == CFStringGetTypeID() &&
	    CFEqual((CFStringRef)location, CFSTR("SBIconLocationRoot"))) {
		static unsigned told;
		static int log_cells = -1;

		/* (what the home screen's pages are asked, the first 32 times: the cell visibility -- 0 none culled, as
		 * -_iconVisibilityAssertions makes it, or 1 by the index sets -- and how many cells each set has; an
		 * application opened and closed makes and drops icon views here, sb_cells=1 says it) */
		if (log_cells < 0) {
			log_cells = boot_arg_is_set("sb_cells=1");
		}
		if (told < 32 && log_cells) {
			told++;
			say("hakios: sb_cells: list %p cells %ld, visible %lu, prefetched %lu\n", (void *)self, cells,
			    visible ? ((unsigned long (*)(id, SEL))objc_msgSend)(visible, sel_registerName("count")) : 0ul,
			    prefetched ? ((unsigned long (*)(id, SEL))objc_msgSend)(prefetched, sel_registerName("count")) : 0ul);
		}
		prefetched = every_cell;
	}
	original_set_cell_visibility(self, selector, cells, visible, prefetched);
}

static void
idle_until(id self, SEL selector, uint64_t deadline)
{
	if (is_root_folder_view(self)) {
		return;
	}
	original_idle_until(self, selector, deadline);
}

static void
update_visible_cells(id self, SEL selector, BOOL prefetch, long visibility, id context)
{
	long saved = updating_cells_visibility;

	updating_cells_visibility = visibility;
	original_update_visible_cells(self, selector, prefetch, visibility, context);
	updating_cells_visibility = saved;
}

/* (-[SBIconListView updateIconViewVisibility] too, which hides the icons of a page that left view as the swipe
 * settles, under the page's own visibility: while that is "visible", so are they) */
static void (*original_update_icon_view_visibility)(id, SEL);
static SEL content_visibility;

static void
update_icon_view_visibility(id self, SEL selector)
{
	long saved = updating_cells_visibility;

	updating_cells_visibility = ((long (*)(id, SEL))objc_msgSend)(self, content_visibility);
	original_update_icon_view_visibility(self, selector);
	updating_cells_visibility = saved;
}

/* (SBHContentVisibility: 0 visible, 1 obscured, 2 hidden, 3 visible while transitioning) */
static void
set_list_visibility(id self, SEL selector, long visibility)
{
	if (updating_cells_visibility == 0 && (visibility == 1 || visibility == 2)) {
		visibility = 0;
	}
	original_set_list_visibility(self, selector, visibility);
}

static void
set_icon_visibility(id self, SEL selector, long visibility)
{
	if ((updating_cells_visibility == 0 && (visibility == 1 || visibility == 2)) ||
	    (visibility == 3 && object_getClass(self) == icon_view_class)) {
		visibility = 0;
	}
	original_set_icon_visibility(self, selector, visibility);
}

/*
 * (and a widget's icon on a page out of view not taken for obscured by its being paused: -[SBIconView
 * effectiveContentVisibility] is its content visibility, one step less while -isPaused, which an icon out of view is --
 * and the widget's controller disappeared as its page left view and appeared again as it came back, at the start of
 * the swipe back: -[SBIconView updateContentVisibilityOnCurrentImageView] -> +updateAppearStateForViewController:
 * forContentVisibility: -> -[SBHWidgetStackViewController viewIsAppearing:]. An icon without such a controller -- the
 * clock's, any application's -- is left paused as it was, its animations stopped out of view.)
 */
static long (*original_effective_visibility)(id, SEL);
static SEL custom_controller;

static long
effective_visibility(id self, SEL selector)
{
	long visibility = original_effective_visibility(self, selector);

	if (visibility == 1 && object_getClass(self) == icon_view_class &&
	    ((id (*)(id, SEL))objc_msgSend)(self, custom_controller) != nil &&
	    ((long (*)(id, SEL))objc_msgSend)(self, sel_registerName("contentVisibility")) == 0) {
		visibility = 0;
	}
	return visibility;
}

/*
 * (and the App Library, the page after the last, left warm: arriving at the last page asks it to prewarm its content
 * and leaving asks it not to -- -[SBRootFolderView setShouldPrewarmContent:ofNonIconPageAtIndex:] ->
 * -[SBHLibraryViewController setShouldPrewarmContent:] -> updateIconVisibility over every pod's icons, a turn of 21 to
 * 38 ms as a swipe to the last page settled, each time (28.11). Once warm, it stays so.)
 */
static void (*original_library_prewarm)(id, SEL, BOOL);
static bool library_warm;

static void
library_prewarm(id self, SEL selector, BOOL warm)
{
	if (!warm && library_warm) {
		return;
	}
	library_warm = library_warm || warm;
	original_library_prewarm(self, selector, warm);
}

static void
home_screen_pages(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	Class folder = objc_getClass("SBFolderView"), list = objc_getClass("SBIconListView"), index_set = objc_getClass("NSIndexSet");
	Method cells = list ? class_getInstanceMethod(list, sel_registerName("setCellVisibility:visibleGridCellIndexes:prefetchedGridCellIndexes:")) : NULL;
	Method idle = folder ? class_getInstanceMethod(folder, sel_registerName("_updateCycleIdleUntil:")) : NULL;
	Method update = folder ? class_getClassMethod(folder,
	    sel_registerName("updateVisibleCellsPrefetchingNextIconIfPossible:defaultContentVisibility:prefetchingContext:")) : NULL;
	Method list_visibility = list ? class_getInstanceMethod(list, sel_registerName("setContentVisibility:")) : NULL;
	Method icon_visibility;

	root_folder_view = objc_getClass("SBRootFolderView");
	icon_view_class = objc_getClass("SBIconView");
	icon_location = sel_registerName("iconLocation");
	icon_visibility = icon_view_class ? class_getInstanceMethod(icon_view_class, sel_registerName("setContentVisibility:")) : NULL;
	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && boot_arg(arguments, "sb_pages=0")) {
		say("hakios: the home screen's pages: as they were (sb_pages=0)\n");
		return;
	}
	if (cells == NULL || idle == NULL || update == NULL || list_visibility == NULL || icon_visibility == NULL || index_set == NULL ||
	    root_folder_view == NULL || !class_respondsToSelector(list, icon_location)) {
		say("hakios: the home screen's pages: as they were (methods not found)\n");
		return;
	}
	every_cell = ((id (*)(Class, SEL, index_range))objc_msgSend)(index_set, sel_registerName("indexSetWithIndexesInRange:"),
	    (index_range){ 0, 64 });
	CFRetain((CFTypeRef)every_cell);
	original_set_cell_visibility = (void (*)(id, SEL, long, id, id))method_setImplementation(cells, (IMP)set_cell_visibility);
	original_idle_until = (void (*)(id, SEL, uint64_t))method_setImplementation(idle, (IMP)idle_until);
	original_update_visible_cells = (void (*)(id, SEL, BOOL, long, id))method_setImplementation(update, (IMP)update_visible_cells);
	original_set_list_visibility = (void (*)(id, SEL, long))method_setImplementation(list_visibility, (IMP)set_list_visibility);
	original_set_icon_visibility = (void (*)(id, SEL, long))method_setImplementation(icon_visibility, (IMP)set_icon_visibility);
	{
		Method m = class_getInstanceMethod(objc_getClass("SBHLibraryViewController"), sel_registerName("setShouldPrewarmContent:"));

		if (m != NULL) {
			original_library_prewarm = (void (*)(id, SEL, BOOL))method_setImplementation(m, (IMP)library_prewarm);
		}
	}
	content_visibility = sel_registerName("contentVisibility");
	{
		Method m = class_getInstanceMethod(list, sel_registerName("updateIconViewVisibility"));

		if (m != NULL && class_respondsToSelector(list, content_visibility)) {
			original_update_icon_view_visibility = (void (*)(id, SEL))method_setImplementation(m, (IMP)update_icon_view_visibility);
		}
	}
	custom_controller = sel_registerName("customIconImageViewController");
	{
		Method effective = class_getInstanceMethod(icon_view_class, sel_registerName("effectiveContentVisibility"));

		if (effective != NULL && class_respondsToSelector(icon_view_class, custom_controller)) {
			original_effective_visibility = (long (*)(id, SEL))method_setImplementation(effective, (IMP)effective_visibility);
		}
	}
	say("hakios: the home screen keeps its pages' icons and their visibility through swipes (sb_pages=0: as it was)\n");
}

/*
 * Reachability: the bottom-edge swipe-down that moves the screen down. Its pan-to-deactivate gesture was a 286 ms
 * SpringBoard turn here, 251 ms of it blocked in BKSDisplayServicesSetReachabilityBounds -> the window server's
 * display IPC, and its recognizers sit on the same bottom edge as the home gesture. Without it the phone still has
 * swipe-up-to-home and the app switcher; the identity's ui-reachability=1 was the only reason SpringBoard built the
 * controller. Returning NO from its two class test methods makes -initWithWindowScene: return nil before it makes the
 * window or installs any gesture recognizer. Boot-arg sb_reachability=1: as it was.
 */
static BOOL
reachability_absent(__unused id self, __unused SEL selector)
{
	return NO;
}

static void
reachability_off(void)
{
	bool supported, scene;

	if (boot_arg_is_set("sb_reachability=1")) {
		say("hakios: SpringBoard: reachability left on (sb_reachability=1)\n");
		return;
	}
	supported = replace_method_by_name('+', "SBReachabilityController", "_reachabilitySupported", (IMP)reachability_absent, NULL);
	scene = replace_method_by_name('+', "SBReachabilityController", "_reachabilitySupportedOnWindowScene:",
	    (IMP)reachability_absent, NULL);
	say("hakios: SpringBoard: reachability %s (+_reachabilitySupported %s, +_reachabilitySupportedOnWindowScene: %s; "
	    "sb_reachability=1: as it was)\n", supported || scene ? "disabled" : "NOT disabled", supported ? "ok" : "NO",
	    scene ? "ok" : "NO");
}

/*
 * The fluid switcher's style update: _updateStyleWithCompletion: runs a block that updates the wallpaper style, home
 * screen's content requirement and backdrop type, switcher backdrop, visible item containers, hidden windows pills,
 * the plus and reopen buttons and the system aperture shadow, and then animates the changes. In the 1.5 s turn of
 * bottom-edge swipes, 106 of 345 main-thread samples were in this path. The wrappers below time each step (with
 * sb_style_log=1, or touch_lat=0 to keep the console quiet) and each can be left out with its own boot-arg while
 * the visual cost is checked:
 *   sb_style_skip_wallpaper=1   _updateWallpaperStyle
 *   sb_style_skip_visible=1     _applyStyleToVisibleItemContainersWithCompletion:
 *   sb_style_skip_pills=1       _applyStyleToHiddenWindowsPillsWithCompletion:
 *   sb_style_skip_backdrop=1    _updateHomeScreenContentRequirement, _updateHomeScreenBackdropType, _updateSwitcherBackdropType
 *   sb_style_skip_buttons=1     _updatePlusButtonStyleWithMode:completion:, _updateReopenClosedWindowsButtonWithMode:completion:
 *   sb_style_skip_shadow=1      _updateSystemApertureShadowAssertion
 * All are off by default. The methods' return values are ignored at their only call site in the style block, so a
 * void wrapper keeps the ABI it needs.
 */
static bool style_log, style_skip_wallpaper, style_skip_visible, style_skip_pills, style_skip_backdrop, style_skip_buttons, style_skip_shadow;
static void (*original_update_style_with_completion)(id, SEL, id);
static void (*original_update_wallpaper_style)(id, SEL);
static void (*original_update_home_screen_content_requirement)(id, SEL);
static void (*original_update_home_screen_backdrop_type)(id, SEL);
static void (*original_update_switcher_backdrop_type)(id, SEL);
static void (*original_apply_style_to_visible)(id, SEL, id);
static void (*original_apply_style_to_hidden_pills)(id, SEL, id);
static void (*original_update_plus_button_style)(id, SEL, long, id);
static void (*original_update_reopen_button_style)(id, SEL, long, id);
static void (*original_update_system_aperture_shadow)(id, SEL);

enum {
	ST_UPDATE_STYLE,
	ST_WALLPAPER,
	ST_HS_CONTENT,
	ST_HS_BACKDROP,
	ST_SW_BACKDROP,
	ST_VISIBLE,
	ST_PILLS,
	ST_PLUS,
	ST_REOPEN,
	ST_SHADOW,
	ST_COUNT
};
static struct {
	unsigned calls;
	uint64_t us;
} style_stats[ST_COUNT];
static unsigned style_turn_depth, style_turns;

static uint64_t
style_now_us(void)
{
	if (timebase.denom == 0) {
		mach_timebase_info(&timebase);
	}
	return now_us();
}

static uint64_t
style_begin(void)
{
	return style_log ? style_now_us() : 0;
}

/* Record one wrapped method; a sub-step inside a full style update is summarised at its end, and
 * one called on its own is said on its first five calls or whenever it takes half a millisecond. */
static void
style_end(unsigned step, uint64_t began)
{
	uint64_t elapsed;

	if (!style_log || began == 0) {
		return;
	}
	elapsed = style_now_us() - began;
	style_stats[step].calls++;
	style_stats[step].us += elapsed;
	if (style_turn_depth == 0 && (style_stats[step].calls <= 5 || elapsed >= 500)) {
		static const char *const names[ST_COUNT] = {
			"_updateStyleWithCompletion:", "_updateWallpaperStyle", "_updateHomeScreenContentRequirement",
			"_updateHomeScreenBackdropType", "_updateSwitcherBackdropType",
			"_applyStyleToVisibleItemContainersWithCompletion:", "_applyStyleToHiddenWindowsPillsWithCompletion:",
			"_updatePlusButtonStyleWithMode:completion:", "_updateReopenClosedWindowsButtonWithMode:completion:",
			"_updateSystemApertureShadowAssertion"
		};
		say("hakios: style: %s %llu us (call %u)\n", names[step], (unsigned long long)elapsed, style_stats[step].calls);
	}
}

static void
style_summary(uint64_t elapsed)
{
	say("hakios: style: turn %u: _updateStyleWithCompletion: %llu us; wallpaper %u/%llu; vis %u/%llu; pills %u/%llu; "
	    "hscontent %u/%llu; hsbackdrop %u/%llu; swbackdrop %u/%llu; plus %u/%llu; reopen %u/%llu; shadow %u/%llu us\n",
	    ++style_turns, (unsigned long long)elapsed,
	    style_stats[ST_WALLPAPER].calls, (unsigned long long)style_stats[ST_WALLPAPER].us,
	    style_stats[ST_VISIBLE].calls, (unsigned long long)style_stats[ST_VISIBLE].us,
	    style_stats[ST_PILLS].calls, (unsigned long long)style_stats[ST_PILLS].us,
	    style_stats[ST_HS_CONTENT].calls, (unsigned long long)style_stats[ST_HS_CONTENT].us,
	    style_stats[ST_HS_BACKDROP].calls, (unsigned long long)style_stats[ST_HS_BACKDROP].us,
	    style_stats[ST_SW_BACKDROP].calls, (unsigned long long)style_stats[ST_SW_BACKDROP].us,
	    style_stats[ST_PLUS].calls, (unsigned long long)style_stats[ST_PLUS].us,
	    style_stats[ST_REOPEN].calls, (unsigned long long)style_stats[ST_REOPEN].us,
	    style_stats[ST_SHADOW].calls, (unsigned long long)style_stats[ST_SHADOW].us);
}

static void
update_style_with_completion(id self, SEL selector, id completion)
{
	uint64_t began;

	if (style_log && style_turn_depth++ == 0) {
		memset(style_stats, 0, sizeof(style_stats));
	}
	began = style_begin();
	original_update_style_with_completion(self, selector, completion);
	style_end(ST_UPDATE_STYLE, began);
	if (style_log && --style_turn_depth == 0) {
		style_summary(style_stats[ST_UPDATE_STYLE].us);
	}
}

static void
update_wallpaper_style(id self, SEL selector)
{
	uint64_t began = style_begin();

	if (!style_skip_wallpaper) {
		original_update_wallpaper_style(self, selector);
	}
	style_end(ST_WALLPAPER, began);
}

static void
update_home_screen_content_requirement(id self, SEL selector)
{
	uint64_t began = style_begin();

	if (!style_skip_backdrop) {
		original_update_home_screen_content_requirement(self, selector);
	}
	style_end(ST_HS_CONTENT, began);
}

static void
update_home_screen_backdrop_type(id self, SEL selector)
{
	uint64_t began = style_begin();

	if (!style_skip_backdrop) {
		original_update_home_screen_backdrop_type(self, selector);
	}
	style_end(ST_HS_BACKDROP, began);
}

static void
update_switcher_backdrop_type(id self, SEL selector)
{
	uint64_t began = style_begin();

	if (!style_skip_backdrop) {
		original_update_switcher_backdrop_type(self, selector);
	}
	style_end(ST_SW_BACKDROP, began);
}

static void
apply_style_to_visible(id self, SEL selector, id completion)
{
	uint64_t began = style_begin();

	if (!style_skip_visible) {
		original_apply_style_to_visible(self, selector, completion);
	}
	style_end(ST_VISIBLE, began);
}

static void
apply_style_to_hidden_pills(id self, SEL selector, id completion)
{
	uint64_t began = style_begin();

	if (!style_skip_pills) {
		original_apply_style_to_hidden_pills(self, selector, completion);
	}
	style_end(ST_PILLS, began);
}

static void
update_plus_button_style(id self, SEL selector, long mode, id completion)
{
	uint64_t began = style_begin();

	if (!style_skip_buttons) {
		original_update_plus_button_style(self, selector, mode, completion);
	}
	style_end(ST_PLUS, began);
}

static void
update_reopen_button_style(id self, SEL selector, long mode, id completion)
{
	uint64_t began = style_begin();

	if (!style_skip_buttons) {
		original_update_reopen_button_style(self, selector, mode, completion);
	}
	style_end(ST_REOPEN, began);
}

static void
update_system_aperture_shadow(id self, SEL selector)
{
	uint64_t began = style_begin();

	if (!style_skip_shadow) {
		original_update_system_aperture_shadow(self, selector);
	}
	style_end(ST_SHADOW, began);
}

static bool
style_hook(const char *selector, IMP replacement, IMP *original_out)
{
	return replace_method_by_name('-', "SBFluidSwitcherViewController", selector, replacement, original_out);
}

static void
fluid_switcher_style_hooks(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	unsigned installed = 0;

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) != 0) {
		arguments[0] = 0;
	}
	style_log = boot_arg(arguments, "sb_style_log=1");
	style_skip_wallpaper = boot_arg(arguments, "sb_style_skip_wallpaper=1");
	style_skip_visible = boot_arg(arguments, "sb_style_skip_visible=1");
	style_skip_pills = boot_arg(arguments, "sb_style_skip_pills=1");
	style_skip_backdrop = boot_arg(arguments, "sb_style_skip_backdrop=1");
	style_skip_buttons = boot_arg(arguments, "sb_style_skip_buttons=1");
	style_skip_shadow = boot_arg(arguments, "sb_style_skip_shadow=1");
	installed += style_hook("_updateStyleWithCompletion:", (IMP)update_style_with_completion,
	    (IMP *)&original_update_style_with_completion);
	installed += style_hook("_updateWallpaperStyle", (IMP)update_wallpaper_style, (IMP *)&original_update_wallpaper_style);
	installed += style_hook("_updateHomeScreenContentRequirement", (IMP)update_home_screen_content_requirement,
	    (IMP *)&original_update_home_screen_content_requirement);
	installed += style_hook("_updateHomeScreenBackdropType", (IMP)update_home_screen_backdrop_type,
	    (IMP *)&original_update_home_screen_backdrop_type);
	installed += style_hook("_updateSwitcherBackdropType", (IMP)update_switcher_backdrop_type,
	    (IMP *)&original_update_switcher_backdrop_type);
	installed += style_hook("_applyStyleToVisibleItemContainersWithCompletion:", (IMP)apply_style_to_visible,
	    (IMP *)&original_apply_style_to_visible);
	installed += style_hook("_applyStyleToHiddenWindowsPillsWithCompletion:", (IMP)apply_style_to_hidden_pills,
	    (IMP *)&original_apply_style_to_hidden_pills);
	installed += style_hook("_updatePlusButtonStyleWithMode:completion:", (IMP)update_plus_button_style,
	    (IMP *)&original_update_plus_button_style);
	installed += style_hook("_updateReopenClosedWindowsButtonWithMode:completion:", (IMP)update_reopen_button_style,
	    (IMP *)&original_update_reopen_button_style);
	installed += style_hook("_updateSystemApertureShadowAssertion", (IMP)update_system_aperture_shadow,
	    (IMP *)&original_update_system_aperture_shadow);
	say("hakios: SpringBoard: fluid switcher style hooks %u of 10, timing %s%s%s%s%s%s%s\n", installed,
	    style_log ? "on" : "off", style_skip_wallpaper ? " skip-wallpaper" : "", style_skip_visible ? " skip-visible" : "",
	    style_skip_pills ? " skip-pills" : "", style_skip_backdrop ? " skip-backdrop" : "",
	    style_skip_buttons ? " skip-buttons" : "", style_skip_shadow ? " skip-shadow" : "");
}

/*
 * The card's clip held through the close gesture's end. When the finger lets go of an app being closed, SpringBoard
 * lays the switcher out for the end of the close -- the card's clipping view (_SBFActualClippingView) goes to its final
 * bounds, 414x414 of the 896 points the card is tall -- and commits that (-[SBFluidSwitcherGestureWorkspaceTransaction
 * handleTransitionRequestForGestureComplete:fromGestureManager:] flushes; else UIKit's next update cycle does); the
 * presentation modifiers that animate the clip there from the whole card are attached only after that commit
 * (BSRunLoopPerformAfterCACommit), by a later update cycle. On an iPhone the clip has modifiers already, from the finger
 * dragging the card. Here, for a close begun right after the app opened, SpringBoard's main thread is still busy with
 * the opening (150-400 ms of processor time a transition, app-open-limits) and the drag never got its modifiers: the
 * window server drew the card clipped to its upper 46% -- the "half" of the close animation, straight across under
 * Bluetooth, 2-4 frames (01.12: 2 of 18 such closes, the commits logged in SpringBoard, the frames recorded). So a
 * clip that jumps with no modifiers and no animation of its own keeps its old bounds and position on screen (an
 * animation from the old value to the old value) until its first modifier comes, 0.6 s at most.
 * /private/var/tmp/hakios-no-clip-hold turns it off.
 */
#define SB_HOLD_SECONDS 0.6
static void (*sb_uiview_set_bounds)(id, SEL, CGRect);
static void (*sb_uiview_set_center)(id, SEL, CGPoint);
static void (*sb_old_add_modifier)(id, SEL, id);

static bool
sb_hold_off(void)
{
	static int off = -1;
	if (off < 0) off = access("/private/var/tmp/hakios-no-clip-hold", F_OK) == 0;
	return off;
}

static long
sb_modifier_count(id layer)
{
	id mods = ((id (*)(id, SEL))objc_msgSend)(layer, sel_registerName("presentationModifiers"));
	return mods != nil ? ((long (*)(id, SEL))objc_msgSend)(mods, sel_registerName("count")) : 0;
}

static bool sb_animated(id layer, const char *keyPath);

static void
sb_hold(id layer, const char *keyPath, const void *value, const char *type, size_t size)
{
	(void)size;
	/* (a hold already there is what the screen shows: layout sets the frame several times over, the later old values
	 * are the new ones -- replacing it held the clip at its final 414 points, the very "half") */
	{
		char k[48];
		snprintf(k, sizeof(k), "hakios.hold.%s", keyPath);
		if (sb_animated(layer, k)) return;
	}
	id key = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), keyPath);
	char holdKey[48];
	snprintf(holdKey, sizeof(holdKey), "hakios.hold.%s", keyPath);
	id hk = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), holdKey);
	id v = ((id (*)(id, SEL, const void *, const char *))objc_msgSend)((id)objc_getClass("NSValue"), sel_registerName("valueWithBytes:objCType:"), value, type);
	id a = ((id (*)(id, SEL, id))objc_msgSend)((id)objc_getClass("CABasicAnimation"), sel_registerName("animationWithKeyPath:"), key);
	((void (*)(id, SEL, id))objc_msgSend)(a, sel_registerName("setFromValue:"), v);
	((void (*)(id, SEL, id))objc_msgSend)(a, sel_registerName("setToValue:"), v);
	((void (*)(id, SEL, double))objc_msgSend)(a, sel_registerName("setDuration:"), SB_HOLD_SECONDS);
	((void (*)(id, SEL, id, id))objc_msgSend)(layer, sel_registerName("addAnimation:forKey:"), a, hk);
}

static bool
sb_animated(id layer, const char *keyPath)
{
	id key = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), keyPath);
	return ((id (*)(id, SEL, id))objc_msgSend)(layer, sel_registerName("animationForKey:"), key) != nil;
}

static void
sb_clip_set_bounds(id self, SEL cmd, CGRect b)
{
	id layer = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("layer"));
	CGRect old = ((CGRect (*)(id, SEL))objc_msgSend)(layer, sel_registerName("bounds"));
	long nm = sb_modifier_count(layer);

	sb_uiview_set_bounds(self, cmd, b);
	if (sb_hold_off() || nm != 0 || old.size.height < 100 || fabs(b.size.height - old.size.height) < old.size.height * 0.2 ||
	    sb_animated(layer, "bounds")) {
		return;
	}
	sb_hold(layer, "bounds", &old, "{CGRect={CGPoint=dd}{CGSize=dd}}", sizeof(old));
}

static void
sb_clip_set_center(id self, SEL cmd, CGPoint c)
{
	id layer = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("layer"));
	CGPoint old = ((CGPoint (*)(id, SEL))objc_msgSend)(layer, sel_registerName("position"));
	long nm = sb_modifier_count(layer);
	bool holding = ((id (*)(id, SEL, id))objc_msgSend)(layer, sel_registerName("animationForKey:"),
	    ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), "hakios.hold.bounds")) != nil;

	sb_uiview_set_center(self, cmd, c);
	/* (with its bounds: the position that went with them) */
	if (sb_hold_off() || nm != 0 || !holding || sb_animated(layer, "position")) {
		return;
	}
	sb_hold(layer, "position", &old, "{CGPoint=dd}", sizeof(old));
}

static void (*sb_uiview_set_frame)(id, SEL, CGRect);

static void
sb_clip_set_frame(id self, SEL cmd, CGRect f)
{
	id layer = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("layer"));
	CGRect old = ((CGRect (*)(id, SEL))objc_msgSend)(layer, sel_registerName("bounds"));
	CGPoint oldp = ((CGPoint (*)(id, SEL))objc_msgSend)(layer, sel_registerName("position"));
	long nm = sb_modifier_count(layer);

	sb_uiview_set_frame(self, cmd, f);
	if (sb_hold_off() || nm != 0 || old.size.height < 100 || fabs(f.size.height - old.size.height) < old.size.height * 0.2 ||
	    sb_animated(layer, "bounds")) {
		return;
	}
	sb_hold(layer, "bounds", &old, "{CGRect={CGPoint=dd}{CGSize=dd}}", sizeof(old));
	if (!sb_animated(layer, "position")) sb_hold(layer, "position", &oldp, "{CGPoint=dd}", sizeof(oldp));
}

static void
sb_add_modifier(id self, SEL cmd, id modifier)
{
	sb_old_add_modifier(self, cmd, modifier);
	for (int k = 0; k < 2; k++) {
		id hk = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"),
		    k == 0 ? "hakios.hold.bounds" : "hakios.hold.position");
		if (((id (*)(id, SEL, id))objc_msgSend)(self, sel_registerName("animationForKey:"), hk) != nil) {
			((void (*)(id, SEL, id))objc_msgSend)(self, sel_registerName("removeAnimationForKey:"), hk);
		}
	}
}

static void
sb_clip_hold_install(void)
{
	Class clip = objc_getClass("_SBFActualClippingView"), view = objc_getClass("UIView"), layer = objc_getClass("CALayer");
	Method b = class_getInstanceMethod(view, sel_registerName("setBounds:")), c = class_getInstanceMethod(view, sel_registerName("setCenter:"));
	Method fr = class_getInstanceMethod(view, sel_registerName("setFrame:"));
	Method m = class_getInstanceMethod(layer, sel_registerName("addPresentationModifier:"));

	if (clip == Nil || b == NULL || c == NULL || m == NULL) {
		say("hakios: SpringBoard: the card's clip hold: %s\n", clip == Nil ? "no _SBFActualClippingView" : "a method is missing");
		return;
	}
	sb_uiview_set_bounds = (void (*)(id, SEL, CGRect))method_getImplementation(b);
	sb_uiview_set_center = (void (*)(id, SEL, CGPoint))method_getImplementation(c);
	/* (the clipping view's own setBounds:/setCenter:, calling UIView's: no other view pays for it) */
	class_addMethod(clip, sel_registerName("setBounds:"), (IMP)sb_clip_set_bounds, method_getTypeEncoding(b));
	class_addMethod(clip, sel_registerName("setCenter:"), (IMP)sb_clip_set_center, method_getTypeEncoding(c));
	if (fr != NULL) {
		sb_uiview_set_frame = (void (*)(id, SEL, CGRect))method_getImplementation(fr);
		class_addMethod(clip, sel_registerName("setFrame:"), (IMP)sb_clip_set_frame, method_getTypeEncoding(fr));
	}
	sb_old_add_modifier = (void (*)(id, SEL, id))method_getImplementation(m);
	method_setImplementation(m, (IMP)sb_add_modifier);
}

/*
 * Skip Control Center drag stretch work (boot-arg sb_cc_stretch=0|1|2|3; default 3).
 * bit 1: skip -[CCUIOverlayStatusBarPresentationProvider _applyPageStretch]
 * bit 2: skip -[CCUIStretchApplier applyStretchTo:applyScale:applyTranslation:]
 */
static unsigned cc_page_skip_count;
static unsigned cc_icon_skip_count;

static void
skip_cc_page_stretch(__unused id self, __unused SEL sel)
{
	unsigned n = ++cc_page_skip_count;

	if (n == 1 || n == 64 || n == 256) {
		say("hakios: sb_cc_stretch: _applyPageStretch skipped (%u)\n", n);
	}
}

static void
skip_cc_icon_stretch(__unused id self, __unused SEL sel, __unused id target, __unused BOOL scale, __unused BOOL translation)
{
	unsigned n = ++cc_icon_skip_count;

	if (n == 1 || n == 64 || n == 256) {
		say("hakios: sb_cc_stretch: applyStretchTo skipped (%u)\n", n);
	}
}

static void
cc_stretch_skip(const char *arguments)
{
	int mode = 0, page = 0, icon = 0;

	if (boot_arg(arguments, "sb_cc_stretch=0")) {
		return;
	} else if (boot_arg(arguments, "sb_cc_stretch=1")) {
		mode = 1;
	} else if (boot_arg(arguments, "sb_cc_stretch=2")) {
		mode = 2;
	} else {
		mode = 3;
	}
	if (mode & 1) {
		Class cls = objc_getClass("CCUIOverlayStatusBarPresentationProvider");
		Method m = cls ? class_getInstanceMethod(cls, sel_registerName("_applyPageStretch")) : NULL;
		const char *enc = m ? method_getTypeEncoding(m) : NULL;

		if (m != NULL && method_getNumberOfArguments(m) == 2 && enc != NULL && enc[0] == 'v') {
			method_setImplementation(m, (IMP)skip_cc_page_stretch);
			page = 1;
		}
	}
	if (mode & 2) {
		Class cls = objc_getClass("CCUIStretchApplier");
		Method m = cls ? class_getInstanceMethod(cls, sel_registerName("applyStretchTo:applyScale:applyTranslation:")) : NULL;
		const char *enc = m ? method_getTypeEncoding(m) : NULL;

		if (m != NULL && method_getNumberOfArguments(m) == 5 && enc != NULL && enc[0] == 'v') {
			method_setImplementation(m, (IMP)skip_cc_icon_stretch);
			icon = 1;
		}
	}
	say("hakios: sb_cc_stretch: mode=%d page=%d icon=%d\n", mode, page, icon);
}


/*
 * Control Center's material rebuilt only when it must be (boot-arg sb_ccbg=1 log, =2 skip, =3 skip with printed-trait equality; default 3; sb_ccbg=0 off).
 * Each warm open of Control Center runs a trait pass whose registry block calls -[UIView _invalidateBackground] (UIKitCore
 * 0x184804170): 31 samples (105-110 ms) of material and glass rebuild in a 256-275 ms turn (run 212247, steps 16/18), 18-22
 * of them a forced layoutBelowIfNeeded under it. The one caller that may be skipped is known by its return address: the
 * trait registry's block (0x1847f45b0, after its objc_msgSend), which calls only because a trait the background registered
 * for changed. A view in Control Center's window whose whole trait collection equals the one its material was last built
 * for is skipped; one in a hidden or detached window (the dismiss) is skipped without comparing and without storing, so the
 * next visible call compares with the collection of the last build -- but only while the settings traits (dark mode,
 * contrast, bold text, Dynamic Type) are the stored ones: such a change made while Control Center is closed rebuilds at
 * once. The first call per view, and every other caller, run the original -- among them
 * _invalidateBackgroundForVisibilityChange's Swift tail call (0x184804148): it invalidates for a subtree's visibility, an
 * input the trait collection does not hold (seen at the cold open), and the background setter (0x1847a781c, in an unnamed
 * Swift function at 0x1847a75e8 that calls it or _updateBackground). The collection is stored (retained by an associated
 * object of the view) after every original call made for a view in Control Center, hidden or not, so it is always the one
 * of the last build; a view that moved to another window loses it. No tail call: the hook's frame stays in sbstack.
 * =3 also counts as equal two collections that isEqual: tells apart but that print alike (address left out) unless the
 * traits that differ (-changedTraitsFromTraitCollection:) name the glass elevation; the first 20 such skips are said.
 * Every mode counts the calls of each burst (calls less than CCBG_BURST_GAP s apart) and says them every 10 calls and when
 * the next burst starts, at rwtouch's uptime, so a burst maps to its ui_bench step.
 * sb_ccbg=1 runs every call and keeps the store as =3 would, saying for the first CCBG_LOG_CALLS calls -- then for up to
 * CCBG_LOG_INTERESTING more at the registry site or stored and unequal -- what =3 would do (skip=), the trait names that
 * differ from the last build (changed=), and the printed traits only in the current collection (now=) or the stored (was=).
 */
#define CCBG_SITE_REGISTRY 0x1847f45b0UL
#define CCBG_SITE_VISIBILITY 0x184804148UL
#define CCBG_LOG_CALLS 60
#define CCBG_LOG_INTERESTING 200
#define CCBG_SAY_EVERY 50
#define CCBG_BURST_GAP 0.5
#define CCBG_DESC 4096

static void (*original_invalidate_background)(id, SEL);
static int ccbg_mode;
static char ccbg_key;
static Class ccbg_window_class;
static unsigned ccbg_skipped, ccbg_ran, ccbg_registry, ccbg_visibility, ccbg_other, ccbg_logged, ccbg_calls;
static unsigned ccbg_logged_interesting, ccbg_soft;
/* (resolved once in cc_background_skip: the hook runs for every background invalidation, and sel_registerName on each call
 * interns the string again) */
static SEL ccbg_sel_window, ccbg_sel_is_kind, ccbg_sel_hidden, ccbg_sel_traits, ccbg_sel_equal;
/* (mode 3: the calls of one burst -- the ones less than CCBG_BURST_GAP s apart -- counted, to tell the steps apart) */
static unsigned ccbg_bursts, ccbg_b_calls, ccbg_b_skipped, ccbg_b_registry, ccbg_b_visibility, ccbg_b_other, ccbg_b_hidden,
    ccbg_b_soft;
static double ccbg_b_start, ccbg_b_last;

static void
ccbg_desc(id object, char *buffer, size_t length)
{
	id description = object ? ((id (*)(id, SEL))objc_msgSend)(object, sel_registerName("description")) : NULL;
	const char *utf8 = description ? ((const char *(*)(id, SEL))objc_msgSend)(description, sel_registerName("UTF8String")) : NULL;

	snprintf(buffer, length, "%s", utf8 ? utf8 : "(nil)");
}

/* the items of description `a` (split at ',' ';' '<' '>') that are not items of `b`, joined by '|' into out */
static void
ccbg_diff(const char *a, const char *b, char *out, size_t length)
{
	size_t used = 0;

	out[0] = 0;
	for (const char *p = a; *p != 0;) {
		const char *end;
		size_t n;
		bool found = false;

		while (*p == ' ' || *p == ',' || *p == ';' || *p == '<' || *p == '>') p++;
		for (end = p; *end != 0 && *end != ',' && *end != ';' && *end != '<' && *end != '>'; end++) {
		}
		n = (size_t)(end - p);
		while (n > 0 && p[n - 1] == ' ') n--;
		if (n == 0) {
			p = end;
			continue;
		}
		for (const char *q = b; *q != 0 && !found;) {
			const char *qend;
			size_t m;

			while (*q == ' ' || *q == ',' || *q == ';' || *q == '<' || *q == '>') q++;
			for (qend = q; *qend != 0 && *qend != ',' && *qend != ';' && *qend != '<' && *qend != '>'; qend++) {
			}
			m = (size_t)(qend - q);
			while (m > 0 && q[m - 1] == ' ') m--;
			found = m == n && memcmp(p, q, n) == 0;
			q = qend;
		}
		if (!found && used + n + 2 < length) {
			if (used != 0) out[used++] = '|';
			memcpy(out + used, p, n);
			used += n;
			out[used] = 0;
		}
		p = end;
	}
}

/* the description of a trait collection without its object address; NULL when the buffer was too small to hold it all */
static const char *
ccbg_printed(id object, char *buffer, size_t length)
{
	const char *p;

	ccbg_desc(object, buffer, length);
	if (strlen(buffer) + 1 >= length || (p = strstr(buffer, "0x")) == NULL) {
		return NULL;
	}
	for (p += 2; (*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f'); p++) {
	}
	return p;
}

/* (rwtouch's clock for its "ui_bench: step N ... at uptime" lines (rwtouch.c uptime()): CLOCK_MONOTONIC, which on Darwin
 * runs on through sleep, where mach_absolute_time stops -- so a burst maps to a step even after the phone slept) */
static double
ccbg_uptime(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

/* the names of the traits that differ between two collections (-changedTraitsFromTraitCollection:, iOS 18 on): the ones the
 * description leaves out as well */
static void
ccbg_changed(id now, id was, char *buffer, size_t length)
{
	SEL changed = sel_registerName("changedTraitsFromTraitCollection:");

	if (now == NULL || was == NULL ||
	    !((BOOL (*)(id, SEL, SEL))objc_msgSend)(now, sel_registerName("respondsToSelector:"), changed)) {
		snprintf(buffer, length, "(unknown)");
		return;
	}
	ccbg_desc(((id (*)(id, SEL, id))objc_msgSend)(now, changed, was), buffer, length);
	for (char *p = buffer; *p != 0; p++) {
		if (*p == '\n') *p = ' ';
	}
}

/* the traits a user changes in Settings (dark mode, Increase Contrast, Bold Text, Dynamic Type) equal in both: a hidden-window
 * skip is safe only for those, since no later call is known to come for a view whose material registered only for them */
static bool
ccbg_settings_equal(id now, id was)
{
	static const char *const integers[] = { "userInterfaceStyle", "accessibilityContrast", "legibilityWeight" };
	id a, b;

	if (now == NULL || was == NULL) {
		return false;
	}
	for (size_t i = 0; i < sizeof(integers) / sizeof(integers[0]); i++) {
		SEL get = sel_registerName(integers[i]);

		if (((long (*)(id, SEL))objc_msgSend)(now, get) != ((long (*)(id, SEL))objc_msgSend)(was, get)) {
			return false;
		}
	}
	a = ((id (*)(id, SEL))objc_msgSend)(now, sel_registerName("preferredContentSizeCategory"));
	b = ((id (*)(id, SEL))objc_msgSend)(was, sel_registerName("preferredContentSizeCategory"));
	return a == b || (a != NULL && b != NULL && ((BOOL (*)(id, SEL, id))objc_msgSend)(a, sel_registerName("isEqual:"), b));
}

static void
ccbg_say_burst(const char *what)
{
	say("hakios: sb_ccbg: burst %u %s at uptime %.3f-%.3f s: %u calls, %u %s (%u of them equal only as printed), %u ran; "
	    "registry %u, visibility %u, other %u; %u in a hidden window\n", ccbg_bursts, what, ccbg_b_start, ccbg_b_last,
	    ccbg_b_calls, ccbg_b_skipped, ccbg_mode == 1 ? "=3 would skip" : "skipped", ccbg_b_soft,
	    ccbg_mode == 1 ? ccbg_b_calls : ccbg_b_calls - ccbg_b_skipped, ccbg_b_registry, ccbg_b_visibility, ccbg_b_other,
	    ccbg_b_hidden);
}

static void
ccbg_say_counts(void)
{
	say("hakios: sb_ccbg: skipped %u (%u equal only as printed), ran %u (registry %u, visibility %u, other %u)\n",
	    ccbg_skipped, ccbg_soft, ccbg_ran, ccbg_registry, ccbg_visibility, ccbg_other);
}

static void
ccbg_invalidate_background(id self, SEL selector)
{
	uintptr_t site;
	id window, stored, tc;
	bool hidden, strict = false, equal = false, skip, soft = false, settled;
	static char changed[512];

	/* (UIKit's state is the main thread's: any other caller is let through untouched) */
	if (!pthread_main_np()) {
		original_invalidate_background(self, selector);
		return;
	}
	site = ((uintptr_t)__builtin_return_address(0) & 0x7fffffffffUL) - slide;
	window = ((id (*)(id, SEL))objc_msgSend)(self, ccbg_sel_window);
	stored = objc_getAssociatedObject(self, &ccbg_key);
	if (window != NULL && !((BOOL (*)(id, SEL, Class))objc_msgSend)(window, ccbg_sel_is_kind, ccbg_window_class)) {
		/* (not Control Center's: a view that was in it built its material for another window now; it starts afresh) */
		original_invalidate_background(self, selector);
		if (stored != NULL) {
			objc_setAssociatedObject(self, &ccbg_key, NULL, OBJC_ASSOCIATION_RETAIN);
		}
		return;
	}
	if (window == NULL && stored == NULL) {
		original_invalidate_background(self, selector);
		return;
	}
	hidden = window == NULL || ((BOOL (*)(id, SEL))objc_msgSend)(window, ccbg_sel_hidden);
	/* (held across the original call: the store is made after it, and the view's collection may be replaced meanwhile) */
	tc = ((id (*)(id, SEL))objc_msgSend)(self, ccbg_sel_traits);
	if (tc != NULL) {
		CFRetain((CFTypeRef)tc);
	}
	changed[0] = 0;
	if (tc != NULL && stored != NULL) {
		strict = equal = ((BOOL (*)(id, SEL, id))objc_msgSend)(tc, ccbg_sel_equal, stored);
		if (!strict && ccbg_mode != 2 && site == CCBG_SITE_REGISTRY) {
			/* (=3, and =1 to tell what =3 would do: isEqual: is false for collections that print alike -- run 220249 calls 7
			 * and 56 -- through a trait the description omits. Equal as printed counts, except when the omitted trait is
			 * the glass elevation, which the material reads (-[UITraitCollection _glassElevationLevel] under
			 * _invalidateBackground in run 212247's dismiss turn L25761). Unproven that nothing else omitted is read: the
			 * soft skips are counted and the first named, to look for a stale material on the phone) */
			static char printed_now[CCBG_DESC], printed_was[CCBG_DESC];
			const char *a = ccbg_printed(tc, printed_now, sizeof(printed_now));
			const char *b = ccbg_printed(stored, printed_was, sizeof(printed_was));

			if (a != NULL && b != NULL && strcmp(a, b) == 0) {
				ccbg_changed(tc, stored, changed, sizeof(changed));
				soft = equal = strstr(changed, "GlassElevation") == NULL && strstr(changed, "glassElevation") == NULL;
			}
		}
	}
	/* (a hidden or detached window's call is skipped unstored only while the user's settings traits are the stored ones: a
	 * dark mode or Dynamic Type change made while Control Center is closed rebuilds there and then, since no call at the next
	 * open is known to come for every view that registered for it) */
	settled = hidden && stored != NULL && ccbg_settings_equal(tc, stored);
	skip = site == CCBG_SITE_REGISTRY && stored != NULL && (settled || equal);
	ccbg_calls++;
	{
		double now_s = ccbg_uptime();

		if (ccbg_b_calls != 0 && now_s - ccbg_b_last > CCBG_BURST_GAP) {
			ccbg_say_burst("ended");
			ccbg_b_calls = ccbg_b_skipped = ccbg_b_registry = ccbg_b_visibility = ccbg_b_other = ccbg_b_hidden = ccbg_b_soft = 0;
		}
		if (ccbg_b_calls == 0) {
			ccbg_bursts++;
			ccbg_b_start = now_s;
		}
		ccbg_b_last = now_s;
		ccbg_b_calls++;
		ccbg_b_hidden += hidden;
		ccbg_b_registry += site == CCBG_SITE_REGISTRY;
		ccbg_b_visibility += site == CCBG_SITE_VISIBILITY;
		ccbg_b_other += site != CCBG_SITE_REGISTRY && site != CCBG_SITE_VISIBILITY;
		if (skip) {
			ccbg_b_skipped++;
			ccbg_b_soft += soft;
			ccbg_soft += soft;
		}
		if (ccbg_b_calls % 10 == 0) {
			ccbg_say_burst("so far");
		}
	}
	if (site == CCBG_SITE_REGISTRY) {
		ccbg_registry++;
	} else if (site == CCBG_SITE_VISIBILITY) {
		ccbg_visibility++;
	} else {
		ccbg_other++;
	}
	if (ccbg_mode == 1 && (ccbg_logged < CCBG_LOG_CALLS ||
	    ((site == CCBG_SITE_REGISTRY || (stored != NULL && !strict)) && ccbg_logged_interesting < CCBG_LOG_INTERESTING))) {
		static char now[2048], before[2048], only_now[360], only_before[360];

		if (ccbg_logged++ >= CCBG_LOG_CALLS) {
			ccbg_logged_interesting++;
		}
		ccbg_desc(tc, now, sizeof(now));
		if (stored != NULL) {
			ccbg_desc(stored, before, sizeof(before));
			ccbg_diff(now, before, only_now, sizeof(only_now));
			ccbg_diff(before, now, only_before, sizeof(only_before));
			if (!strict && changed[0] == 0) {
				ccbg_changed(tc, stored, changed, sizeof(changed));
			}
		} else {
			snprintf(only_now, sizeof(only_now), "%.300s", now);
			snprintf(only_before, sizeof(only_before), "(none)");
		}
		say("hakios: sb_ccbg: call %u at uptime %.3f site=%#lx class=%s hidden=%d key=%d stored=%d equal=%d soft=%d settled=%d "
		    "skip=%d changed=%.300s now=%s was=%s\n", ccbg_calls, ccbg_b_last, (unsigned long)site,
		    class_getName(object_getClass(self)), hidden,
		    window ? (int)((BOOL (*)(id, SEL))objc_msgSend)(window, sel_registerName("isKeyWindow")) : -1, stored != NULL,
		    strict, soft, settled, skip, changed[0] != 0 ? changed : "-", only_now, only_before);
	}
	if (ccbg_mode >= 2 && skip) {
		ccbg_skipped++;
		if (soft && ccbg_soft <= 20) {
			say("hakios: sb_ccbg: soft skip %u (%s, uptime %.3f): isEqual: false, printed alike; changed %.300s\n", ccbg_soft,
			    class_getName(object_getClass(self)), ccbg_b_last, changed);
		}
		if (ccbg_skipped == 1 || ccbg_calls % CCBG_SAY_EVERY == 1) {
			ccbg_say_counts();
		}
		if (tc != NULL) {
			CFRelease((CFTypeRef)tc);
		}
		return;
	}
	ccbg_ran++;
	original_invalidate_background(self, selector);
	/* (what =2/=3 ran, its material was built for: kept, hidden or not; =1's calls that =3 would skip leave it as =3 would) */
	if (tc != NULL) {
		if (!skip) {
			objc_setAssociatedObject(self, &ccbg_key, tc, OBJC_ASSOCIATION_RETAIN);
		}
		CFRelease((CFTypeRef)tc);
	} else if (!skip && stored != NULL) {
		objc_setAssociatedObject(self, &ccbg_key, NULL, OBJC_ASSOCIATION_RETAIN);
	}
	if (ccbg_mode >= 2 && ccbg_calls % CCBG_SAY_EVERY == 1) {
		ccbg_say_counts();
	}
}

static void
cc_background_skip(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	const char *at;

	/* default 3 (12-16 A/B, 3+2 runs: SpringBoard CPU about a third lower, GPU and fps alike); sb_ccbg=0 turns it off */
	ccbg_mode = 3;
	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && (at = strstr(arguments, "sb_ccbg=")) != NULL &&
	    (at == arguments || at[-1] == ' ')) {
		ccbg_mode = at[strlen("sb_ccbg=")] - '0';
	}
	if (ccbg_mode < 1 || ccbg_mode > 3) {
		return;
	}
	ccbg_window_class = objc_getClass("SBControlCenterWindow");
	if (ccbg_window_class == NULL) {
		say("hakios: sb_ccbg: SBControlCenterWindow not found; left alone\n");
		return;
	}
	ccbg_sel_window = sel_registerName("window");
	ccbg_sel_is_kind = sel_registerName("isKindOfClass:");
	ccbg_sel_hidden = sel_registerName("isHidden");
	ccbg_sel_traits = sel_registerName("traitCollection");
	ccbg_sel_equal = sel_registerName("isEqual:");
#if defined(HAKIOS_IOS27)
	if (replace_method("UIView", "_invalidateBackground", 0x184804170UL, (IMP)ccbg_invalidate_background,
	    (IMP *)&original_invalidate_background)) {
		say("hakios: sb_ccbg: -[UIView _invalidateBackground] replaced (mode %d)\n", ccbg_mode);
	}
#else
	(void)ccbg_invalidate_background;
	say("hakios: sb_ccbg: only for iOS 27's UIKitCore; left alone\n");
#endif
}


/*
 * The home screen's content kept visible under Control Center (boot-arg sb_keepvis; default on, sb_keepvis=0 off).
 * When Control Center finishes presenting, -[SBHomeScreenController _controlCenterDidPresent:] (27.2: 0x227a1c248) does,
 * once the notification's window scene is its own and the presenting view occludesUnderlyingContent:
 *   [self addIconOcclusionReason:4 updateVisibleIcons:YES]; [[self iconManager] setEditing:NO]; [[self iconManager] cancelAllDrags]
 * and -[SBHomeScreenController _controlCenterWillDismiss:] (0x227a1c324) is its inverse (removeIconOcclusionReason:4
 * updateVisibleIcons:YES). The reason (an option mask, 4 = Control Center) reaches -[SBHIconManager setContentVisibility:], which
 * runs the per-icon -[SBIconView setContentVisibility:] loop (~50 ms) and, for widgets, a synchronous snapshot round trip to the
 * render server (~80 ms) -- and the dismiss and the next swipe's restore run the loop back (~71 ms). setContentVisibility: returns
 * at once when the value is unchanged (its first three instructions), so with the reason never added neither the hide nor the
 * restore does anything. The two handlers do nothing else needing the occlusion, so they are kept (editing off, drags
 * cancelled); only the add and the remove of reason 4 made from inside them are dropped. Others' reasons (and any other caller's
 * reason 4) go through, so an application in front still hides the home screen.
 */
static void (*original_cc_did_present)(id, SEL, id);
static void (*original_cc_will_dismiss)(id, SEL, id);
static void (*original_add_occlusion)(id, SEL, unsigned long, BOOL);
static void (*original_remove_occlusion)(id, SEL, unsigned long, BOOL);
static int cc_handler_depth;
static unsigned keepvis_skipped;

#define KEEPVIS_CC_REASON 4UL
#define KEEPVIS_SAY_EVERY 10

static bool
keepvis_skip(const char *what, unsigned long reasons)
{
	if (cc_handler_depth <= 0 || reasons != KEEPVIS_CC_REASON) {
		return false;
	}
	if (++keepvis_skipped % KEEPVIS_SAY_EVERY == 1) {
		say("hakios: sb_keepvis: %s of Control Center's occlusion skipped (%u so far)\n", what, keepvis_skipped);
	}
	return true;
}

static void
keepvis_add_occlusion(id self, SEL selector, unsigned long reasons, BOOL update)
{
	if (!keepvis_skip("add", reasons)) {
		original_add_occlusion(self, selector, reasons, update);
	}
}

static void
keepvis_remove_occlusion(id self, SEL selector, unsigned long reasons, BOOL update)
{
	if (!keepvis_skip("remove", reasons)) {
		original_remove_occlusion(self, selector, reasons, update);
	}
}

static void
keepvis_did_present(id self, SEL selector, id notification)
{
	cc_handler_depth++;
	original_cc_did_present(self, selector, notification);
	cc_handler_depth--;
}

static void
keepvis_will_dismiss(id self, SEL selector, id notification)
{
	cc_handler_depth++;
	original_cc_will_dismiss(self, selector, notification);
	cc_handler_depth--;
}

static void
home_screen_keep_visible(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	Class cls = objc_getClass("SBHomeScreenController");
	Method present, dismiss, add, remove;

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && boot_arg(arguments, "sb_keepvis=0")) {
		return;
	}
	present = cls ? class_getInstanceMethod(cls, sel_registerName("_controlCenterDidPresent:")) : NULL;
	dismiss = cls ? class_getInstanceMethod(cls, sel_registerName("_controlCenterWillDismiss:")) : NULL;
	add = cls ? class_getInstanceMethod(cls, sel_registerName("addIconOcclusionReason:updateVisibleIcons:")) : NULL;
	remove = cls ? class_getInstanceMethod(cls, sel_registerName("removeIconOcclusionReason:updateVisibleIcons:")) : NULL;
	if (present == NULL || dismiss == NULL || add == NULL || remove == NULL) {
		say("hakios: the home screen not kept visible under Control Center (sb_keepvis): %s not found\n",
		    cls == NULL ? "SBHomeScreenController" : present == NULL ? "_controlCenterDidPresent:" :
		    dismiss == NULL ? "_controlCenterWillDismiss:" : add == NULL ? "addIconOcclusionReason:updateVisibleIcons:" :
		    "removeIconOcclusionReason:updateVisibleIcons:");
		return;
	}
	/* (the occlusion hooks first: they act only inside the handlers, which are hooked last) */
	original_add_occlusion = (void (*)(id, SEL, unsigned long, BOOL))method_setImplementation(add, (IMP)keepvis_add_occlusion);
	original_remove_occlusion = (void (*)(id, SEL, unsigned long, BOOL))method_setImplementation(remove, (IMP)keepvis_remove_occlusion);
	original_cc_did_present = (void (*)(id, SEL, id))method_setImplementation(present, (IMP)keepvis_did_present);
	original_cc_will_dismiss = (void (*)(id, SEL, id))method_setImplementation(dismiss, (IMP)keepvis_will_dismiss);
	say("hakios: home screen kept visible under Control Center (sb_keepvis)\n");
}


/*
 * Control Center's modules made ready once after the start (default on; sb_ccwarm=0 off). The first open after a boot
 * builds the modules' controls and freezes for ~440 ms (~350 with this: 12-26, 4+4 boots); here each module is shown and hidden once, one per CCWARM_STEP_MS,
 * while Control Center's window is hidden.
 * A module that raises ends SpringBoard (this file is C, no handler), so it is tried once a boot: the next SpringBoard skips it.
 */
#define CCWARM_DELAY_S  20
#define CCWARM_STEP_MS  150

#define CCWARM_MARK     "/private/var/mobile/Library/hakios-ccwarm.boot"

static id ccwarm_window;
static CFMutableArrayRef ccwarm_modules;
static unsigned ccwarm_done, ccwarm_skipped;
static double ccwarm_spent;

static void
ccwarm_collect(id controller)
{
	id children = SEND(id, controller, "childViewControllers");
	unsigned long n = SEND(unsigned long, children, "count");

	for (unsigned long i = 0; i < n; i++) {
		id child = SEND1(id, children, "objectAtIndex:", unsigned long, i);

		if (strcmp(object_getClassName(child), "CCUIContentModuleContainerViewController") != 0) {
			ccwarm_collect(child);
			continue;
		}
		id content = SEND(id, child, "childViewControllers");
		for (unsigned long j = 0, m = SEND(unsigned long, content, "count"); j < m; j++) {
			CFArrayAppendValue(ccwarm_modules, SEND1(id, content, "objectAtIndex:", unsigned long, j));
		}
	}
}

static void
ccwarm_step(void *unused)
{
	(void)unused;
	long left = CFArrayGetCount(ccwarm_modules);

	/* done, or somebody pulled Control Center down: the rest is left to iOS */
	if (left == 0 || !SEND(BOOL, ccwarm_window, "isHidden")) {
		say("hakios: sb_ccwarm: %u modules made ready in %.0f ms (%u not hidden or not loaded, %ld left)\n",
		    ccwarm_done, ccwarm_spent * 1e3, ccwarm_skipped, left);
		CFRelease(ccwarm_modules);
		CFRelease(ccwarm_window);
		ccwarm_modules = NULL;
		ccwarm_window = NULL;
		return;
	}
	id module = (id)CFRetain(CFArrayGetValueAtIndex(ccwarm_modules, 0));
	CFArrayRemoveValueAtIndex(ccwarm_modules, 0);
	/* _appearState 0: disappeared */
	if (class_respondsToSelector(object_getClass(module), sel_registerName("_appearState")) &&
	    SEND(int, module, "_appearState") == 0 && SEND(BOOL, module, "isViewLoaded")) {
		void (*appear)(id, SEL, BOOL, BOOL) = (void (*)(id, SEL, BOOL, BOOL))objc_msgSend;
		SEL begin = sel_registerName("beginAppearanceTransition:animated:");
		double start = CFAbsoluteTimeGetCurrent();
		id view = SEND(id, module, "view");

		appear(module, begin, YES, NO);
		SEND(void, view, "setNeedsLayout");
		SEND(void, view, "layoutIfNeeded");
		SEND(void, module, "endAppearanceTransition");
		appear(module, begin, NO, NO);
		SEND(void, module, "endAppearanceTransition");
		ccwarm_spent += CFAbsoluteTimeGetCurrent() - start;
		ccwarm_done++;
	} else {
		ccwarm_skipped++;
	}
	CFRelease(module);
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, CCWARM_STEP_MS * NSEC_PER_MSEC), dispatch_get_main_queue(), NULL, ccwarm_step);
}

/* true once a boot: the mark holds the boot's start time. A mark that cannot be written counts as tried. */
static bool
ccwarm_first_this_boot(void)
{
	struct timeval boot = { 0 }, was = { 0 };
	size_t size = sizeof(boot);
	int fd;
	bool first;

	if (sysctlbyname("kern.boottime", &boot, &size, NULL, 0) != 0 || (fd = open(CCWARM_MARK, O_RDWR | O_CREAT, 0644)) < 0) {
		return false;
	}
	first = pread(fd, &was, sizeof(was), 0) != sizeof(was) || was.tv_sec != boot.tv_sec || was.tv_usec != boot.tv_usec;
	first = first && pwrite(fd, &boot, sizeof(boot), 0) == sizeof(boot) && fsync(fd) == 0;
	close(fd);
	return first;
}

static void
ccwarm_start(void *unused)
{
	(void)unused;
	id app = SEND(id, objc_getClass("UIApplication"), "sharedApplication");
	id scenes = SEND(id, SEND(id, app, "connectedScenes"), "allObjects");

	for (unsigned long i = 0, n = SEND(unsigned long, scenes, "count"); i < n; i++) {
		id scene = SEND1(id, scenes, "objectAtIndex:", unsigned long, i);

		if (!class_respondsToSelector(object_getClass(scene), sel_registerName("windows"))) {
			continue;
		}
		id windows = SEND(id, scene, "windows");
		for (unsigned long j = 0, m = SEND(unsigned long, windows, "count"); j < m; j++) {
			id window = SEND1(id, windows, "objectAtIndex:", unsigned long, j);

			if (strcmp(object_getClassName(window), "SBControlCenterWindow") != 0) {
				continue;
			}
			id root = SEND(id, window, "rootViewController");
			if (root == NULL || !SEND(BOOL, window, "isHidden")) {
				say("hakios: sb_ccwarm: Control Center's window in use or empty; nothing done\n");
				return;
			}
			if (!ccwarm_first_this_boot()) {
				say("hakios: sb_ccwarm: already tried this boot, or no mark could be written; nothing done\n");
				return;
			}
			ccwarm_window = (id)CFRetain(window);
			ccwarm_modules = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
			ccwarm_collect(root);
			say("hakios: sb_ccwarm: %ld modules found\n", (long)CFArrayGetCount(ccwarm_modules));
			ccwarm_step(NULL);
			return;
		}
	}
	say("hakios: sb_ccwarm: no SBControlCenterWindow yet; nothing done\n");
}

static void
cc_warm(void)
{
	if (!boot_arg_is_set("sb_ccwarm=0")) {
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, CCWARM_DELAY_S * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, ccwarm_start);
	}
}


/*
 * Control Center's status bar kept between presentations (boot-arg sb_ccreuse; default on, sb_ccreuse=0 off).
 * Every present costs the main thread a fresh CCUIStatusBar: -[CCUIHeaderPocketView setMode:orientationHint:] (27.2:
 * 0x226c3e3e4) returns at once when the mode is unchanged; else it removes and releases the old header background view and
 * the old status bar, and, for mode 1 and 2 (0 = dismissed: nothing is built), builds the new one --
 *   [[CCUIStatusBar alloc] initWithFrame:self.bounds windowScene:scene]; setOrientation:hint; setAlignCompactAndExpandedStatusBars:
 *   (mode == 1); setDelegate:self.statusBarDelegate; addSubview:; prepareForPresentation; setNeedsLayout; layoutIfNeeded;
 *   _updateAlpha
 * and -[CCUIMainViewController _endDismissalWithUUID:animated:] (0x226c4f2ac) ends with setMode:0 orientationHint:0 on the
 * overlayHeaderView, so each dismiss destroys the bar and each open builds it again (initWithFrame:windowScene: ~24 ms of the
 * 341 ms open turn -- STUIStatusBar's visual provider and regions -- and the teardown in the ~34 ms of the dismiss).
 * Here, when a mode change to 0 is about to release the bar, one reference of it is kept; when the next mode change builds
 * one, -[CCUIStatusBar initWithFrame:windowScene:] (inside that call only) hands back the kept bar for the same window scene
 * (after releasing the not yet initialised allocation), its frame, alpha, transform and hidden state set back to what a new
 * one has. Everything the original then does to the new bar (orientation, alignment, delegate, addSubview, prepare, layout,
 * alpha) it does to this one, and attaching it to the window registers it with the status bar server again, which pushes the
 * current data, as for a new one. Nothing else is touched; the module views, glass views and traits are not.
 */
static void (*original_hp_set_mode)(id, SEL, unsigned long, long);
static id (*original_ccsb_init)(id, SEL, CGRect, id);
static id ccreuse_parked;
static int ccreuse_depth;
static unsigned ccreuse_parks, ccreuse_reuses, ccreuse_misses;

#define CCREUSE_SAY_EVERY 10
#define CCREUSE_DIAG_CALLS 12

static void
ccreuse_set_mode(id self, SEL selector, unsigned long mode, long hint)
{
	long current = ((long (*)(id, SEL))objc_msgSend)(self, sel_registerName("mode"));
	static unsigned calls;

	if (calls < CCREUSE_DIAG_CALLS) {
		calls++;
		say("hakios: sb_ccreuse: setMode:%lu orientationHint:%ld on a %s (mode was %ld, statusBar %s, parked %s)\n", mode, hint,
		    object_getClassName(self), current, ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("statusBar")) ?
		    object_getClassName(((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("statusBar"))) : "nil",
		    ccreuse_parked ? "yes" : "no");
	}
	if (mode == 0 && current != 0 && ccreuse_parked == nil) {
		id bar = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("statusBar"));

		if (bar != nil) {
			ccreuse_parked = ((id (*)(id, SEL))objc_msgSend)(bar, sel_registerName("retain"));
			ccreuse_parks++;
			if (ccreuse_parks <= CCREUSE_DIAG_CALLS || ccreuse_parks % CCREUSE_SAY_EVERY == 1) {
				say("hakios: sb_ccreuse: Control Center's status bar %p parked (%u so far)\n", (void *)bar, ccreuse_parks);
			}
		}
	}
	ccreuse_depth++;
	original_hp_set_mode(self, selector, mode, hint);
	ccreuse_depth--;
}

static id
ccreuse_init(id self, SEL selector, CGRect frame, id scene)
{
	id bar = ccreuse_parked;
	static unsigned calls;

	if (calls < CCREUSE_DIAG_CALLS) {
		calls++;
		say("hakios: sb_ccreuse: %s initWithFrame:windowScene: (inside setMode: %d, parked %s%s%s)\n", object_getClassName(self),
		    ccreuse_depth, bar ? "yes" : "no", bar ? ", its superview " : "",
		    bar ? (((id (*)(id, SEL))objc_msgSend)(bar, sel_registerName("superview")) ? "set" : "nil") : "");
	}
	if (ccreuse_depth > 0 && bar != nil) {
		ccreuse_parked = nil;
		id superview = ((id (*)(id, SEL))objc_msgSend)(bar, sel_registerName("superview"));
		id bar_scene = ((id (*)(id, SEL))objc_msgSend)(bar, sel_registerName("windowScene"));

		if (superview == nil && (bar_scene == nil || bar_scene == scene)) {
			CGAffineTransform identity = { 1, 0, 0, 1, 0, 0 }; /* (CGAffineTransformIdentity: CoreGraphics is not linked here) */

			((void (*)(id, SEL))objc_msgSend)(self, sel_registerName("release"));
			((void (*)(id, SEL, CGRect))objc_msgSend)(bar, sel_registerName("setFrame:"), frame);
			((void (*)(id, SEL, CGFloat))objc_msgSend)(bar, sel_registerName("setAlpha:"), 1.0);
			((void (*)(id, SEL, CGAffineTransform))objc_msgSend)(bar, sel_registerName("setTransform:"), identity);
			((void (*)(id, SEL, BOOL))objc_msgSend)(bar, sel_registerName("setHidden:"), NO);
			ccreuse_reuses++;
			if (ccreuse_reuses <= CCREUSE_DIAG_CALLS || ccreuse_reuses % CCREUSE_SAY_EVERY == 1) {
				say("hakios: sb_ccreuse: Control Center's status bar %p reused (%u so far, %u parked, %u not usable; its scene %p, asked %p)\n",
				    (void *)bar, ccreuse_reuses, ccreuse_parks, ccreuse_misses, (void *)bar_scene, (void *)scene);
			}
			return bar;
		}
		ccreuse_misses++;
		say("hakios: sb_ccreuse: the parked bar %p not usable: superview %p, its scene %p, asked %p (%u so far)\n", (void *)bar,
		    (void *)superview, (void *)bar_scene, (void *)scene, ccreuse_misses);
		((void (*)(id, SEL))objc_msgSend)(bar, sel_registerName("release"));
	}
	return original_ccsb_init(self, selector, frame, scene);
}


static void
cc_status_bar_reuse(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	Class pocket, bar;
	Method set_mode, init;
	SEL needed[] = { sel_registerName("mode"), sel_registerName("statusBar"), sel_registerName("windowScene"),
	    sel_registerName("superview"), sel_registerName("setFrame:"), sel_registerName("setAlpha:"),
	    sel_registerName("setTransform:"), sel_registerName("setHidden:") };

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && boot_arg(arguments, "sb_ccreuse=0")) {
		return;
	}
	pocket = objc_getClass("CCUIHeaderPocketView");
	bar = objc_getClass("CCUIStatusBar");
	set_mode = pocket ? class_getInstanceMethod(pocket, sel_registerName("setMode:orientationHint:")) : NULL;
	init = bar ? class_getInstanceMethod(bar, sel_registerName("initWithFrame:windowScene:")) : NULL;
	if (set_mode == NULL || init == NULL || !class_respondsToSelector(pocket, needed[0]) ||
	    !class_respondsToSelector(pocket, needed[1]) || !class_respondsToSelector(bar, needed[2]) ||
	    !class_respondsToSelector(bar, needed[3]) || !class_respondsToSelector(bar, needed[4]) ||
	    !class_respondsToSelector(bar, needed[5]) || !class_respondsToSelector(bar, needed[6]) ||
	    !class_respondsToSelector(bar, needed[7])) {
		say("hakios: Control Center's status bar not reused (sb_ccreuse): %s not found\n",
		    pocket == NULL ? "CCUIHeaderPocketView" : bar == NULL ? "CCUIStatusBar" :
		    set_mode == NULL ? "setMode:orientationHint:" : init == NULL ? "initWithFrame:windowScene:" : "a selector");
		return;
	}
	original_ccsb_init = (id (*)(id, SEL, CGRect, id))method_setImplementation(init, (IMP)ccreuse_init);
	original_hp_set_mode = (void (*)(id, SEL, unsigned long, long))method_setImplementation(set_mode, (IMP)ccreuse_set_mode);
	say("hakios: Control Center's status bar kept between presentations (sb_ccreuse)\n");
}



__attribute__((constructor))
static void
hakios_springboard_init(void)
{
	const char *name = getprogname();
	size_t length = 0;
	bool activation, snapshot_format, poster_switcher;
	IMP battery_lvl, battery_st;
	int token;

	if (name == NULL) {
		return;
	}
	if (strcmp(name, "SpringBoard") != 0) {
		static char who[64];

		snprintf(who, sizeof(who), " of %s", name);
		layers_of = who;
		if ((say_fd = open("/dev/console", O_WRONLY | O_NOCTTY)) < 0) {
			say_fd = 2;
		}
		say("hakios: in %s[%d]: its layers are said on the notification com.hakios.layers\n", name, getpid());
		notify_register_dispatch("com.hakios.layers", &token, dispatch_get_main_queue(), ^(__unused int t) {
			layers();
		});
		main_other = true;
		watch_main_loop();
		return;
	}
	/*
	 * The tweaks of the package manager's prefix, if one is installed: ElleKit's loader
	 * (/var/jb/usr/lib/TweakLoader.dylib) reads /var/jb/usr/lib/TweakInject and opens the tweaks
	 * whose Filter names this process. The kernel could insert it as well (etc/inject.conf), but
	 * only one inserted library per program is reliable here, and SpringBoard's is this one; so
	 * this one opens it, the way a jailbreak's own hook does.
	 */
	load_tweaks();
	slide = (uintptr_t)_dyld_get_shared_cache_range(&length) - CACHE_BASE;
	/* (the rates SpringBoard's display links and animations ask the window server for: dl_max, anim_max) */
	display_link_rates();
	focus_updates_off();
	reachability_off();
	fluid_switcher_style_hooks();
	home_screen_pages();
	home_screen_keep_visible();
	{
		char arguments[1024] = "";
		size_t arguments_size = sizeof(arguments) - 1;

		if (sysctlbyname("kern.bootargs", arguments, &arguments_size, NULL, 0) != 0) {
			arguments[0] = 0;
		}
		cc_stretch_skip(arguments);
	}
	cc_background_skip();
	cc_warm();
	cc_status_bar_reuse();
	/*
	 * Everything the Metal driver says, it says with printf, and SpringBoard's standard output
	 * goes nowhere -- so inside this process every refusal our driver prints has been invisible.
	 * That is not a small blindness: the boot of 22 October showed SpringBoard dying in Siri's
	 * orb with MTLCreateSystemDefaultDevice() answering HakiosMetalDevice, which means our
	 * device was there and refused something, and the sentence naming what was written to a
	 * file descriptor that is closed. Pointing stdout at stderr, which IS the console here, is
	 * the whole fix and it costs nothing: the driver keeps its printf, and we get to read it.
	 */
	if (dup2(say_fd, 1) < 0) {
		say("hakios: stdout could not be pointed at the console; the driver's own lines stay lost\n");
	}
	/*
	 * And unbuffered, which is the half of this that is easy to leave out and would waste the
	 * boot it is meant to serve: stdio chose its buffering when stdout was still going nowhere,
	 * so it is fully buffered, and the process we are trying to hear from ABORTS -- the buffer
	 * would go with it, holding exactly the sentence we wanted.
	 */
	setvbuf(stdout, NULL, _IONBF, 0);
	slide = (uintptr_t)_dyld_get_shared_cache_range(&length) - CACHE_BASE;
	coremotion_orientation_fix(slide, say);
	activation = replace_method("SBLockdownManager", "_setupActivationState", 0x1c4bc8dfcUL, (IMP)setup_activation_state,
	    NULL);
	_dyld_register_func_for_add_image(image_added);         /* Siri's orb, whose framework comes late */
	/* boot-arg setup=1: the setup assistant ("Hello") as on an iPhone, when the purplebuddy state says it is not done
	 * (a new data volume: the small image carries no such state, root26-darwin.sh SETUP=1). Metal draws it, and
	 * activation is answered above and by mobileactivationd (libhakios-mad). Without it: refused, as before. */
	{
		char args[1024] = { 0 };
		size_t size = sizeof(args) - 1;

		setup_wanted = sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && strstr(args, "setup=1") != NULL;
	}
	if (!setup_wanted) {
		replace_method("SBSetupManager", "_setSetupRequiredReason:", 0x1c4cdd3a4UL, (IMP)set_setup_required_reason,
		    (IMP *)&original_set_setup_required_reason);
	}
	snapshot_format = replace_method_of_kind('+', "XBApplicationSnapshotManifestImpl", "_outputFormatForSnapshot:",
	    0x1f1c91480UL, (IMP)snapshot_output_format, NULL);
	plain_vibrancy();
	clock_glass_hooks();
	replace_method("SBLockHardwareButton", "longPress:", 0x1c4f6ab44UL, (IMP)lock_long_press,
	    (IMP *)&original_lock_long_press);
	poster_switcher = replace_method("SBMainDisplayPolicyAggregator", "_allowsCapabilityPosterSwitcherWithExplanation:",
	    0x1c507e0fcUL, (IMP)poster_switcher_allowed, (IMP *)&original_poster_switcher_allowed);
	replace_method("SBAppSwitcherPageView", "_createOrDestroyWallpaperOverlayView", SB_SWITCHER_WALLPAPER_OVERLAY_IMP,
	    (IMP)switcher_wallpaper_overlay, (IMP *)&original_switcher_wallpaper_overlay);
	/*
	 * Battery hooks on UIDevice: these are the methods every app and SpringBoard itself calls, so
	 * hooking them here in the SpringBoard process covers both the status bar and any app that
	 * reads [UIDevice currentDevice].batteryLevel. The addresses are for Darwin 16.5 (20F66).
	 */
	replace_method("UIDevice", "batteryLevel", UIDeviceBatteryLevelIMP, (IMP)battery_level, (IMP *)&original_battery_level);
	replace_method("UIDevice", "batteryState", UIDeviceBatteryStateIMP, (IMP)battery_state, (IMP *)&original_battery_state);
	replace_method("_UIBatteryView", "showsPercentage", UIBatteryViewShowsPercentageIMP, (IMP)battery_view_shows_percentage,
	    (IMP *)&original_battery_view_shows_percentage);
	replace_method("_UIBatteryView", "setShowsPercentage:", UIBatteryViewSetShowsPercentageIMP, (IMP)battery_view_set_shows_percentage,
	    (IMP *)&original_battery_view_set_shows_percentage);
	replace_method("_UIBatteryView", "_shouldShowBolt", UIBatteryViewShouldShowBoltIMP, (IMP)battery_view_should_show_bolt,
	    (IMP *)&original_battery_view_should_show_bolt);
	replace_method("_UIBatteryView", "chargePercent", UIBatteryViewChargePercentIMP, (IMP)battery_view_charge_percent,
	    (IMP *)&original_battery_view_charge_percent);
	replace_method("_UIBatteryView", "setChargePercent:", UIBatteryViewSetChargePercentIMP, (IMP)battery_view_set_charge_percent,
	    (IMP *)&original_battery_view_set_charge_percent);
	replace_method("CSBatteryChargingRingView", "batteryChargingLevel", CS_BATTERY_RING_LEVEL_IMP, (IMP)ring_charging_level,
	    (IMP *)&original_ring_charging_level);
	battery_lvl = (IMP)original_battery_level;
	battery_st  = (IMP)original_battery_state;
	sb_clip_hold_install();
	say("hakios: SpringBoard: activation %s, setup assistant %s, application snapshots %s, the side button's long press %s, "
	    "battery level %s, battery state %s, poster switcher %s\n",
	    activation ? "answered here" : "NOT replaced",
	    setup_wanted ? "as on an iPhone (setup=1)" : original_set_setup_required_reason ? "refused" : "NOT replaced",
	    snapshot_format ? "as JPEG" : "NOT changed", original_lock_long_press ? "checked" : "NOT checked",
	    battery_lvl ? "from QG" : "NOT replaced", battery_st ? "from QG" : "NOT replaced",
	    poster_switcher ? "not offered" : "NOT withheld");
	say("hakios: battery UI: shows%% %s, set-shows%% %s, bolt %s, chargePercent %s, setChargePercent %s, lockscreen ring %s\n",
	    original_battery_view_shows_percentage ? "ok" : "NO",
	    original_battery_view_set_shows_percentage ? "ok" : "NO",
	    original_battery_view_should_show_bolt ? "ok" : "NO",
	    original_battery_view_charge_percent ? "ok" : "NO",
	    original_battery_view_set_charge_percent ? "ok" : "NO",
	    original_ring_charging_level ? "ok" : "NO");
	{
		char args[1024] = "";
		size_t size = sizeof(args) - 1;
		const char *delay;

		if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && (delay = strstr(args, "sb_delay=")) != NULL &&
		    (delay == args || delay[-1] == ' ')) {
			usleep((useconds_t)(atof(delay + 9) * 1e6));
		}
	}
	/*
	 * UIDevice won't call batteryLevel/batteryState unless monitoring is enabled. Flip it on once
	 * SpringBoard's run loop is running (the dispatch_after fires on the main queue, which means
	 * we are past UIApplication startup).
	 */
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 1 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
		Class uidev = objc_getClass("UIDevice");
		SEL current = sel_registerName("currentDevice");
		SEL monitoring = sel_registerName("setBatteryMonitoringEnabled:");
		id device = uidev ? ((id (*)(Class, SEL))objc_msgSend)(uidev, current) : nil;

		if (device && class_getInstanceMethod(object_getClass(device), monitoring)) {
			((void (*)(id, SEL, BOOL))objc_msgSend)(device, monitoring, YES);
		}
		watch_main_loop();
		{
			char arguments[1024] = "";
			size_t size = sizeof(arguments) - 1;

			if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0) {
				control_center_fades(arguments);
			}
		}
		say("hakios: battery: SOC=%d%% battery=%d charger=%d charging=%d\n",
	    sysctl_int("kern.hakios.battery_soc"), sysctl_int("kern.hakios.battery_present"),
	    sysctl_int("kern.hakios.battery_charger_present"), sysctl_int("kern.hakios.battery_charging"));
	});
	battery_notify_start();
	clock_watch_install();
	clock_fallback_tick(NULL);
	main_watchdog_start();
	{
		char arguments[1024] = "";
		size_t size = sizeof(arguments) - 1;

		if (!(sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && boot_arg(arguments, "sb_wallpaper=0"))) {
			int wallpaper_token;

			notify_register_dispatch("com.hakios.wallpaper.started", &wallpaper_token,
			    dispatch_get_global_queue(0, 0), ^(__unused int t) {
				if (!__atomic_exchange_n(&sb_poster_started, true, __ATOMIC_RELAXED)) {
					say("hakios: SpringBoard: CollectionsPoster started\n");
				}
			});
			dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), NULL,
			    sb_wallpaper_tick);
			say("hakios: SpringBoard: wallpaper: PosterBoard prewarm from 10 s, default wallpaper retries after the UI starts\n");
		}
	}
	notify_register_dispatch("com.hakios.unlock", &token, dispatch_get_main_queue(), ^(__unused int t) {
		unlock();
	});
	notify_register_dispatch("com.hakios.layers", &token, dispatch_get_main_queue(), ^(__unused int t) {
		layers();
	});
	notify_register_dispatch("com.hakios.switcher", &token, dispatch_get_main_queue(), ^(__unused int t) {
		switcher();
	});
	notify_register_dispatch("com.hakios.open", &token, dispatch_get_main_queue(), ^(__unused int t) {
		open_requested();
	});
	/*
	 * Belt-and-suspenders unlock. The user can always swipe up to open the home screen -- that
	 * works fine when the touch driver is doing its job. But if touch is still probing, has
	 * failed, or the panel is a FocalTech and the firmware upload is still chewing through
	 * ~114 KB of SPI (that takes a hot second during bring-up), the user ends up staring at a
	 * dark lock screen with nothing to swipe. So we just forcibly dismiss it after 10 seconds
	 * so Darwin always lands on the home screen even in the worst case. Harmless if touch is
	 * already working: the user just doesn't need to swipe themselves.
	 * With autounlock=0 among the kernel's arguments the lock screen stays until it is swiped away
	 * (to show the phone starting the way an iPhone does).
	 */
	{
		char args[1024] = "";
		size_t size = sizeof(args) - 1;
		const char *arg;

		if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && (arg = strstr(args, "autounlock=0")) != NULL &&
		    (arg == args || arg[-1] == ' ')) {
			say("hakios: the lock screen stays until it is swiped away (autounlock=0)\n");
			return;
		}
	}
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
		unlock();
	});
}
