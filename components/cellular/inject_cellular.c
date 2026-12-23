/*
 * HakiOS: the cellular signal in Darwin's status bar, from the kernel's modem state.
 *
 * CommCenter and the baseband drivers it needs (AppleBasebandPCI, AppleIPAppender) are not here: the
 * modem is the SoC's, driven by bsd/dev/board/mpss.c, and what it knows is in kern.hakios.cellular_*.
 * SpringBoard's status bar builds its signal bars and carrier name from STTelephonyStatusDomainData,
 * which STTelephonyStatusDomainDataProvider publishes from STTelephonyStateProvider. We replace the
 * provider's SIMInfo for slot 1 with one made from the sysctls and ask it to publish again every two
 * seconds; the state provider's capability queries are answered as a single active SIM.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/sysctl.h>
#include <unistd.h>

extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);

static void
say(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	int fd;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		dprintf(fd, "hakios-cellular: %s\n", buf);
		close(fd);
	}
}

static int
kint(const char *name, int fallback)
{
	int value = fallback;
	size_t size = sizeof(value);

	if (sysctlbyname(name, &value, &size, NULL, 0) != 0) return fallback;
	return value;
}

static void
kstr(const char *name, char *out, size_t size)
{
	size_t got = size;

	if (size == 0) return;
	out[0] = 0;
	if (sysctlbyname(name, out, &got, NULL, 0) != 0) out[0] = 0;
	out[size - 1] = 0;
}

static id
send0(id obj, const char *sel)
{
	return ((id (*)(id, SEL))objc_msgSend)(obj, sel_registerName(sel));
}

static id
send_id(id obj, const char *sel, id value)
{
	return ((id (*)(id, SEL, id))objc_msgSend)(obj, sel_registerName(sel), value);
}

static void
send_void_bool(id obj, const char *sel, BOOL value)
{
	((void (*)(id, SEL, BOOL))objc_msgSend)(obj, sel_registerName(sel), value);
}

static void
send_void_u64(id obj, const char *sel, unsigned long long value)
{
	((void (*)(id, SEL, unsigned long long))objc_msgSend)(obj, sel_registerName(sel), value);
}

static unsigned long long
send_u64(id obj, const char *sel)
{
	return ((unsigned long long (*)(id, SEL))objc_msgSend)(obj, sel_registerName(sel));
}

static void
send_void_id(id obj, const char *sel, id value)
{
	((void (*)(id, SEL, id))objc_msgSend)(obj, sel_registerName(sel), value);
}

static id
make_sim_info(long long slot)
{
	Class cls, string_class;
	id info, name = nil;
	char op[64];
	int up, registered, bars, data, radio;
	unsigned long long service, network;

	if (slot != 1) return nil;
	cls = objc_getClass("STMutableTelephonyStatusDomainSIMInfo");
	if (cls == NULL) return nil;
	info = send0(send0((id)cls, "alloc"), "init");
	if (info == nil) return nil;
	up = kint("kern.hakios.cellular_up", 0);
	registered = kint("kern.hakios.cellular_registered", 0);
	bars = kint("kern.hakios.cellular_bars", 0);
	data = kint("kern.hakios.cellular_data", 0);
	radio = kint("kern.hakios.cellular_radio", 8);
	kstr("kern.hakios.cellular_operator", op, sizeof(op));
	if (op[0] == 0) snprintf(op, sizeof(op), "%s", "Hakios");
	if (bars < 0) bars = 0;
	if (bars > 4) bars = 4;
	service = registered ? 1 : 0;                /* serviceState: 1 registered, 0 none */
	network = radio == 12 ? 10 : radio == 8 ? 6 : radio == 5 ? 4 : radio == 4 ? 2 : 6;   /* 6: LTE */
	string_class = objc_getClass("NSString");
	if (string_class != NULL && op[0] != 0) {
		name = ((id (*)(id, SEL, const char *))objc_msgSend)((id)string_class, sel_registerName("stringWithUTF8String:"), op);
	}
	send_void_bool(info, "setSIMPresent:", (up || registered) ? YES : NO);
	send_void_bool(info, "setBootstrap:", NO);
	send_void_bool(info, "setRegisteredWithoutCellular:", NO);
	send_void_bool(info, "setCallForwardingEnabled:", NO);
	send_void_bool(info, "setProvidingDataConnection:", (data && registered) ? YES : NO);
	send_void_bool(info, "setPreferredForDataConnections:", YES);
	send_void_u64(info, "setSignalStrengthBars:", registered ? (unsigned long long)bars : 0);
	send_void_u64(info, "setMaxSignalStrengthBars:", 4);
	send_void_u64(info, "setServiceState:", service);
	send_void_u64(info, "setCellularServiceState:", service);
	send_void_u64(info, "setDataNetworkType:", network);
	if (name != nil) {
		send_void_id(info, "setServiceDescription:", name);
		send_void_id(info, "setLabel:", name);
		send_void_id(info, "setShortLabel:", name);
	}
	(void)send0(info, "autorelease");
	return info;
}

static id
make_status_data(void)
{
	Class cls = objc_getClass("STMutableTelephonyStatusDomainData");
	id data, sim;

	if (cls == NULL) return nil;
	data = send0(send0((id)cls, "alloc"), "init");
	if (data == nil) return nil;
	sim = make_sim_info(1);
	send_void_bool(data, "setCellularRadioCapabilityEnabled:", YES);
	send_void_bool(data, "setDualSIMEnabled:", NO);
	send_void_bool(data, "setRadioModuleDead:", NO);
	send_void_bool(data, "setUsingStewieForSOS:", NO);
	send_void_bool(data, "setInactiveSOSEnabled:", NO);
	send_void_bool(data, "setUsingStewieConnection:", NO);
	send_void_bool(data, "setUsingStewieConnectionOverInternet:", NO);
	if (sim != nil) {
		send_void_id(data, "setSIMOneInfo:", sim);
		if (class_getInstanceMethod(object_getClass(data), sel_registerName("setPrimarySIMInfo:")) != NULL) {
			send_void_id(data, "setPrimarySIMInfo:", sim);
		}
		if (class_getInstanceMethod(object_getClass(data), sel_registerName("setSecondarySIMInfo:")) != NULL) {
			send_void_id(data, "setSecondarySIMInfo:", nil);
		}
	} else {
		send_void_id(data, "setSIMTwoInfo:", nil);
	}
	(void)send0(data, "autorelease");
	return data;
}

static BOOL
repl_yes(id self, SEL _cmd)
{
	(void)self;
	(void)_cmd;
	return YES;
}

static BOOL
repl_no(id self, SEL _cmd)
{
	(void)self;
	(void)_cmd;
	return NO;
}

static BOOL
repl_sim_present(id self, SEL _cmd, long long slot)
{
	(void)self;
	(void)_cmd;
	return slot == 1;
}

static void
hook_bool(Class cls, const char *name, IMP replacement, const char *who)
{
	Method method = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(name)) : NULL;

	if (method == NULL) {
		say("%s: no method %s (left alone)", who, name);
		return;
	}
	method_setImplementation(method, replacement);
}

static void provider_ready(id instance);

static id publisher;
static int updater_started;
static int last_registered = -1, last_bars = -1, last_data = -1, last_radio = -1;

static void
publish_now(id pub)
{
	int registered = kint("kern.hakios.cellular_registered", 0);
	int bars = kint("kern.hakios.cellular_bars", 0);
	int data = kint("kern.hakios.cellular_data", 0);
	int radio = kint("kern.hakios.cellular_radio", 8);
	void *pool;
	id status;

	if (pub == NULL) return;
	pool = objc_autoreleasePoolPush();
	status = make_status_data();
	if (status != nil) {
		send_void_id(pub, "setData:", status);
	} else {
		say("publishing: make_status_data returned nil");
	}
	objc_autoreleasePoolPop(pool);
	if (registered != last_registered || bars != last_bars || data != last_data || radio != last_radio) {
		char op[64];

		kstr("kern.hakios.cellular_operator", op, sizeof(op));
		say("published cellular: registered %d, bars %d, data %d, radio %d, operator \"%s\"", registered, bars, data, radio, op);
		last_registered = registered;
		last_bars = bars;
		last_data = data;
		last_radio = radio;
	}
}

static void (*orig_add_observer)(id, SEL, id);

static void
repl_add_observer(id self, SEL _cmd, id observer)
{
	Ivar ivar;
	id provider_instance;

	orig_add_observer(self, _cmd, observer);
	ivar = class_getInstanceVariable(object_getClass(self), "_telephonyDataProvider");
	if (ivar != NULL) {
		provider_instance = object_getIvar(self, ivar);
		if (provider_instance != NULL) provider_ready(provider_instance);
	}
}

static id cellular_aggregator;
static void trigger_signal_update(void *context);

static void *
updater(void *arg)
{
	(void)arg;
	for (;;) {
		id pub;

		usleep(2000000);
		pub = __atomic_load_n(&publisher, __ATOMIC_ACQUIRE);
		publish_now(pub);
		{
			static int seen_reg = -1, seen_bars = -1;
			int reg = kint("kern.hakios.cellular_registered", 0), bars = kint("kern.hakios.cellular_bars", 0);
			id aggr = __atomic_load_n(&cellular_aggregator, __ATOMIC_ACQUIRE);

			if (aggr != NULL && (reg != seen_reg || bars != seen_bars)) {
				seen_reg = reg;
				seen_bars = bars;
				dispatch_async_f(dispatch_get_main_queue(), aggr, trigger_signal_update);
			}
		}
	}
	return NULL;
}


static void
provider_ready(id instance)
{
	Ivar ivar;
	id pub;

	if (instance == NULL) return;
	if (__atomic_load_n(&publisher, __ATOMIC_RELAXED) != NULL) return;
	ivar = class_getInstanceVariable(object_getClass(instance), "_telephonyDomainPublisher");
	if (ivar == NULL) {
		say("provider has no _telephonyDomainPublisher (left alone)");
		return;
	}
	pub = object_getIvar(instance, ivar);
	if (pub == NULL) {
		say("provider's _telephonyDomainPublisher is nil");
		return;
	}
	(void)send0(pub, "retain");
	__atomic_store_n(&publisher, pub, __ATOMIC_RELEASE);
	say("status bar source attached (STTelephonyStatusDomainPublisher, pid %d)", getpid());
	publish_now(pub);
	if (__atomic_exchange_n(&updater_started, 1, __ATOMIC_ACQ_REL) == 0) {
		pthread_t thread;

		if (pthread_create(&thread, NULL, updater, NULL) == 0) {
			pthread_detach(thread);
		} else {
			say("cannot start the update thread");
		}
	}
}

static id (*orig_init_srv_state)(id, SEL, id, id);
static id (*orig_init_state)(id, SEL, id);
static id (*orig_init_srv)(id, SEL, id);
static id (*orig_init)(id, SEL);

static id
repl_init_srv_state(id self, SEL _cmd, id handle, id state_provider)
{
	id result = orig_init_srv_state(self, _cmd, handle, state_provider);

	provider_ready(result);
	return result;
}

static id
repl_init_state(id self, SEL _cmd, id state_provider)
{
	id result = orig_init_state(self, _cmd, state_provider);

	provider_ready(result);
	return result;
}

static id
repl_init_srv(id self, SEL _cmd, id handle)
{
	id result = orig_init_srv(self, _cmd, handle);

	provider_ready(result);
	return result;
}

static id
repl_init(id self, SEL _cmd)
{
	id result = orig_init(self, _cmd);

	provider_ready(result);
	return result;
}

static void
hook_init(Class cls, const char *name, IMP replacement, IMP *original)
{
	Method method = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(name)) : NULL;

	if (method == NULL) {
		say("no initializer %s (left alone)", name);
		return;
	}
	*original = method_getImplementation(method);
	method_setImplementation(method, replacement);
}


/* ---- status bar cellular items, as userland/userland/src/inject_sb.c does it ---- */

struct block_layout {
	void *isa;
	int flags, reserved;
	void (*invoke)(void *, ...);
};
#define BLOCK_CALL(block, type, ...) ((type)((struct block_layout *)(block))->invoke)((block), __VA_ARGS__)

static void (*original_update_signal_item)(id self, SEL sel, long item, void *data, id sim, void *getter, void *setter);
static int cellular_last_bars = -2;

static void
update_signal_item(id self, SEL sel, long item, void *data, id sim, void *getter, void *setter)
{
	int up = kint("kern.hakios.cellular_up", 0), registered = kint("kern.hakios.cellular_registered", 0);
	int bars = kint("kern.hakios.cellular_bars", 0), dbm = kint("kern.hakios.cellular_dbm", 0);
	int shown;

	__atomic_store_n(&cellular_aggregator, self, __ATOMIC_RELEASE);
	if (original_update_signal_item) {
		original_update_signal_item(self, sel, item, data, sim, getter, setter);
	}
	if (bars <= 0 && dbm < 0) {
		shown = dbm >= -95 ? 4 : dbm >= -105 ? 3 : dbm >= -115 ? 2 : 1;
	} else {
		shown = bars;
	}
	if (shown <= 0 && (up > 0 || registered > 0)) {
		shown = 1;
	}
	if (shown > 5) {
		shown = 5;
	}
	if (item == 4 && (up > 0 || registered > 0) && shown > 0 && setter != NULL && data != NULL) {
		BLOCK_CALL(setter, void (*)(void *, int), shown);
		((void (*)(id, SEL, long, BOOL))objc_msgSend)(self, sel_registerName("_setItem:enabled:"), item, YES);
		if (shown != cellular_last_bars) {
			say("cellular: %d bars shown (item %ld; kernel bars %d, %d dBm, registered %d)", shown, item, bars, dbm, registered);
		}
	}
	cellular_last_bars = shown;
}

static void (*original_update_service_item)(id self, SEL sel, long item, void *data, id sim, id other, void *g1, void *s1, void *g2, void *s2,
    void *g3, void *s3, void *g4, void *s4);

static void
update_service_item(id self, SEL sel, long item, void *data, id sim, id other, void *g1, void *s1, void *g2, void *s2, void *g3, void *s3,
    void *g4, void *s4)
{
	static int said;
	static char shown[64];
	char name[64] = "";
	int registered = kint("kern.hakios.cellular_registered", 0);

	__atomic_store_n(&cellular_aggregator, self, __ATOMIC_RELEASE);
	/* (not the original: iOS 27's method may have more trailing block arguments; set what we need) */
	if (said++ < 2) {
		say("cellular: service hook item %ld data %p sim %p setter %p", item, data, sim, s1);
	}
	kstr("kern.hakios.cellular_operator", name, sizeof(name));
	if (item == 6 && registered > 0 && name[0] != 0 && s1 != NULL && data != NULL) {
		CFStringRef string = CFStringCreateWithCString(NULL, name, kCFStringEncodingUTF8);

		if (string != NULL) {
			BLOCK_CALL(s1, void (*)(void *, CFStringRef), string);
			((void (*)(id, SEL, long, BOOL))objc_msgSend)(self, sel_registerName("_setItem:enabled:"), item, YES);
			if (strcmp(shown, name) != 0) {
				snprintf(shown, sizeof(shown), "%s", name);
				say("cellular: service \"%s\" shown (item %ld)", name, item);
			}
			CFRelease(string);
		}
	}
}

static void (*original_set_signal_mode)(id self, SEL sel, long mode);
static const long cellular_active_mode = 2;

static void
set_signal_mode(id self, SEL sel, long mode)
{
	const char *name = object_getClassName(self);
	bool cellular = name != NULL && strstr(name, "Cellular") != NULL;

	if (cellular && kint("kern.hakios.cellular_registered", 0) > 0) {
		mode = cellular_active_mode;
	}
	original_set_signal_mode(self, sel, mode);
}

static void
signal_view_hook(void)
{
	static const char *const classes[] = { "_UIStatusBarCellularSignalView", "_UIStatusBarSignalView" };

	for (unsigned c = 0; c < sizeof(classes) / sizeof(classes[0]); c++) {
		Class cls = objc_getClass(classes[c]);
		Method method = cls ? class_getInstanceMethod(cls, sel_registerName("setSignalMode:")) : NULL;

		if (method == NULL) {
			continue;
		}
		original_set_signal_mode = (void (*)(id, SEL, long))method_getImplementation(method);
		method_setImplementation(method, (IMP)set_signal_mode);
		say("cellular: -[%s setSignalMode:] replaced (%s)", classes[c], method_getTypeEncoding(method));
		return;
	}
	say("cellular: no signal view setSignalMode: found");
}

static void
trigger_signal_update(void *context)
{
	id aggr = context;

	if (aggr != NULL) {
		((void (*)(id, SEL))objc_msgSend)(aggr, sel_registerName("_updateSignalStrengthItem"));
		if (class_getInstanceMethod(object_getClass(aggr), sel_registerName("_updateServiceItem")) != NULL) {
			((void (*)(id, SEL))objc_msgSend)(aggr, sel_registerName("_updateServiceItem"));
		}
	}
}

static void
cellular_hook(void)
{
	Class cls = objc_getClass("SBStatusBarStateAggregator");
	const char *signal_selector = "_updateSignalStrengthItem:withData:SIMInfo:barsGetter:barsSetter:";
	Method method;

	if (cls == NULL) {
		(void)dlopen("/System/Library/PrivateFrameworks/SpringBoard.framework/SpringBoard", RTLD_NOW);
		cls = objc_getClass("SBStatusBarStateAggregator");
	}
	if (cls != NULL) {
		method = class_getInstanceMethod(cls, sel_registerName(signal_selector));
		if (method != NULL) {
			original_update_signal_item = (void (*)(id, SEL, long, void *, id, void *, void *))method_getImplementation(method);
			method_setImplementation(method, (IMP)update_signal_item);
			say("cellular: signal item updater hooked (%s)", method_getTypeEncoding(method));
		} else {
			say("cellular: no signal item updater");
		}
		{
			unsigned count = 0;
			Method *methods = class_copyMethodList(cls, &count);

			for (unsigned i = 0; methods != NULL && i < count; i++) {
				const char *name = sel_getName(method_getName(methods[i]));

				if (strncmp(name, "_updateServiceItem:withData:SIMInfo:", sizeof("_updateServiceItem:withData:SIMInfo:") - 1) == 0) {
					original_update_service_item = (void (*)(id, SEL, long, void *, id, id, void *, void *, void *, void *, void *,
					    void *, void *, void *))method_getImplementation(methods[i]);
					method_setImplementation(methods[i], (IMP)update_service_item);
					say("cellular: service item updater hooked: %s (%s)", name, method_getTypeEncoding(methods[i]));
					break;
				}
			}
			free(methods);
		}
	} else {
		say("cellular: no SBStatusBarStateAggregator");
	}
	signal_view_hook();
}

__attribute__((constructor))
static void
cellular_init(void)
{
	Class provider_class = objc_getClass("STTelephonyStatusDomainDataProvider");
	Class state_class = objc_getClass("STTelephonyStateProvider");

	if (provider_class == NULL) {
		(void)dlopen("/System/Library/PrivateFrameworks/SystemStatusServer.framework/SystemStatusServer", RTLD_NOW);
		provider_class = objc_getClass("STTelephonyStatusDomainDataProvider");
		state_class = objc_getClass("STTelephonyStateProvider");
	}
	if (provider_class == NULL) {
		say("STTelephonyStatusDomainDataProvider is not in this process");
		return;
	}
	if (objc_getClass("STMutableTelephonyStatusDomainSIMInfo") == NULL) {
		(void)dlopen("/System/Library/PrivateFrameworks/SystemStatus.framework/SystemStatus", RTLD_NOW);
	}
	hook_init(provider_class, "initWithServerHandle:stateProvider:", (IMP)repl_init_srv_state, (IMP *)&orig_init_srv_state);
	hook_init(provider_class, "initWithStateProvider:", (IMP)repl_init_state, (IMP *)&orig_init_state);
	hook_init(provider_class, "initWithServerHandle:", (IMP)repl_init_srv, (IMP *)&orig_init_srv);
	hook_init(provider_class, "init", (IMP)repl_init, (IMP *)&orig_init);
	if (state_class != NULL) {
		hook_bool(state_class, "hasCellularTelephony", (IMP)repl_yes, "state");
		hook_bool(state_class, "isCellularRadioCapabilityActive", (IMP)repl_yes, "state");
		hook_bool(state_class, "isDualSIMEnabled", (IMP)repl_no, "state");
		hook_bool(state_class, "isRadioModuleDead", (IMP)repl_no, "state");
		hook_bool(state_class, "needsUserIdentificationModule", (IMP)repl_no, "state");
		hook_bool(state_class, "isUsingStewieForSOS", (IMP)repl_no, "state");
		hook_bool(state_class, "isInactiveSOSEnabled", (IMP)repl_no, "state");
		hook_bool(state_class, "isUsingStewieConnection", (IMP)repl_no, "state");
		hook_bool(state_class, "isUsingStewieConnectionOverInternet", (IMP)repl_no, "state");
		hook_bool(state_class, "isSIMPresentForSlot:", (IMP)repl_sim_present, "state");
	} else {
		say("STTelephonyStateProvider is not in this process");
	}
	{
		Class agg_class = objc_getClass("SBStatusBarStateAggregator");
		Method method;

		if (agg_class == NULL) {
			(void)dlopen("/System/Library/PrivateFrameworks/SpringBoard.framework/SpringBoard", RTLD_NOW);
			agg_class = objc_getClass("SBStatusBarStateAggregator");
		}
		method = agg_class != NULL ? class_getInstanceMethod(agg_class, sel_registerName("addPostingObserver:")) : NULL;
		if (method != NULL) {
			orig_add_observer = (void *)method_getImplementation(method);
			method_setImplementation(method, (IMP)repl_add_observer);
		} else {
			say("SBStatusBarStateAggregator addPostingObserver: is not here (left alone)");
		}
	}
	{
		Class manager_class = objc_getClass("SBTelephonyManager");

		if (manager_class == NULL) {
			(void)dlopen("/System/Library/PrivateFrameworks/SpringBoard.framework/SpringBoard", RTLD_NOW);
			manager_class = objc_getClass("SBTelephonyManager");
		}
		if (manager_class != NULL) {
			hook_bool(manager_class, "hasCellularTelephony", (IMP)repl_yes, "telephony");
			hook_bool(manager_class, "hasCellularData", (IMP)repl_yes, "telephony");
			hook_bool(manager_class, "containsCellularRadio", (IMP)repl_yes, "telephony");
			hook_bool(manager_class, "isCellDataSwitchingEnabled", (IMP)repl_yes, "telephony");
		}
	}
	cellular_hook();
	say("hooks installed (%s, %s)", provider_class ? "provider" : "no-provider", state_class ? "state" : "no-state");
}
