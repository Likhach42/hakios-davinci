/* Part of the loader (included by loader.c, not compiled alone): the hypervisor's watchdog. */
/* ------------------------------------------------------------------------ */
/* Hypervisor watchdog (Qualcomm "Haven" virtual watchdog, SMC interface as  */
/* used by Linux drivers/virt/haven/hh_virt_wdt.c). Armed for the whole stay */
/* in the loader and the kernel: any hang ends in a reset without a human.   */

#define VIRT_WDT_CONTROL   0x86000005u
#define VIRT_WDT_STATUS    0x86000006u
#define VIRT_WDT_PET       0x86000007u
#define VIRT_WDT_SET_TIME  0x86000008u
#define WDT_BITE_MS        30000u

static const struct platform *PLAT;
static int wdt_armed;

static uint64_t smc_x3;             /* the fourth argument register, for the one call that has one */

static uint64_t
smc_call(uint64_t id, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2)
{
	register uint64_t x0 __asm__("x0") = id;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = smc_x3;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	if (r1 != NULL) {
		*r1 = x1;
	}
	if (r2 != NULL) {
		*r2 = x2;
	}
	return x0;
}

static void
wdt_pet(void)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);

	if (wdt_armed && READ_SYSREG(CNTVCT_EL0) - host_last_cmd < HOST_SILENCE_SECONDS * freq) {
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

/* Change the time to the bite, and start counting again. The hypervisor takes 16 bits of milliseconds. */
static void
wdt_set_ms(uint64_t ms)
{
	if (ms > 65000) {
		ms = 65000;
	}
	if (wdt_armed) {
		smc_call(VIRT_WDT_SET_TIME, ms, ms, NULL, NULL);
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

#define APSS_WDT_BASE 0x17c10000UL
#define APSS_WDT_RST  0x04
#define APSS_WDT_EN   0x08

static void
apss_wdt_pet(void)
{
	volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)APSS_WDT_BASE;
	w[APSS_WDT_RST / 4] = 1;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
scm_raw(uint64_t id, uint64_t arginfo, uint64_t arg0)
{
	register uint64_t x0 __asm__("x0") = id;
	register uint64_t x1 __asm__("x1") = arginfo;
	register uint64_t x2 __asm__("x2") = arg0;
	register uint64_t x3 __asm__("x3") = 0;
	register uint64_t x4 __asm__("x4") = 0;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;

	for (int i = 0; i < 100; i++) {
		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6)
		    : : "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 != 1) { /* SCM_INTERRUPTED means retry */
			break;
		}
	}
	return x0;
}

static void EFIAPI
apss_wdt_timer_notify(void *event, void *ctx)
{
	(void)event; (void)ctx;
	apss_wdt_pet();
}

/* Runs with the MMU and caches off on another core: keep writing WDT0_RST=1 every ~100 ms. */
static void __attribute__((naked, aligned(64)))
wdt_pet_core(void)
{
	__asm__ volatile (
		"movz x1, #0x17c1, lsl #16\n"   /* 0x17c10000 */
		"1:\n"
		"mov w2, #1\n"
		"str w2, [x1, #4]\n"            /* WDT0_RST */
		"movz x3, #0x1000\n"
		"3:\n"
		"movz x4, #0xffff\n"
		"2:\n"
		"subs x4, x4, #1\n"
		"b.ne 2b\n"
		"subs x3, x3, #1\n"
		"b.ne 3b\n"
		"b 1b\n");
}

static void
wdt_start_keepalive(void)
{
	static const uint64_t mpids[] = { 0x100, 0x200, 0x300, 0x400, 0x500, 0x600, 0x700 };

	if (PLAT == &platform_qemu_virt) {
		return;
	}
	clean_dcache((uint64_t)(uintptr_t)&wdt_pet_core, (uint64_t)(uintptr_t)&wdt_pet_core + 0x100);
	__asm__ volatile ("dsb sy\nisb" ::: "memory");
	for (unsigned i = 0; i < sizeof(mpids) / sizeof(mpids[0]); i++) {
		int64_t st = psci_call(PSCI_CPU_ON, mpids[i], (uint64_t)(uintptr_t)&wdt_pet_core, 0);
		print("wdt: keepalive core %x status %d\n", mpids[i], st);
		if (st == 0) {
			return;
		}
	}
}

static void
wdt_start_timer(void)
{
	typedef efi_status (EFIAPI *create_event_fn)(uint32_t type, uint64_t tpl, void (EFIAPI *notify)(void *, void *), void *ctx, void **event);
	typedef efi_status (EFIAPI *set_timer_fn)(void *event, int type, uint64_t trigger);
	void *ev = NULL;

	if (BS->create_event == NULL || BS->set_timer == NULL) {
		return;
	}
	efi_status s = ((create_event_fn)BS->create_event)(0x80000200u /* EVT_TIMER | EVT_NOTIFY_SIGNAL */, 16 /* TPL_NOTIFY */,
	    apss_wdt_timer_notify, NULL, &ev);
	if (EFI_ERROR(s) || ev == NULL) {
		print("wdt: create_event=%x ev=%x\n", (uint64_t)s, (uint64_t)(uintptr_t)ev);
		return;
	}
	s = ((set_timer_fn)BS->set_timer)(ev, 1 /* TimerPeriodic */, 20000000ULL /* 2 s in 100 ns units */);
	print("wdt: timer set=%x\n", (uint64_t)s);
}

static void
wdt_arm(void)
{
	/* Debugging: leave the hypervisor watchdog alone and stop what ABL left running: the virtual watchdog
	 * (control 2, where there is one) and the APSS/KPSS hardware watchdog at 0x17c10000 (secure disable
	 * call, then WDT0_EN = 0; the periodic timer event below also pets it while we are in the firmware). */
	if (PLAT != &platform_qemu_virt) {
		uint64_t vs = smc_call(VIRT_WDT_CONTROL, 2, 0, NULL, NULL);
		uint64_t sr64 = scm_raw(0x42000107ULL /* SCM_SIP_FNID(SCM_SVC_BOOT=1, SCM_SVC_SEC_WDOG_DIS=7) | SMC64 */, 1, 1);
		uint64_t sr32 = scm_raw(0x02000107ULL, 1, 1);
		volatile uint32_t *wdt = (volatile uint32_t *)(uintptr_t)APSS_WDT_BASE;
		uint32_t pre = wdt[APSS_WDT_EN / 4];
		uint32_t sts = wdt[0x0c / 4], bark = wdt[0x10 / 4], bite = wdt[0x14 / 4];
		wdt[APSS_WDT_EN / 4] = 0;
		__asm__ volatile ("dsb sy" ::: "memory");
		uint32_t en = wdt[APSS_WDT_EN / 4];
		print("wdt: virt=%x scm64=%x scm32=%x pre=%x bark=%x bite=%x sts=%x en=%x\n", vs, sr64, sr32, (uint64_t)pre, (uint64_t)bark, (uint64_t)bite, (uint64_t)sts, (uint64_t)en);
	}
	wdt_armed = 0;
	host_last_cmd = READ_SYSREG(CNTVCT_EL0);
}

static uint64_t hold_reset_seconds;
static int skip_map_clean;

static void
hold_parse(const char *cmdline)
{
	hold_reset_seconds = 0;
	skip_map_clean = 0;
	for (const char *c = cmdline; *c; c++) {
		if ((c == cmdline || c[-1] == ' ') && c[0] == 'n' && c[1] == 'o' && c[2] == 'm' && c[3] == 'a' && c[4] == 'p' &&
		    c[5] == 'c' && c[6] == 'l' && c[7] == 'e' && c[8] == 'a' && c[9] == 'n' && c[10] == '=' && c[11] == '1') {
			skip_map_clean = 1;
		}
		if ((c == cmdline || c[-1] == ' ') && c[0] == 'h' && c[1] == 'o' && c[2] == 'l' && c[3] == 'd' &&
		    c[4] == '_' && c[5] == 'r' && c[6] == 'e' && c[7] == 's' && c[8] == 'e' && c[9] == 't' && c[10] == '=') {
			uint64_t n = 0;
			for (c += 11; *c >= '0' && *c <= '9'; c++) {
				n = n * 10 + (uint64_t)(*c - '0');
			}
			hold_reset_seconds = n;
			break;
		}
	}
}

static void __attribute__((noreturn))
hold_forever(void)
{
	uint64_t start = READ_SYSREG(CNTVCT_EL0);
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);

	print("\nhold: holding (reset after %d s)\n", hold_reset_seconds);
	flush_log();
	for (;;) {
		host_last_cmd = READ_SYSREG(CNTVCT_EL0);
		wdt_pet();
		if (hold_reset_seconds != 0 && READ_SYSREG(CNTVCT_EL0) - start >= hold_reset_seconds * freq) {
			print("hold: %d s elapsed, resetting\n", hold_reset_seconds);
			flush_log();
			reboot();
		}
		delay_us(100000);
	}
}
