/* Part of the loader (included by loader.c, not compiled alone): a fault of the loader into the log instead of onto the screen. */
/* ------------------------------------------------------------------------ */
/* UEFI exception hook: put the fault into the log instead of on the screen  */

extern char __ImageBase;

/* a 16x16 white square above the marker row: proves the exception hook ran even without visible text */
static void
exception_marker(void)
{
	volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)(0x9c000000UL + 2140UL * 4320UL);
	for (int y = 0; y < 16; y++) {
		for (int x = 0; x < 16; x++) {
			p[y * 1080 + x] = 0xffffffffu;
		}
	}
	clean_dcache((uint64_t)(uintptr_t)p, (uint64_t)(uintptr_t)p + 16ULL * 4320ULL);
}

static void reboot_with_reason(uint32_t reason);
static volatile int exc_in_progress;

static void
exception_dump_words(const char *tag, uint64_t addr)
{
	uint64_t base = addr & ~0x3fULL;

	print("%s @%x:", tag, base);
	for (int i = 0; i < 16; i++) {
		if (i != 0 && (i & 7) == 0) {
			print("\n  ");
		}
		print(" %08x", ((const uint32_t *)(uintptr_t)base)[i]);
	}
	print("\n");
}

static void EFIAPI
exception_handler(int64_t type, uint64_t *ctx)
{
	if (exc_in_progress) {
		/* Fault inside the handler itself: no print/flush/BS, go straight to hardware reset. */
		if (PLAT != NULL && PLAT->restart_reason != 0) {
			*(volatile uint32_t *)(uintptr_t)PLAT->restart_reason = 0x77665500u;
			__asm__ volatile ("dsb sy" ::: "memory");
		}
		wdt_set_ms(1000);
		(void)scm_raw(0x42000902ULL, 1, 0);
		for (;;) {
			__asm__ volatile ("wfi");
		}
	}
	exc_in_progress = 1;
	exception_marker();
	print("\nUEFI EXCEPTION type=%d elr=%x esr=%x far=%x lr=%x sp=%x spsr=%x\n", (uint64_t)type, ctx[EXC_CTX_ELR],
	    ctx[EXC_CTX_ESR], ctx[EXC_CTX_FAR], ctx[EXC_CTX_LR], ctx[EXC_CTX_SP], ctx[EXC_CTX_SPSR]);
	print("loader image base %x (elr offset %x)\n", (uint64_t)(uintptr_t)&__ImageBase,
	    ctx[EXC_CTX_ELR] - (uint64_t)(uintptr_t)&__ImageBase);
	print("x0=%x x1=%x x2=%x x3=%x x4=%x x5=%x x6=%x x7=%x\n",
	    ctx[0], ctx[1], ctx[2], ctx[3], ctx[4], ctx[5], ctx[6], ctx[7]);
	print("x8=%x x9=%x x10=%x x11=%x x12=%x x13=%x x14=%x x15=%x\n",
	    ctx[8], ctx[9], ctx[10], ctx[11], ctx[12], ctx[13], ctx[14], ctx[15]);
	print("x16=%x x17=%x x18=%x x19=%x x20=%x x21=%x x22=%x x23=%x\n",
	    ctx[16], ctx[17], ctx[18], ctx[19], ctx[20], ctx[21], ctx[22], ctx[23]);
	print("x24=%x x25=%x x26=%x x27=%x x28=%x x29=%x x30=%x\n",
	    ctx[24], ctx[25], ctx[26], ctx[27], ctx[28], ctx[29], ctx[30]);
	exception_dump_words("elr", ctx[EXC_CTX_ELR]);
	exception_dump_words("lr", ctx[EXC_CTX_LR]);
	flush_log();
	if (running_live == NULL) {
		/* Loader alone faulted (charger screen, fastboot loop, bring-up): land in live ABL fastboot. */
		print("exception: kernel not running; rebooting to bootloader fastboot (reason 2)\n");
		flush_log();
		reboot_with_reason(2);
	}
	for (;;) {
		host_last_cmd = READ_SYSREG(CNTVCT_EL0);
		wdt_armed = 1;
		wdt_pet();
		delay_us(100000);
	}
}

static void
install_exception_hook(void)
{
	static const efi_guid cpu_guid = EFI_CPU_ARCH_GUID;
	efi_cpu_arch *cpu;

	if (EFI_ERROR(BS->locate_protocol(&cpu_guid, NULL, (void **)&cpu))) {
		return;
	}
	for (int64_t type = 0; type <= 3; type += 3) { /* synchronous, SError */
		cpu->register_interrupt_handler(cpu, type, NULL);
		efi_status s = cpu->register_interrupt_handler(cpu, type, exception_handler);
		if (EFI_ERROR(s)) {
			print("exception hook %d: status %x\n", (uint64_t)type, s);
		}
	}
}
