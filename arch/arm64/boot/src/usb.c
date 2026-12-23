/* Part of the loader (included by loader.c, not compiled alone): the USB command channel: a small server of the fastboot protocol. */
/* ------------------------------------------------------------------------ */
/* USB command channel: a small fastboot-protocol server.                    */
/*                                                                          */
/* Host side (stock `fastboot` tool):                                        */
/*   fastboot stage payload.bin    download a new "XNUP" payload            */
/*   fastboot oem run [N]          run its kernel (optionally stop at N)    */
/*   fastboot getvar result        blocks until the kernel is back          */
/*   fastboot get_staged log.txt   fetch loader + kernel log                */
/*   fastboot oem screenshot       stage a BMP file (get_staged shot.bmp)   */
/*   fastboot oem hang             stop petting the watchdog (test)         */
/*   fastboot reboot               cold reset                               */

#define USB_EP_OUT   0x01
#define USB_EP_IN    0x81
#define USB_CHUNK    (1024 * 1024)

static usb_device_protocol *USB;
static int download_to_ramdisk;     /* set by "oem ramdisk" for the one download that follows */
static int download_ramdisk_append; /* ... "oem ramdisk append": after what is there (an image over 4 GB, in pieces) */
static uint8_t *usb_rx_buf, *usb_tx_buf;
static int usb_connected;
static int usb_rx_queued;       /* usb_poll_command() has left the receive for the next command with the controller */
static usb_device_descriptor_set usb_desc_set;
static int usb_need_restart;
static uint64_t usb_last_restart_ms;
static int usb_ok_since_restart = 1;
static int usb_gadget_service_restart(void);

static const uint8_t usb_dev_desc[18] = { 18, 1, 0x10, 0x02, 0, 0, 0, 64, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_ss_dev_desc[18] = { 18, 1, 0x00, 0x03, 0, 0, 0, 9, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_cfg_desc[32] = {
	9, 2, 32, 0, 1, 1, 0, 0x80, 0x50,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,   /* fastboot interface */
	7, 5, USB_EP_IN, 2, 0x00, 0x02, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x02, 0,
};
static const uint8_t usb_ss_cfg_desc[44] = {
	9, 2, 44, 0, 1, 1, 0, 0x80, 0x10,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,
	7, 5, USB_EP_IN, 2, 0x00, 0x04, 0,   6, 0x30, 4, 0, 0, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x04, 0,  6, 0x30, 4, 0, 0, 0,
};
static const uint8_t usb_qualifier[10] = { 10, 6, 0x00, 0x02, 0xff, 0xff, 0xff, 64, 1, 0 };
static const uint8_t usb_bos[42] = {
	5, 0x0f, 42, 0, 3,
	7, 0x10, 0x02, 0x06, 0, 0, 0,
	10, 0x10, 0x03, 0x00, 0x0e, 0x00, 0x01, 0x07, 0x65, 0x00,
	20, 0x10, 0x0a, 0x00, 0x01, 0, 0, 0, 0x00, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0x00, 0xb0, 0x40, 0x0a, 0x00,
};
static const uint8_t usb_str0[4] = { 4, 3, 0x09, 0x04 };
static const uint8_t usb_str_mfr[8] = { 8, 3, 'X', 0, 'N', 0, 'U', 0 };
static const uint8_t usb_str_prod[20] = { 20, 3, 'x', 0, 'n', 0, 'u', 0, 'l', 0, 'o', 0, 'a', 0, 'd', 0, 'e', 0, 'r', 0 };
static const uint8_t usb_str_serial[20] = { 20, 3, 'x', 0, 'n', 0, 'u', 0, 'l', 0, 'o', 0, 'a', 0, 'd', 0, 'e', 0, 'r', 0 };
static const uint8_t usb_str_iface[18] = { 18, 3, 'f', 0, 'a', 0, 's', 0, 't', 0, 'b', 0, 'o', 0, 'o', 0, 't', 0 };

static void EFIAPI
usb_dummy_notify(void *event, void *ctx)
{
}

/* ABL's fastboot leaves the DWC3 in device mode with its event buffer; halt it and take the buffer away,
 * as OpenDuet does, so the firmware's USB driver starts from a clean controller. */
static void
usb_stop_abl_dwc3(void)
{
	volatile uint32_t *r = (volatile uint32_t *)(uintptr_t)0x0a600000UL;
	uint32_t id = r[0xc120 / 4];
	uint32_t gctl = r[0xc110 / 4];
	uint32_t halted = 0;
	if ((id >> 16) != 0x5533 && (id >> 16) != 0x3331 && (id >> 16) != 0x3332) {
		print("usb: dwc3? id=%x\n", (uint64_t)id);
		return;
	}
	if (((gctl >> 12) & 3) == 2) {
		r[0xc704 / 4] &= ~(1u << 31);
		uint64_t freq = READ_SYSREG(CNTFRQ_EL0), from = READ_SYSREG(CNTVCT_EL0);
		while (!(r[0xc70c / 4] & (1u << 22)) && READ_SYSREG(CNTVCT_EL0) - from < freq / 10) {
		}
		halted = (r[0xc70c / 4] >> 22) & 1;
	}
	print("usb: dwc3 gevnt=%x/%x siz=%x cnt=%x\n", (uint64_t)r[0xc400 / 4],
	    (uint64_t)r[0xc404 / 4], (uint64_t)r[0xc408 / 4], (uint64_t)r[0xc40c / 4]);
	__asm__ volatile ("dsb sy" ::: "memory");
	print("usb: dwc3 id=%x gctl=%x halted=%d\n", (uint64_t)id, (uint64_t)gctl, (uint64_t)halted);
}

static void
smmu_dump_cb(volatile uint32_t *g, uintptr_t base, uint32_t pgshift, uint32_t numpage,
    uint32_t cb, const char *tag)
{
	(void)g;
	if (cb >= 0x80) {
		return;
	}
	volatile uint32_t *gr1 = (volatile uint32_t *)(base + (1UL << pgshift));
	volatile uint32_t *c = (volatile uint32_t *)(base + ((uintptr_t)(numpage + cb) << pgshift));
	print("smmu %s cb=%x cbar=%x sctlr=%x ttbr0=%x/%x tcr=%x fsr=%x far=%x/%x fsy=%x\n",
	    tag, (uint64_t)cb, (uint64_t)gr1[cb], (uint64_t)c[0],
	    (uint64_t)c[0x20 / 4], (uint64_t)c[0x24 / 4], (uint64_t)c[0x30 / 4],
	    (uint64_t)c[0x58 / 4], (uint64_t)c[0x60 / 4], (uint64_t)c[0x64 / 4],
	    (uint64_t)c[0x68 / 4]);
}

static void
smmu_usb_bypass(void)
{
	volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)0x15000000UL;
	uintptr_t base = 0x15000000UL;
	uint32_t cr0 = g[0], id0 = g[0x20 / 4], id1 = g[0x24 / 4];
	uint32_t pgshift = (id1 & 0x80000000u) ? 16 : 12;
	uint32_t numpage = 1u << (((id1 >> 28) & 7) + 1);
	int matches[8], nm = 0;
	int freei = -1;

	print("smmu cr0=%x id0=%x id1=%x gfsr=%x\n", (uint64_t)cr0, (uint64_t)id0, (uint64_t)id1,
	    (uint64_t)g[0x48 / 4]);
	int shown = 0;
	for (int i = 0; i < 128; i++) {
		uint32_t m = g[0x800 / 4 + i];
		if (!(m & 0x80000000u)) {
			if (freei < 0)
				freei = i;
			continue;
		}
		uint32_t id = m & 0xffffu, mask = (m >> 16) & 0x7fffu;
		uint32_t sc = g[0xc00 / 4 + i];
		if (shown < 12) {
			print("smmu smr %x=%x s2=%x\n", (uint64_t)i, (uint64_t)m, (uint64_t)sc);
			shown++;
		}
		if (((0x540u ^ id) & ~mask) == 0) {
			if (nm < 8)
				matches[nm++] = i;
			print("smmu hit %x smr=%x s2=%x cb=%x\n", (uint64_t)i, (uint64_t)m,
			    (uint64_t)sc, (uint64_t)(sc & 0xffu));
		}
	}
	for (int j = 0; j < nm; j++) {
		uint32_t cb = g[0xc00 / 4 + matches[j]] & 0xffu;
		smmu_dump_cb(g, base, pgshift, numpage, cb, "hit");
	}
	/* Always show the bank firmware pointed SID 0x540 at (CB1) and the bank
	 * HALIOMMU/HAL is suspected to have set up (CB5). */
	smmu_dump_cb(g, base, pgshift, numpage, 1, "ref");
	smmu_dump_cb(g, base, pgshift, numpage, 5, "ref");

	int tgt = nm > 0 ? matches[0] : freei;
	if (tgt < 0) {
		print("smmu no free smr\n");
		return;
	}
	/* Probe whether the firmware quirk is present: a raw BYPASS write may be
	 * stored as TRANS/FAULT.  If accepted, use true BYPASS; otherwise point
	 * the stream at CB1 with S1 disabled (Linux's qcom bypass quirk recipe). */
	g[0xc00 / 4 + tgt] = 0x100ffu; /* TYPE=BYPASS, CBNDX=0xff */
	__asm__ volatile ("dsb sy" ::: "memory");
	uint32_t rb = g[0xc00 / 4 + tgt];
	int bypass_ok = ((rb >> 16) & 3u) == 1u;
	print("smmu s2cr probe wr=100ff rb=%x type=%x\n", (uint64_t)rb, (uint64_t)((rb >> 16) & 3u));
	if (!bypass_ok) {
		volatile uint32_t *gr1 = (volatile uint32_t *)(base + (1UL << pgshift));
		volatile uint32_t *cb1 = (volatile uint32_t *)(base + ((uintptr_t)(numpage + 1) << pgshift));
		uint32_t old_cbar = gr1[1], old_sctlr = cb1[0];
		gr1[1] = 0x1f000u; /* S1_TRANS_S2_BYPASS + WB memattr (as firmware had) */
		cb1[0] = 0;        /* S1 disabled */
		__asm__ volatile ("dsb sy\nisb" ::: "memory");
		print("smmu quirk cb1 cbar %x->%x sctlr %x->%x\n", (uint64_t)old_cbar,
		    (uint64_t)gr1[1], (uint64_t)old_sctlr, (uint64_t)cb1[0]);
	}
	/* Keep exactly one matching SMR and route it to bypass (or CB1). */
	for (int j = 0; j < nm; j++) {
		int mi = matches[j];
		if (mi == tgt) {
			continue;
		}
		g[0x800 / 4 + mi] = 0;
		g[0xc00 / 4 + mi] = 0;
		__asm__ volatile ("dsb sy" ::: "memory");
		print("smmu cleared smr%x=%x s2=%x\n", (uint64_t)mi, (uint64_t)g[0x800 / 4 + mi],
		    (uint64_t)g[0xc00 / 4 + mi]);
	}
	g[0x800 / 4 + tgt] = 0x80000540u;
	g[0xc00 / 4 + tgt] = bypass_ok ? 0x100ffu : 1u;
	__asm__ volatile ("dsb sy\nisb" ::: "memory");
	print("smmu final smr%x=%x s2=%x bypass=%d\n", (uint64_t)tgt, (uint64_t)g[0x800 / 4 + tgt],
	    (uint64_t)g[0xc00 / 4 + tgt], (uint64_t)bypass_ok);
	smmu_dump_cb(g, base, pgshift, numpage, bypass_ok ? 1 : 1, "final");
	if (!bypass_ok) {
		smmu_dump_cb(g, base, pgshift, numpage, 5, "final5");
	}
}

static void
usb_power_tbus(void)
{
	static const uint32_t offs[] = { 0x7d030, 0x7d034, 0x7d038, 0x7d03c, 0x7d040, 0x7d044, 0x7d048 };
	volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)0x00100000UL;
	print("usb: tbu gdsc %x %x %x %x %x %x %x\n",
	    (uint64_t)g[0x7d030 / 4], (uint64_t)g[0x7d034 / 4], (uint64_t)g[0x7d038 / 4],
	    (uint64_t)g[0x7d03c / 4], (uint64_t)g[0x7d040 / 4], (uint64_t)g[0x7d044 / 4],
	    (uint64_t)g[0x7d048 / 4]);
	for (unsigned i = 0; i < sizeof(offs) / sizeof(offs[0]); i++) {
		uint32_t v = g[offs[i] / 4];
		g[offs[i] / 4] = v & ~1u; /* SW_COLLAPSE=0: vote/power on */
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	BS->stall(1000);
	print("usb: tbu gdsc2 %x %x %x %x %x %x %x\n",
	    (uint64_t)g[0x7d030 / 4], (uint64_t)g[0x7d034 / 4], (uint64_t)g[0x7d038 / 4],
	    (uint64_t)g[0x7d03c / 4], (uint64_t)g[0x7d040 / 4], (uint64_t)g[0x7d044 / 4],
	    (uint64_t)g[0x7d048 / 4]);
}

static void
usb_dump_hlos1(const char *tag)
{
	volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)0x00100000UL;
	print("usb: %s h1a=%x %x %x %x %x %x %x\n", tag,
	    (uint64_t)g[0x7d000 / 4], (uint64_t)g[0x7d004 / 4], (uint64_t)g[0x7d008 / 4],
	    (uint64_t)g[0x7d00c / 4], (uint64_t)g[0x7d010 / 4], (uint64_t)g[0x7d014 / 4],
	    (uint64_t)g[0x7d018 / 4]);
	print("usb: %s h1b=%x %x %x %x %x %x %x\n", tag,
	    (uint64_t)g[0x7d01c / 4], (uint64_t)g[0x7d020 / 4], (uint64_t)g[0x7d024 / 4],
	    (uint64_t)g[0x7d028 / 4], (uint64_t)g[0x7d02c / 4], (uint64_t)g[0x7d038 / 4],
	    (uint64_t)g[0x7d048 / 4]);
}

/* The SMMU TBUs and TCU have both power domains (7d030..7d048) and NoC clock
 * votes (7d000..7d028) in the HLOS1 vote block.  UEFI leaves the clock votes
 * off, so the DWC3 master AXI transaction stalls in the TBU. */
static void
usb_vote_smmu_clocks(void)
{
	static const efi_guid clock_guid = { 0x241afae6, 0x885f, 0x4f6c, { 0xa7, 0xea, 0xc2, 0x8e, 0xab, 0x79, 0xc3, 0xe5 } };
	static const char *const names[] = {
		"gcc_hlos1_vote_mmu_tcu_clk",
		"gcc_hlos1_vote_all_smmu_mmu_clk",
		"gcc_hlos1_vote_aggre_noc_mmu_tbu1_clk",
		"gcc_hlos1_vote_aggre_noc_mmu_tbu2_clk",
		"gcc_hlos1_vote_aggre_noc_mmu_audio_tbu_clk",
		"gcc_hlos1_vote_aggre_noc_mmu_pcie_tbu_clk",
		"gcc_hlos1_vote_mmnoc_mmu_tbu_hf0_clk",
		"gcc_hlos1_vote_mmnoc_mmu_tbu_hf1_clk",
		"gcc_hlos1_vote_mmnoc_mmu_tbu_sf_clk",
		"gcc_hlos1_vote_gpu_smmu_clk",
		"gcc_hlos1_vote_turing_mmu_tbu_clk",
	};
	typedef efi_status (EFIAPI *clk_getid_fn)(void *self, const char *name, uint64_t *id);
	typedef efi_status (EFIAPI *clk_enable_fn)(void *self, uint64_t id);
	void *clk = NULL;
	efi_status s = BS->locate_protocol(&clock_guid, NULL, &clk);
	if (EFI_ERROR(s) || clk == NULL) {
		print("usb: hlos1 clk locate failed %x\n", (uint64_t)s);
		return;
	}
	clk_getid_fn getid = (clk_getid_fn)*(void **)((uintptr_t)clk + 8);
	clk_enable_fn enable = (clk_enable_fn)*(void **)((uintptr_t)clk + 16);
	if (getid == NULL || enable == NULL) {
		print("usb: hlos1 clk methods missing %x/%x\n", (uint64_t)(uintptr_t)getid,
		    (uint64_t)(uintptr_t)enable);
		return;
	}
	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		uint64_t id = 0;
		efi_status gs = getid(clk, names[i], &id);
		efi_status es = EFI_ERROR(gs) ? gs : enable(clk, id);
		if (EFI_ERROR(es)) {
			print("usb: hlos1 %s %x/%x/%x\n", names[i], (uint64_t)gs, (uint64_t)id,
			    (uint64_t)es);
		}
	}
}

static void
usb_dump_gcc(const char *tag)
{
	volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)0x00100000UL;
	volatile uint32_t *q = (volatile uint32_t *)(uintptr_t)0x0a6f8800UL;
	print("usb: %s gdsc=%x m=%x slp=%x utmi=%x src=%x cfg=%x agg=%x phy=%x aux=%x\n", tag,
	    (uint64_t)g[0xf004 / 4], (uint64_t)g[0xf010 / 4], (uint64_t)g[0xf014 / 4],
	    (uint64_t)g[0xf018 / 4], (uint64_t)g[0xf01c / 4], (uint64_t)g[0x502c / 4],
	    (uint64_t)g[0x8201c / 4], (uint64_t)g[0x6a004 / 4], (uint64_t)g[0xf050 / 4]);
	print("usb: %s mcfg=%x mnd=%x/%x/%x ucmd=%x ucfg=%x acmd=%x acfg=%x qgen=%x qhs=%x qss=%x\n", tag,
	    (uint64_t)g[0xf020 / 4], (uint64_t)g[0xf024 / 4], (uint64_t)g[0xf028 / 4], (uint64_t)g[0xf02c / 4],
	    (uint64_t)g[0xf034 / 4], (uint64_t)g[0xf038 / 4], (uint64_t)g[0xf060 / 4], (uint64_t)g[0xf064 / 4],
	    (uint64_t)q[0x08 / 4], (uint64_t)q[0x10 / 4], (uint64_t)q[0x30 / 4]);
	print("usb: %s com=%x pipe=%x ref=%x bcr=%x gp2=%x\n", tag,
	    (uint64_t)g[0xf054 / 4], (uint64_t)g[0xf058 / 4], (uint64_t)g[0x8c010 / 4],
	    (uint64_t)g[0xf000 / 4], (uint64_t)g[0x6a004 / 4]);
}

static void
usb_fix_clocks(void)
{
	volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)0x00100000UL;
	g[0xf01c / 4] |= 2;  /* CMD_ROOT_EN on usb30 master clk src */
	g[0xf034 / 4] |= 2;  /* mock utmi */
	g[0xf060 / 4] |= 2;  /* phy aux */
	__asm__ volatile ("dsb sy" ::: "memory");
	BS->stall(1000);
}

/* The vendor UsbConfigDxe votes the USB <-> DDR NoC path through an NPA
 * vector client ("/icb/arbiter", "usb_ss1_bus").  Without that vote the DWC3
 * AXI master cannot fetch TRBs and STARTTRANSFER wedges the bus. */
static void
usb_vendor_start(void)
{
	static const efi_guid cfg_guid = { 0xe722b03f, 0xb250, 0x42ce, { 0x8e, 0xbd, 0x5b, 0xd5, 0x18, 0x12, 0xd0, 0x37 } };
	typedef efi_status (EFIAPI *usb_start_fn)(void *self, uint32_t core, uint32_t mode);
	void *proto = NULL;
	efi_status s = BS->locate_protocol(&cfg_guid, NULL, &proto);

	print("usb: qcfg locate=%x proto=%x\n", (uint64_t)s, (uint64_t)(uintptr_t)proto);
	if (EFI_ERROR(s) || proto == NULL) {
		return;
	}
	usb_start_fn start = (usb_start_fn)*(void **)((uintptr_t)proto + 0x50);
	print("usb: qcfg startfn=%x\n", (uint64_t)(uintptr_t)start);
	if (start != NULL) {
		s = start(proto, 0, 4);
		print("usb: qcfg start st=%x\n", (uint64_t)s);
	}
	{
		typedef efi_status (EFIAPI *usb_config_fn)(void *self, uint32_t mode, uint32_t core);
		static const efi_guid clock_guid = { 0x241afae6, 0x885f, 0x4f6c, { 0xa7, 0xea, 0xc2, 0x8e, 0xab, 0x79, 0xc3, 0xe5 } };
		usb_config_fn config = (usb_config_fn)*(void **)((uintptr_t)proto + 0x10);
		uintptr_t base = (uintptr_t)proto - 0xc2f8;
		void *clk = NULL;
		efi_status cs = BS->locate_protocol(&clock_guid, NULL, &clk);
		print("usb: qcfg base=%x clk=%x/%x clock_g=%x core0=%x npa=%x mode=%x flag=%x forced=%x h=%x/%x\n",
		    (uint64_t)base, (uint64_t)cs, (uint64_t)(uintptr_t)clk,
		    (uint64_t)*(void **)(base + 0xc920), (uint64_t)*(void **)(base + 0xc210),
		    (uint64_t)*(void **)(base + 0xc948), (uint64_t)*(uint32_t *)(base + 0xc2ac),
		    (uint64_t)*(uint8_t *)(base + 0xc2c8), (uint64_t)*(uint32_t *)(base + 0xc2cc),
		    (uint64_t)*(void **)(base + 0xc200), (uint64_t)*(void **)(base + 0xc208));
		if (clk != NULL && *(void **)(base + 0xc920) == NULL) {
			*(void **)(base + 0xc920) = clk;
			print("usb: qcfg clock pointer installed\n");
		}
		if (config != NULL) {
			s = config(proto, 4, 0);
			print("usb: qcfg config st=%x\n", (uint64_t)s);
		}
	}
}

static void
usb_npa_vote(void)
{
	static const efi_guid npa_guid = { 0x79d6c870, 0x725e, 0x489e, { 0xa0, 0xa1, 0x27, 0xe7, 0xa5, 0xd0, 0xcb, 0x35 } };
	static const uint32_t cfg[4] = { 0, 0x16, 0x20, 0 };
	static const uint32_t vec[16] = {
		4, 0, 0x17d78400, 0, 0, 0, 0, 0,
		4, 0, 0x27ef6380, 0, 0x27ef6380, 0, 0, 0,
	};
	typedef efi_status (EFIAPI *npa_create_fn)(const char *, const char *, uint32_t, uint32_t, const void *, void **);
	typedef efi_status (EFIAPI *npa_vector_fn)(void *, uint32_t, const void *);
	void *npa = NULL;
	efi_status s = BS->locate_protocol(&npa_guid, NULL, &npa);

	print("usb: npa locate=%x proto=%x\n", (uint64_t)s, (uint64_t)(uintptr_t)npa);
	if (EFI_ERROR(s) || npa == NULL) {
		return;
	}
	uintptr_t base = (uintptr_t)npa;
	npa_create_fn create = (npa_create_fn)*(void **)(base + 16);
	npa_vector_fn vote = (npa_vector_fn)*(void **)(base + 144);
	if (create == NULL || vote == NULL) {
		print("usb: npa methods missing %x/%x\n", (uint64_t)(uintptr_t)create, (uint64_t)(uintptr_t)vote);
		return;
	}
	void *client = NULL;
	s = create("/icb/arbiter", "usb_ss1_bus", 0x400, 0x10, cfg, &client);
	print("usb: npa create st=%x client=%x\n", (uint64_t)s, (uint64_t)(uintptr_t)client);
	if (client != NULL) {
		s = vote(client, 0x10, vec);
		print("usb: npa vote st=%x\n", (uint64_t)s);
	}
}

static int
usb_start(void)
{
	/* UEFI timer/IRQ notifications must not run while we own USB. */
	__asm__ volatile ("msr daifset, #0xf" ::: "memory");
	usb_power_tbus();
	usb_dump_hlos1("h0");
	usb_vote_smmu_clocks();
	usb_dump_hlos1("h1");
	smmu_usb_bypass();  /* map USB SID 0x540 as bypass before DWC3 DMA */
	usb_stop_abl_dwc3();
	static const efi_guid usb_guid = HAKIOS_USB_DEVICE_GUID;
	static const efi_guid init_guid = QCOM_USB_INIT_EVENT_GUID;
	static const void *cfg = usb_cfg_desc, *ss_cfg = usb_ss_cfg_desc;
	usb_dump_gcc("gcc0");
	usb_fix_clocks();
	static const void *strings[5] = { usb_str0, usb_str_mfr, usb_str_prod, usb_str_serial, usb_str_iface };
	void *event;

	if (EFI_ERROR(BS->locate_protocol(&usb_guid, NULL, (void **)&USB))) {
		/* Stock Qualcomm UEFI uses its private protocol and event to enable device mode. */
		if (!EFI_ERROR(BS->create_event_ex(0x200 /* EVT_NOTIFY_SIGNAL */, 8 /* TPL_CALLBACK */, usb_dummy_notify, NULL,
		    &init_guid, &event))) {
			typedef uint64_t (EFIAPI *bs_raise_tpl)(uint64_t tpl);
			typedef void (EFIAPI *bs_restore_tpl)(uint64_t tpl);
			/*
			 * UsbConfigDxe's ConfigUsb event is notified at TPL_CALLBACK; SignalEvent only queues it.
			 * Raise to TPL_CALLBACK and restore so the notification runs here, before StartEx, instead of
			 * from a timer dispatch in the middle of endpoint handling (which reset the controller under us).
			 */
			uint64_t tpl = ((bs_raise_tpl)BS->raise_tpl)(8 /* TPL_CALLBACK */);
			BS->signal_event(event);
			BS->close_event(event);
			((bs_restore_tpl)BS->restore_tpl)(tpl);
			print("usb: init event dispatched\n");
		}
		usb_vendor_start();
		{
			volatile uint32_t *r = (volatile uint32_t *)(uintptr_t)0x0a600000UL;
			print("usb: after vendor phy2=%x gctl=%x dcfg=%x guctl1=%x dctl=%x dalep=%x devten=%x qgen=%x\n",
			    (uint64_t)r[0xc200 / 4], (uint64_t)r[0xc110 / 4], (uint64_t)r[0xc700 / 4],
			    (uint64_t)r[0xc11c / 4], (uint64_t)r[0xc704 / 4], (uint64_t)r[0xc720 / 4],
			    (uint64_t)r[0xc708 / 4], (uint64_t)(*(volatile uint32_t *)(uintptr_t)0x0a6f8808UL));
		}
		usb_npa_vote();
		usb_dump_gcc("gcc1");
		usb_dump_hlos1("h2");
		USB = &dwc3_usb_protocol;
		print("usb: using minimal DWC3 gadget\n");
	} else {
		print("usb: HakiOS protocol at %x\n", (uint64_t)(uintptr_t)USB);
	}
	usb_desc_set.device_descriptor = usb_dev_desc;
	usb_desc_set.descriptors = &cfg;
	usb_desc_set.ss_device_descriptor = usb_ss_dev_desc;
	usb_desc_set.ss_descriptors = &ss_cfg;
	usb_desc_set.device_qualifier = usb_qualifier;
	usb_desc_set.bos = usb_bos;
	usb_desc_set.string_count = 5;
	usb_desc_set.strings = strings;
	{
		volatile uint32_t *r = (volatile uint32_t *)(uintptr_t)0x0a600000UL;
		uint32_t p = r[0xc2c0 / 4];
		print("usb: g3pipe=%x\n", (uint64_t)p);
		if (p & 0x80000000u) {
			r[0xc2c0 / 4] = p & ~0x80000000u;
			__asm__ volatile ("dsb sy" ::: "memory");
		}
	}
	usb_fix_clocks();  /* re-apply after ConfigUsb/init event (it resets QSCRATCH_GENERAL_CFG) */
	/* Keep the slow UEFI ConOut off the USB event path; print() still records
	 * everything into the RAM log for "oem log" / get_staged. */
	screen_quiet = 1;
	efi_status s = USB->start_ex(&usb_desc_set);
	print("usb: start_ex=%x\n", (uint64_t)s);
	if (EFI_ERROR(s)) {
		print("usb: start failed %x\n", s);
		return 0;
	}
	if (EFI_ERROR(USB->allocate_transfer_buffer(USB_CHUNK, (void **)&usb_rx_buf)) ||
	    EFI_ERROR(USB->allocate_transfer_buffer(USB_CHUNK, (void **)&usb_tx_buf))) {
		print("usb: no transfer buffers\n");
		return 0;
	}
	print("usb: started\n");
	usb_dump_gcc("gcc2");
	{
		volatile uint32_t *r = (volatile uint32_t *)(uintptr_t)0x0a600000UL;
		uint32_t d = r[0xc704 / 4];
		print("usb: dctl0=%x dsts0=%x\n", (uint64_t)d, (uint64_t)r[0xc70c / 4]);
		print("usb: gevnt=%x/%x siz=%x\n", (uint64_t)r[0xc400 / 4], (uint64_t)r[0xc404 / 4],
		    (uint64_t)r[0xc408 / 4]);
#if 0
		if (!(d & 0x80000000u)) {
			r[0xc704 / 4] = d | 0x80000000u;
			__asm__ volatile ("dsb sy" ::: "memory");
			BS->stall(100000);
			print("usb: dctl1=%x dsts1=%x\n", (uint64_t)r[0xc704 / 4], (uint64_t)r[0xc70c / 4]);
		}
#endif
	}
#ifdef USB_HOLD_TEST
	{
		volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)0x17c10000UL;
		print("usb: wdt en=%x bark=%x bite=%x sts=%x\n", (uint64_t)w[2], (uint64_t)w[4], (uint64_t)w[5], (uint64_t)w[3]);
	}
#endif
	return 1;
}

/*
 * Restart the gadget after a stuck transfer: stop the controller, drop VBUS/session so the host
 * sees a real disconnect, clear the software state and run start_ex again. Throttled so a dead
 * cable or host cannot make us reset DWC3 in a tight loop.
 */
static int
usb_gadget_service_restart(void)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t now_ms, interval_ms;
	efi_status s;

	if (!usb_need_restart || USB == NULL || USB->start_ex == NULL || usb_desc_set.device_descriptor == NULL) {
		return 0;
	}
	now_ms = READ_SYSREG(CNTVCT_EL0) / (freq / 1000ULL);
	interval_ms = usb_ok_since_restart ? 5000ULL : 30000ULL;
	if (usb_last_restart_ms != 0 && now_ms - usb_last_restart_ms < interval_ms) {
		return 0;
	}
	usb_need_restart = 0;
	usb_last_restart_ms = now_ms;
	print("usb: restarting gadget (prev ok=%d)\n", (uint64_t)usb_ok_since_restart);
	usb_ok_since_restart = 0;

	if (USB->stop != NULL) {
		USB->stop();
	}
	usb_rx_queued = 0;
	usb_connected = 0;
	for (int i = 0; i < 8; i++) {
		wdt_pet();
		if (running_live != NULL && block_enabled) {
			block_poll();
		}
		delay_us(10000);
	}
	if (usb_rx_buf == NULL || usb_tx_buf == NULL) {
		if (USB->allocate_transfer_buffer == NULL ||
		    EFI_ERROR(USB->allocate_transfer_buffer(USB_CHUNK, (void **)&usb_rx_buf)) ||
		    EFI_ERROR(USB->allocate_transfer_buffer(USB_CHUNK, (void **)&usb_tx_buf))) {
			print("usb: restart: no transfer buffers\n");
			return 0;
		}
	}
	s = USB->start_ex(&usb_desc_set);
	print("usb: gadget restart start_ex=%x\n", (uint64_t)s);
	if (!EFI_ERROR(s)) {
		usb_ok_since_restart = 1;
		return 1;
	}
	return 0;
}

/*
 * Pump controller events until a transfer on `endpoint` finishes.
 * Returns the byte count, -1 if the transfer failed/was cancelled or the
 * cable state changed, or -2 on a stuck-transfer timeout (usb_need_restart set).
 * Keeps the watchdog fed and (while a kernel runs) block_poll() called.
 */
static int64_t
usb_wait(uint8_t endpoint)
{
	/* static: a long transfer is many short waits, and the watchdog must be fed across them */
	static uint64_t last_pet;
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), wait_start = READ_SYSREG(CNTVCT_EL0);
	uint64_t last_beat = wait_start, timeout_ticks = 0;

	if (endpoint == USB_EP_IN || endpoint == USB_EP_OUT) {
		/* With a kernel running this core is its storage service: never hang here. */
		timeout_ticks = (running_live != NULL ? 4ULL : 10ULL) * freq;
	}

	for (;;) {
		uint32_t msg = UsbDeviceEventNoEvent;
		uint64_t size = 0;
		usb_device_event_data data;

		if (running_live != NULL) {
			watch_stage(WATCH_USB_WAIT, endpoint);
			if (block_enabled) {
				watch_stage(WATCH_BLOCK, 0);
				block_poll();
			}
		}
		(void)USB->handle_event(&msg, &size, &data);
		if (msg == UsbDeviceEventDeviceStateChange) {
			print("usb: state change %d\n", (uint64_t)data.device_state);
			usb_connected = (data.device_state == UsbDeviceStateConnected);
			return -1;
		}
		if (timeout_ticks != 0 && READ_SYSREG(CNTVCT_EL0) - wait_start > timeout_ticks) {
			print("usb: transfer timeout ep=%x after %d s\n", (uint64_t)endpoint,
			    (uint64_t)(timeout_ticks / freq));
			usb_need_restart = 1;
			return -2;
		}
		if (READ_SYSREG(CNTVCT_EL0) - last_beat > freq) {
			static int beats;
			last_beat = READ_SYSREG(CNTVCT_EL0);
			if (beats < 10) {
				beats++;
				print("usb: wait ep=%x connected=%d\n", (uint64_t)endpoint, usb_connected);
			}
		}
		if (msg == UsbDeviceEventTransferNotification && data.transfer.endpoint_index == endpoint) {
			return data.transfer.status == UsbDeviceTransferStatusCompleteOK ? (int64_t)data.transfer.bytes_completed : -1;
		}
		if (READ_SYSREG(CNTVCT_EL0) - last_pet > freq) {
			last_pet = READ_SYSREG(CNTVCT_EL0);
			if (running_live != NULL) {
				watch_stage(WATCH_USB_WDT, 0);
			}
			wdt_pet();
		}
	}
}

static int64_t
usb_rx(uint8_t *buf, uint64_t len)
{
	int64_t n;

	if (usb_rx_queued) {
		usb_rx_queued = 0;      /* (every command is received the same way, into the same buffer) */
	} else if (EFI_ERROR(USB->send(USB_EP_OUT, len, buf))) {
		return -1;
	}
	n = usb_wait(USB_EP_OUT);
	if (n > 0) {
		usb_ok_since_restart = 1;
	}
	return n;
}

static int64_t
usb_tx(const uint8_t *data, uint64_t len)
{
	if (data != usb_tx_buf) {
		memcpy(usb_tx_buf, data, len);
	}
	if (EFI_ERROR(USB->send(USB_EP_IN, len, usb_tx_buf))) {
		return -1;
	}
	return usb_wait(USB_EP_IN);
}

static void
fb_reply(const char *code, const char *text)
{
	uint32_t n = 0;
	for (; *code; code++) {
		usb_tx_buf[n++] = (uint8_t)*code;
	}
	for (; *text && n < 63; text++) {
		usb_tx_buf[n++] = (uint8_t)*text;
	}
	usb_tx(usb_tx_buf, n);
}

static void
fb_reply_data(uint64_t len)
{
	char msg[13] = "DATA00000000";
	for (int i = 0; i < 8; i++) {
		msg[4 + i] = "0123456789abcdef"[(len >> (28 - 4 * i)) & 0xf];
	}
	usb_tx((const uint8_t *)msg, 12);
}

static int
starts_with(const char *s, const char *prefix)
{
	while (*prefix) {
		if (*s++ != *prefix++) {
			return 0;
		}
	}
	return 1;
}

/*
 * One command from the host. While a kernel runs on another core (running_live) only what does
 * not disturb it: questions, the screen, the log so far, and "oem stop".
 */
