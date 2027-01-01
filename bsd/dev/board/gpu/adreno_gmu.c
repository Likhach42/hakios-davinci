/*
 * The GMU, the small processor that runs the power of the 3D core: its registers and its memory, its firmware loaded and started, its way
 * to RPMh, the queues it is talked to through, and through them the 3D core given power. Steps 6, 7, 10 and 13 to 17.
 */
#include "adreno.h"

/* ---- step 6: the first words from the GPU block ------------------------------------------------------- */

/*
 * dt: qcom,gmu "kgsl_gmu_reg" at 0x3d6a000, 0x34000 long. Offsets in a6xx_gmu.xml are in words.
 */
struct block adreno_gmu = { "gmu", 0, 0x34000 };                        /* soc: adreno { } gmu */

/*
 * dt: qcom,kgsl-3d0 "kgsl_3d0_reg_memory" at 0x3d00000 is the 3D core, and without power (the GMU
 * gives it) not to be touched -- except its bus interface ("GBIF", words 0x3c00 on in a6xx.xml),
 * which is in the CX half: the vendor's driver writes GBIF_HALT before it starts the GMU.
 * "cx_misc" at 0x3d9e000 is a page of odds and ends in the CX half.
 */
struct block adreno_gbif = { "gbif", 0, 0x1000 };                       /* the 3D core's block + 4 * 0x3c00 */
struct block adreno_cx_misc = { "cx_misc", 0, 0x1000 };                 /* soc: adreno { } cx_misc */

bool
adreno_step_first_words(void)
{
	uint64_t start, nanos;
	uint32_t before, hz;

	if (!adreno_cx_ready()) {
		return false;
	}
	announce("read registers of the GMU: the first words from the GPU block itself");
	get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	get(&adreno_gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG);
	get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	get(&adreno_gmu, "cm3_cfg", GMU_CM3_CFG);
	get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&adreno_gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	get(&adreno_gmu, "general_7", GMU_GENERAL_7);
	get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&adreno_gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
	get(&adreno_gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
	get(&adreno_gmu, "always_on_counter_h", GMU_ALWAYS_ON_COUNTER_H);
	get(&adreno_gmu, "always_on_counter_l", GMU_ALWAYS_ON_COUNTER_L);
	start = mach_absolute_time();
	before = rd(adreno_gmu.base + GMU_ALWAYS_ON_COUNTER_L);
	sleep_ms(10);
	hz = rd(adreno_gmu.base + GMU_ALWAYS_ON_COUNTER_L) - before;
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	hz = nanos ? (uint32_t)((uint64_t)hz * NSEC_PER_SEC / nanos) : 0;
	step_say("the GMU's counter counts at %u Hz: %s\n", hz, hz > 18000000 && hz < 20500000 ?
	    "the 19.2 MHz crystal: THE GPU BLOCK IS ALIVE" : "not the crystal's 19.2 MHz (firmware may start it): see the rest");
	for (uint32_t i = 0; i < 5; i++) {
		get(&adreno_gmu, "dtcm, where firmware has its versions", GMU_DTCM_VERSIONS + 4 * i);
	}

	announce("read the GPU's bus interface and the CX odds and ends");
	get(&adreno_gbif, "scache_cntl0", GBIF_SCACHE_CNTL0);
	get(&adreno_gbif, "halt", GBIF_HALT);
	get(&adreno_gbif, "halt_ack", GBIF_HALT_ACK);
	get(&adreno_cx_misc, "system_cache_cntl_0", CX_MISC_SYSTEM_CACHE_CNTL_0);
	get(&adreno_cx_misc, "system_cache_cntl_1", CX_MISC_SYSTEM_CACHE_CNTL_1);
	return true;
}

/* ---- step 7: the GMU's channel to RPMh ----------------------------------------------------------------- */

/*
 * dt: qcom,kgsl-3d0 "rscc" at 0x3de0000: the same kind of command slots through which this
 * kernel asks RPMh for the touch screen's supply, but the GMU's own; through them its firmware
 * raises the 3D core's rail. Offsets in words: a6xx_gmu.xml, domain A6XX_RSCC.
 */
struct block adreno_rscc = { "rscc", 0, 0x2000 };                       /* soc: adreno { } rscc */

/*
 * The channel's state and its four command slots (Linux's rpmh-rsc.c: slot n at 0xd00 + 0x2a0 n:
 * +0x10 commands whose completion is waited for, +0x14 control, +0x18 idle, +0x1c commands
 * enabled, then 20 bytes a command from +0x30: number, address, data, status).
 */
static void
rscc_show(void)
{
	get(&adreno_rscc, "drv config", RSCC_DRV_CONFIG);
	get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&adreno_rscc, "slots' interrupts enabled", RSCC_SLOTS);
	get(&adreno_rscc, "slots' interrupts pending", RSCC_SLOTS + 4);
	for (uint32_t slot = 0; slot < 4; slot++) {
		vm_offset_t at = adreno_rscc.base + RSCC_SLOTS + RSCC_SLOT_SIZE * slot;

		step_say("rscc slot %u: wait %#x, control %#x, idle %#x, enabled %#x; commands (number, address, data, "
		    "status):\n", slot, rd(at + 0x10), rd(at + 0x14), rd(at + 0x18), rd(at + 0x1c));
		step_say("  %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", rd(at + 0x30), rd(at + 0x34), rd(at + 0x38),
		    rd(at + 0x3c), rd(at + 0x44), rd(at + 0x48), rd(at + 0x4c), rd(at + 0x50), rd(at + 0x58), rd(at + 0x5c),
		    rd(at + 0x60), rd(at + 0x64), rd(at + 0x6c), rd(at + 0x70), rd(at + 0x74), rd(at + 0x78));
	}
}

bool
adreno_step_rscc(void)
{
	if (!adreno_cx_ready()) {
		return false;
	}
	announce("read the GMU's RPMh channel");
	get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&adreno_rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0);
	get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
	get(&adreno_rscc, "tcs0_drv0_status", RSCC_TCS0_DRV0_STATUS);
	get(&adreno_gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
	return true;
}

/* ---- step 10: the GMU's memory -------------------------------------------------------------------------- */

/*
 * Firmware is loaded by writing it through these registers into the processor's memory while
 * the processor is held in reset (a6xx_gmu_fw_load). Two words of data memory go there and back,
 * and what was there is put back.
 */
bool
adreno_step_gmu_memory(void)
{
	static const uint32_t pattern[2] = { 0x600d0001, 0x0a110002 };
	uint32_t was[2], back[2];

	if (!adreno_cx_ready()) {
		return false;
	}
	announce("hold the GMU's processor in reset, write two words into its data memory (the GMU's block + 0x7000), read them back");
	if (get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT) == 0xbabeface) {
		step_say("firmware is running in the GMU: leaving its memory alone\n");
		return false;
	}
	put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	for (int i = 0; i < 2; i++) {
		was[i] = get(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i, pattern[i]);
	}
	for (int i = 0; i < 2; i++) {
		back[i] = get(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&adreno_gmu, "dtcm", GMU_DTCM + 4 * i, was[i]);
	}
	step_say("the GMU's memory %s\n", back[0] == pattern[0] && back[1] == pattern[1] ?
	    "TAKES WHAT IS WRITTEN: its firmware can be loaded" : "does not hold what was written");
	return back[0] == pattern[0] && back[1] == pattern[1];
}

/* ---- step 13: memory for the GMU ------------------------------------------------------------------------ */

/*
 * The GMU is a Cortex-M3 with 16K of code memory and 16K of data memory of its own (written
 * through registers, step 10); the rest of its firmware and everything it shares with us it
 * reaches through the SMMU, at addresses the firmware file names: a file of blocks, each "this
 * goes at address A" or, with no data, "I need N bytes at address A" (vendor's
 * adreno_a6xx_gmu.c: a6xx_gmu_parse_fw, a6xx_gmu_load_fw). Besides those, where the vendor's
 * driver puts them: 16K for the firmware's log and a page for the table and queues of the
 * message protocol ("HFI").
 */
#define GMU_ITCM_ADDRESS        0x00000000u
#define GMU_DTCM_ADDRESS        0x10004000u     /* a6xx_gmu_fw_load: the 650 family's */
#define GMU_TCM_SIZE            0x4000u
static uint32_t
gmu_log_address(void)
{
	return adreno_legacy_gmu() ? 0x60005000u : 0x60002000u;
}
static uint32_t
gmu_hfi_address(void)
{
	return adreno_legacy_gmu() ? 0x60009000u : 0x60006000u;
}
#define GMU_DUMMY_ADDRESS       0x60000000u     /* legacy GMU: a page for the firmware's dummy block */
#define GMU_DEBUG_ADDRESS       0x60001000u     /* ... then its crash dump (16K) */
#define GMU_LOG_ADDRESS         gmu_log_address()
#define GMU_LOG_SIZE            0x4000u
#define GMU_HFI_ADDRESS         gmu_hfi_address()
#define GMU_STREAM              5
#define GMU_MATCH               1

struct gmu_firmware_block {
	uint32_t address, size, type, value;
};
#define GMU_FIRMWARE_NEEDS      1               /* types of blocks without data: memory wanted, value = bytes */
#define GMU_FIRMWARE_NEEDS_KEPT 7

struct gpu_space adreno_gmu_space = { .name = "the GMU", .context = 1 };
static struct gpu_block gmu_blocks[12], gmu_dummy, gmu_debug, gmu_log, gmu_hfi;
static unsigned gmu_block_count;
static const uint8_t *gmu_firmware;
static uint64_t gmu_firmware_size;
static void gmu_post_mortem(void);

static bool
in_tcm(uint32_t address)
{
	return address - GMU_ITCM_ADDRESS < GMU_TCM_SIZE || address - GMU_DTCM_ADDRESS < GMU_TCM_SIZE;
}

bool
adreno_step_gmu_space(void)
{
	if (!adreno_cx_ready()) {
		return false;
	}
	announce("find the GMU's firmware in the small image, and make the memory it asks for");
	gmu_firmware = adreno_image_file(adreno_profile ? adreno_profile->firmware_directory : "fw",
	    adreno_profile ? adreno_profile->gmu_firmware : "a660_gmu.bin", &gmu_firmware_size);
	if (gmu_firmware == NULL) {
		return false;
	}
	if (adreno_legacy_gmu()) {
		/* (a618_gmu.bin is raw: 32K of code and data written through the GMU's ITCM/DTCM registers in step 14) */
		if (gmu_firmware_size == 0 || gmu_firmware_size > 0x8000 || (gmu_firmware_size & 3)) {
			step_say("the legacy GMU firmware is %llu bytes: not a raw image of at most 32K\n", gmu_firmware_size);
			return false;
		}
		if (!adreno_block_new(&adreno_gmu_space, &gmu_dummy, GMU_DUMMY_ADDRESS, 0x1000, PTE_GMU) ||
		    !adreno_block_new(&adreno_gmu_space, &gmu_debug, GMU_DEBUG_ADDRESS, 0x4000, PTE_GMU) ||
		    !adreno_block_new(&adreno_gmu_space, &gmu_log, GMU_LOG_ADDRESS, GMU_LOG_SIZE, PTE_GMU) ||
		    !adreno_block_new(&adreno_gmu_space, &gmu_hfi, GMU_HFI_ADDRESS, PAGE_SIZE, PTE_GMU)) {
			return false;
		}
	} else {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
			struct gmu_firmware_block block;

			memcpy(&block, gmu_firmware + at, sizeof(block));
			at += sizeof(block) + block.size;
			if (at > gmu_firmware_size) {
				step_say("the file ends inside a block\n");
				return false;
			}
			if (block.size != 0 || (block.type != GMU_FIRMWARE_NEEDS && block.type != GMU_FIRMWARE_NEEDS_KEPT) ||
			    in_tcm(block.address)) {
				continue;
			}
			if (gmu_block_count == sizeof(gmu_blocks) / sizeof(gmu_blocks[0]) || (block.address & 4095) ||
			    block.value > 0x100000 || !adreno_block_new(&adreno_gmu_space, &gmu_blocks[gmu_block_count++], block.address, block.value,
			    PTE_GMU)) {
				step_say("cannot make %#x bytes at %#x for the firmware\n", block.value, block.address);
				return false;
			}
		}
		if (!adreno_block_new(&adreno_gmu_space, &gmu_log, GMU_LOG_ADDRESS, GMU_LOG_SIZE, PTE_GMU) ||
		    !adreno_block_new(&adreno_gmu_space, &gmu_hfi, GMU_HFI_ADDRESS, PAGE_SIZE, PTE_GMU)) {
			return false;
		}
	}

	announce("give the SMMU's context 1 these tables and send the GMU's requests (stream 5) through it: the first "
	    "writes to the SMMU, the global ones (cbar, cba2r, s2cr, smr) through the hypervisor");
	if (!adreno_smmu_layout()) {
		return false;
	}
	adreno_is.gmu_space_on = true;         /* whatever of it has been written by the time something fails is taken back */
	return adreno_space_on(&adreno_gmu_space, GMU_MATCH, GMU_STREAM);
}

/* ---- step 14: the GMU's firmware ----------------------------------------------------------------------- */

bool
adreno_step_gmu_firmware(void)
{
	uint32_t wrong = 0;

	if (!adreno_cx_ready() || gmu_firmware == NULL) {
		return false;
	}
	announce(adreno_legacy_gmu() ? "load the GMU's raw firmware through its registers (32K of code and data)" :
	    "load the GMU's firmware: its first 16K of code and of data through the GMU's registers (its block "
	    "+ 0x3000 and + 0x7000), the rest into the memory just made");
	put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	if (adreno_legacy_gmu()) {
		for (uint64_t offset = 0; offset + 4 <= gmu_firmware_size; offset += 4) {
			uint32_t word;

			memcpy(&word, gmu_firmware + offset, sizeof(word));
			wr(adreno_gmu.base + GMU_ITCM + (uint32_t)offset, word);
		}
		step_did("step %u wrote the GMU's raw firmware into its code and data memory", bringup.step);
		step_say("THE GMU'S RAW FIRMWARE IS LOADED (%llu bytes); its versions, read back from the GMU: core %#x, "
		    "power %#x, HFI %#x\n", gmu_firmware_size, rd(adreno_gmu.base + GMU_DTCM_VERSIONS),
		    rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 8), rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 16));
		return true;
	}
	for (int pass = 0; pass < 2; pass++) {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
			struct gmu_firmware_block block;
			const uint8_t *data = gmu_firmware + at + sizeof(block);

			memcpy(&block, gmu_firmware + at, sizeof(block));
			at += sizeof(block) + block.size;
			if (block.size == 0) {
				continue;
			}
			/* the end is worked out in 64 bits: a block whose address and size wrap past 4 GB is not "inside the TCM" and is not written */
			if (in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
			    in_tcm(block.address + block.size - 1)) {
				uint32_t registers = block.address < GMU_DTCM_ADDRESS ? GMU_ITCM + block.address - GMU_ITCM_ADDRESS :
				    GMU_DTCM + block.address - GMU_DTCM_ADDRESS;

				for (uint32_t offset = 0; offset + 4 <= block.size; offset += 4) {
					uint32_t word;

					memcpy(&word, data + offset, sizeof(word));
					if (pass == 0) {
						wr(adreno_gmu.base + registers + offset, word);
					} else if (rd(adreno_gmu.base + registers + offset) != word) {
						wrong++;
					}
				}
				if (pass == 1) {
					step_say("%#x bytes at the GMU's %#x, through its registers\n", block.size, block.address);
				}
				continue;
			}
			for (unsigned i = 0; pass == 0 && i <= gmu_block_count; i++) {
				if (i == gmu_block_count) {
					step_say("the firmware has %#x bytes for %#x, where it asked for no memory\n", block.size,
					    block.address);
					return false;
				}
				/* (64-bit sum: with 32 bits a block that wraps would pass and the copy would run past the block's memory) */
				if (block.address >= gmu_blocks[i].address &&
				    (uint64_t)block.address + block.size <= gmu_blocks[i].address + gmu_blocks[i].size) {
					memcpy((void *)(gmu_blocks[i].memory + (block.address - gmu_blocks[i].address)), data, block.size);
					adreno_to_memory(gmu_blocks[i].memory, gmu_blocks[i].size);
					step_say("%#x bytes at the GMU's %#x, in memory\n", block.size, block.address);
					break;
				}
			}
		}
	}
	step_did("wrote the GMU's firmware into its code and data memory");
	if (wrong) {
		step_say("%u words of the GMU's own memory do not read back as written\n", wrong);
		return false;
	}
	step_say("THE GMU'S FIRMWARE IS LOADED; its versions, read back from the GMU: core %#x, power %#x, HFI %#x\n",
	    rd(adreno_gmu.base + GMU_DTCM_VERSIONS), rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 8), rd(adreno_gmu.base + GMU_DTCM_VERSIONS + 16));
	return true;
}

/* ---- step 15: start the GMU ---------------------------------------------------------------------------- */

/* The table at the head of the HFI page and the three queues after it, as the vendor's driver lays them out. */
struct hfi_queue {
	uint32_t status, start, type, words, message_words, unused[5], read, write;
};
struct hfi_table {
	uint32_t version, words, first_queue, queue_words, queues, active_queues;
	struct hfi_queue queue[17];
};
#define HFI_QUEUES              3               /* 0: ours to the GMU; 1: its answers; 2: its debugging messages */
#define HFI_QUEUE_WORDS         1024
#define HFI_QUEUE_AT(n)         (((uint32_t)sizeof(struct hfi_table) + 15) / 16 * 16 + 4096 * (n))

static volatile struct hfi_table *hfi;  /* the uncached view */

/*
 * Everything the vendor's driver writes before it lets the processor go (a6xx_gmu_register_config,
 * a6xx_gmu_power_config), in its order; then out of reset (a6xx_gmu_device_start).
 */
bool
adreno_step_gmu_start(void)
{
	static const uint8_t priority[HFI_QUEUES] = { 10, 10, 40 };
	uint32_t result = 0;
	static const uint8_t legacy_id[HFI_QUEUES] = { 0, 4, 5 };

	if (!adreno_cx_ready() || !adreno_is.gmu_space_on) {
		return false;
	}
	hfi = (volatile struct hfi_table *)adreno_block_uncached(&gmu_hfi);
	if (hfi == NULL) {
		step_say("the page for the messages is not in one piece\n");
		return false;
	}
	hfi->words = sizeof(struct hfi_table) / 4;
	hfi->first_queue = 6;
	hfi->queue_words = sizeof(struct hfi_queue) / 4;
	hfi->queues = hfi->active_queues = HFI_QUEUES;
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		hfi->queue[i].start = GMU_HFI_ADDRESS + HFI_QUEUE_AT(i);
		hfi->queue[i].type = (adreno_legacy_gmu() ? legacy_id[i] : i) | (uint32_t)priority[i] << 8;
		hfi->queue[i].words = HFI_QUEUE_WORDS;
		hfi->queue[i].status = 1;
	}

	announce("tell the GMU where things are, by its registers: the message table, the log, which GPU this is; its "
	    "caches and its use of RPMh; then let its processor out of reset");
	if (get(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET) != 1) {
		step_say("the GMU's processor is not held in reset: not configuring it while it runs\n");
		return false;
	}
	/*
	 * Our own leaving (gpu_block_stop) hands the GMU's RPMh channel to the always-on sequencer, and
	 * until it is taken back nothing the GMU asks of RPMh gets there: the vendor's
	 * a6xx_rscc_wakeup_sequence, before the firmware starts.
	 */
	rscc_show();
	if (rd(adreno_rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP) {
		put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
		if (!wait_for(&adreno_gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100) || !wait_for(&adreno_rscc, RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
			step_say("the GMU's RPMh channel does not wake\n");
		}
		get(&adreno_gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
		put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
		get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		get(&adreno_rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	}
	adreno_is.rsc_awake = true;
	if (!adreno_legacy_gmu()) {
		put(&adreno_gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF, 1);
		put(&adreno_gmu, "cx_fal_intf", GMU_CX_FAL_INTF, 1);
	}
	put(&adreno_gmu, "general_7", GMU_GENERAL_7, 1);
	put(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT, 0);
	put(&adreno_gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG, 2);
	put(&adreno_gmu, "hfi_qtbl_addr", GMU_HFI_QTBL_ADDR, GMU_HFI_ADDRESS);
	put(&adreno_gmu, "hfi_qtbl_info", GMU_HFI_QTBL_INFO, 1);
	put(&adreno_gmu, "ahb_fence_range_0", GMU_AHB_FENCE_RANGE_0, 1u << 31 | (0xa << 2) << 18 | 0x8a0);
	put(&adreno_gmu, "cm3_cfg", GMU_CM3_CFG, 0x4052);
	put(&adreno_gbif, "halt", GBIF_HALT, 0);
	put(&adreno_gmu, "pwr_col_cp_resp", GMU_PWR_COL_CP_RESP, 0);
	put(&adreno_gmu, "hfi_sfr_addr", GMU_HFI_SFR_ADDR, GMU_CHIP);
	put(&adreno_gmu, "pwr_col_cp_msg", GMU_PWR_COL_CP_MSG, GMU_LOG_ADDRESS | (GMU_LOG_SIZE / 4096 - 1));
	put(&adreno_gmu, "sys_bus_config", GMU_SYS_BUS_CONFIG, 1);
	put(&adreno_gmu, "icache_config", GMU_ICACHE_CONFIG, 1);
	put(&adreno_gmu, "dcache_config", GMU_DCACHE_CONFIG, 1);
	put(&adreno_gmu, "pwr_col_inter_frame_ctrl", GMU_PWR_COL_INTER_FRAME_CTRL, 0x9c40400);
	if (adreno_legacy_gmu()) {
		put(&adreno_gmu, "pwr_col_inter_frame_hyst", GMU_PWR_COL_INTER_FRAME_HYST, 0x000a1680);
		put(&adreno_gmu, "pwr_col_sptprac_hyst", GMU_PWR_COL_SPTPRAC_HYST, 0x000a1680);
		put(&adreno_gmu, "pwr_col_inter_frame_ctrl", GMU_PWR_COL_INTER_FRAME_CTRL, 0x9c40407);
	}
	set(&adreno_gmu, "rpmh_ctrl", GMU_RPMH_CTRL, GMU_RPMH_CTRL_ALL);
	put(&adreno_gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, 0xffffffff);

	adreno_is.gmu_running = true;
	put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 0);
	/* Legacy firmware (core version <= 0x20010004) answers 0xBABEFACE; newer says 0x100 in bits 8:0 */
	{
		const uint32_t core_version = rd(adreno_gmu.base + GMU_DTCM_VERSIONS);
		const bool old_legacy = adreno_legacy_gmu() && core_version <= 0x20010004u;
		const uint32_t started_mask = old_legacy ? 0xffffffffu : GMU_STARTED_MASK;
		const uint32_t started_value = old_legacy ? 0xbabefaceu : GMU_STARTED;

		for (int i = 0; i < 5000 && (result & started_mask) != started_value && (old_legacy || !(result & GMU_FAILED)); i++) {
			sleep_us(100);
			result = rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT);
		}
		get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
		get(&adreno_gmu, "gmu2host_intr_info", GMU_GMU2HOST_INTR_INFO);
		get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
		get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
		if (adreno_space_faulted(&adreno_gmu_space) || (result & started_mask) != started_value) {
			step_say("the GMU's firmware does not come up (init result %#x, wanted %#x/%#x)\n", result,
			    started_value, started_mask);
			gmu_post_mortem();
			return false;
		}
	}
	step_say("THE GMU'S FIRMWARE RUNS\n");
	return true;
}

/* ---- step 16: the GMU's way to RPMh, and its message queues ------------------------------------------------ */

/*
 * The GMU raises and drops the 3D core's supply by itself, through command slots of its own
 * (step 7) and a sequencer in the always-on part of the SoC, "PDC". On this SoC the always-on
 * processor programs the PDC; left to us are its two enabling registers and the GMU side's
 * little program (vendor's a6xx_load_pdc_ucode with pdc_in_aop, a6xx_load_rsc_ucode: after the
 * firmware has started and before the message queues are).
 */
struct block adreno_pdc = { "pdc", 0, 0x10000 };        /* soc: adreno { } pdc (dt: qcom,gmu "kgsl_gmu_pdc_cfg") */
struct block adreno_pdc_seq = { "pdc_seq", 0, 0x10000 };

static bool rail_vote(uint32_t level, const uint16_t *rail, unsigned rail_levels, const uint16_t *mx, unsigned mx_levels,
    uint32_t *vote);
static uint32_t legacy_default_vote;

/* Legacy (A6xx gen1) out-of-band request: set bit, wait for acknowledge, clear the acknowledge interrupt. */
static bool
gmu_oob_set(uint32_t request, uint32_t ack, const char *name)
{
	uint32_t info = 0;

	put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << request);
	for (int i = 0; i < 10000 && !(info & (1u << ack)); i++) {
		sleep_us(100);
		info = rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO);
	}
	put(&adreno_gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, 1u << ack);
	if (!(info & (1u << ack))) {
		step_say("the GMU does not acknowledge the OOB request %s (info %#x, wanted bit %u)\n", name, info, ack);
		return false;
	}
	return true;
}

/* Legacy: release an out-of-band request (BIT(request + 24) written to HOST2GMU_INTR_SET). */
static void
gmu_oob_clear(uint32_t clear)
{
	put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << clear);
}

/* Legacy gfx rail on: BOOT_SLUMBER_OPTION=0 and the default gfx/mx vote, then OOB boot_slumber (set 22, ack 30). */
static bool
legacy_gfx_rail_on(void)
{
	uint16_t gfx[16], mx[16];
	unsigned gfx_levels = 0, mx_levels = 0;

	if (adreno_profile == NULL || !adreno_rpmh_resource("gfx.lvl", gfx, &gfx_levels) ||
	    !adreno_rpmh_resource("mx.lvl", mx, &mx_levels) ||
	    !rail_vote(adreno_profile->speeds[adreno_profile->default_speed].level, gfx, gfx_levels, mx, mx_levels,
	    &legacy_default_vote)) {
		step_say("no gfx/mx level for the default speed in RPMh's command database\n");
		return false;
	}
	put(&adreno_gmu, "boot_slumber_option", GMU_BOOT_SLUMBER_OPTION, 0);
	put(&adreno_gmu, "gx_vote_idx", GMU_GX_VOTE_IDX, legacy_default_vote & 0xff);
	put(&adreno_gmu, "mx_vote_idx", GMU_MX_VOTE_IDX, (legacy_default_vote >> 8) & 0xff);
	return gmu_oob_set(22, 30, "boot_slumber (gfx rail on)");
}

bool
adreno_step_gmu_queues(void)
{
	static const uint32_t program[5] = { RSCC_SEQUENCE_FIRST, 0xe1a1ebab, 0xa2e0a581, 0xecac82e2, 0x0020edad };
	static const uint32_t legacy_program[5] = { 0xa7a506a0, 0xa1e6a6e7, 0xa2e081e1, 0xe9a982e2, 0x0020e8a8 };
	static const uint32_t pdc_program[5] = { 0xfebea1e1, 0xa5a4a3a2, 0x8382a6e0, 0xbce3e284, 0x002081fc };

	if (!adreno_cx_ready() || !adreno_is.gmu_running) {
		return false;
	}
	if (adreno_legacy_gmu()) {
		uint32_t mx_addr, cx_addr, xo_addr;

		announce("load the legacy PDC program and its TCS commands, then the GMU's RPMh channel program");
		if (adreno_pdc_seq.phys == 0) {
			step_say("no pdc_seq block in the SoC file: the legacy GMU needs it\n");
			return false;
		}
		for (unsigned i = 0; i < 5; i++) {
			put(&adreno_pdc_seq, "seq_mem", PDC_GPU_SEQ_MEM_0 + 4 * i, pdc_program[i]);
		}
		get(&adreno_pdc_seq, "seq_mem_0", PDC_GPU_SEQ_MEM_0);
		mx_addr = adreno_rpmh_resource("mx.lvl", NULL, NULL);
		cx_addr = adreno_rpmh_resource("cx.lvl", NULL, NULL);
		xo_addr = adreno_rpmh_resource("xo.lvl", NULL, NULL);
		if (mx_addr == 0) { mx_addr = 0x30010; }
		if (cx_addr == 0) { cx_addr = 0x30000; }
		if (xo_addr == 0) { xo_addr = 0x30090; }
		step_say("PDC command addresses: mx %#x, cx %#x, xo %#x\n", mx_addr, cx_addr, xo_addr);
		put(&adreno_pdc, "tcs1_enable_bank", PDC_GPU_TCS1_CMD_ENABLE_BANK, 7);
		put(&adreno_pdc, "tcs1_wait_bank", PDC_GPU_TCS1_CMD_WAIT_FOR_CMPL_BANK, 0);
		put(&adreno_pdc, "tcs1_control", PDC_GPU_TCS1_CONTROL, 0);
		for (unsigned cmd = 0; cmd < 3; cmd++) {
			uint32_t at = PDC_GPU_TCS1_CMD0_MSGID + PDC_CMD_BYTES * cmd;

			put(&adreno_pdc, "tcs1 msgid", at, 0x10108);
			put(&adreno_pdc, "tcs1 addr", at + 4, cmd == 0 ? mx_addr : cmd == 1 ? cx_addr : xo_addr);
			put(&adreno_pdc, "tcs1 data", at + 8, cmd == 0 ? 1 : 0);
		}
		put(&adreno_pdc, "tcs3_enable_bank", PDC_GPU_TCS3_CMD_ENABLE_BANK, 7);
		put(&adreno_pdc, "tcs3_wait_bank", PDC_GPU_TCS3_CMD_WAIT_FOR_CMPL_BANK, 0);
		put(&adreno_pdc, "tcs3_control", PDC_GPU_TCS3_CONTROL, 0);
		for (unsigned cmd = 0; cmd < 3; cmd++) {
			uint32_t at = PDC_GPU_TCS3_CMD0_MSGID + PDC_CMD_BYTES * cmd;

			put(&adreno_pdc, "tcs3 msgid", at, 0x10108);
			put(&adreno_pdc, "tcs3 addr", at + 4, cmd == 0 ? mx_addr : cmd == 1 ? cx_addr : xo_addr);
			put(&adreno_pdc, "tcs3 data", at + 8, cmd == 0 ? 2 : cmd == 1 ? 2 : 3);
		}
		put(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0, 1u << 24);
		put(&adreno_rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0, 1);
		put(&adreno_rscc, "hidden_tcs_cmd0_data", RSCC_HIDDEN_TCS_CMD0_DATA, 0);
		put(&adreno_rscc, "hidden_tcs_cmd0_addr", RSCC_HIDDEN_TCS_CMD0_ADDR, 0);
		put(&adreno_rscc, "hidden_tcs_cmd1_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 2, 0);
		put(&adreno_rscc, "hidden_tcs_cmd1_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 2, 0);
		put(&adreno_rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4, 0x80000000u);
		put(&adreno_rscc, "hidden_tcs_cmd2_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 4, 0);
		put(&adreno_rscc, "override_start_addr", RSCC_OVERRIDE_START_ADDR, 0);
		put(&adreno_rscc, "pdc_seq_start_addr", RSCC_PDC_SEQ_START_ADDR, 0x4520);
		put(&adreno_rscc, "pdc_match_value_lo", RSCC_PDC_MATCH_VALUE_LO, 0x4510);
		put(&adreno_rscc, "pdc_match_value_hi", RSCC_PDC_MATCH_VALUE_HI, 0x4514);
		for (unsigned i = 0; i < 5; i++) {
			put(&adreno_rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i, legacy_program[i]);
		}
		get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
		put(&adreno_pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR, 0);
		put(&adreno_pdc, "gpu_enable", PDC_GPU_ENABLE, 0x80000001);
		get(&adreno_pdc, "gpu_enable", PDC_GPU_ENABLE);
		if (!legacy_gfx_rail_on()) {
			return false;
		}
	} else {
		announce("enable the GPU's part of the always-on sequencer (pdc: a part of the SoC not "
		    "touched before)");
		get(&adreno_pdc, "gpu_enable", PDC_GPU_ENABLE);
		get(&adreno_pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR);
		put(&adreno_pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR, 0);
		put(&adreno_pdc, "gpu_enable", PDC_GPU_ENABLE, 0x80000001);
		get(&adreno_pdc, "gpu_enable", PDC_GPU_ENABLE);

		announce("give the GMU's RPMh channel its sleep and wake program (rscc), unless it has it");
		if (get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0) == program[0] &&
		    get(&adreno_rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4) == 0x80000021) {
			goto programmed;
		}
		put(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0, 1u << 24);
		put(&adreno_rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0, 1);
		put(&adreno_rscc, "hidden_tcs_cmd0_data", RSCC_HIDDEN_TCS_CMD0_DATA, 0);
		put(&adreno_rscc, "hidden_tcs_cmd0_addr", RSCC_HIDDEN_TCS_CMD0_ADDR, 0);
		put(&adreno_rscc, "hidden_tcs_cmd1_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 2, 0);
		put(&adreno_rscc, "hidden_tcs_cmd1_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 2, 0);
		put(&adreno_rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4, 0x80000021);    /* a650 and later */
		put(&adreno_rscc, "hidden_tcs_cmd2_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 4, 0);
		put(&adreno_rscc, "override_start_addr", RSCC_OVERRIDE_START_ADDR, 0);
		put(&adreno_rscc, "pdc_seq_start_addr", RSCC_PDC_SEQ_START_ADDR, 0x4520);
		put(&adreno_rscc, "pdc_match_value_lo", RSCC_PDC_MATCH_VALUE_LO, 0x4510);
		put(&adreno_rscc, "pdc_match_value_hi", RSCC_PDC_MATCH_VALUE_HI, 0x4514);
		for (unsigned i = 0; i < 5; i++) {
			put(&adreno_rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i, program[i]);
		}
		get(&adreno_rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
	}

programmed:
	announce("ask the GMU to start its message queues");
	put(&adreno_gmu, "hfi_ctrl_init", GMU_HFI_CTRL_INIT, 1);
	if (!wait_for(&adreno_gmu, GMU_HFI_CTRL_STATUS, 1, 1, 500)) {
		get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
		get(&adreno_gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
		adreno_space_faulted(&adreno_gmu_space);
		step_say("the GMU does not start its message queues\n");
		return false;
	}
	get(&adreno_gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&adreno_gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	adreno_is.gmu_talking = true;
	step_say("THE GMU'S MESSAGE QUEUES ARE UP\n");
	return !adreno_space_faulted(&adreno_gmu_space);
}

/* ---- step 17: talk to the GMU; the 3D core powered ---------------------------------------------------------- */

/*
 * A message is words: the first says which (bits 7:0), how many words (15:8), a request or an
 * answer (19:16), and a number (31:20) that the answer repeats in its second word; the third word
 * of an answer is the GMU's verdict, 0 for done. Vendor's adreno_a6xx_hfi.c, Linux a6xx_hfi.c.
 */
#define HFI_BW_TABLE            3
#define HFI_PERF_TABLE          4
#define HFI_START               10
#define HFI_CORE_FW_START       14
#define HFI_GX_BW_PERF_VOTE     30
#define HFI_PREPARE_SLUMBER     33
#define HFI_ERROR               100
#define HFI_ANSWER              1               /* in bits 19:16 */
#define HFI_NO_INDEX            0xff

struct hfi_perf_table {
	uint32_t header, gpu_levels, gmu_levels;
	struct {
		uint32_t vote, acd, khz;
	} gpu[16];
	struct {
		uint32_t vote, khz;
	} gmu[4];
};
struct hfi_perf_table_v1 {
	uint32_t header, gpu_levels, gmu_levels;
	struct {
		uint32_t vote, khz;
	} gpu[16];
	struct {
		uint32_t vote, khz;
	} gmu[4];
};
struct hfi_bw_table {
	uint32_t header, levels, cnoc_commands, ddr_commands, cnoc_wait, ddr_wait;
	uint32_t cnoc_address[6], cnoc_data[2][6], ddr_address[8], ddr_data[16][8];
};

static uint32_t hfi_number, hfi_last_payload;
static bool post_mortem_done;

/* Everything waiting in a queue of the GMU's; true if the answer to the message numbered `number` was among it. */
static bool
hfi_receive(unsigned which, uint32_t number, uint32_t *verdict)
{
	volatile struct hfi_queue *queue = &hfi->queue[which];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(which));
	bool answered = false;

	/*
	 * (at most as many messages as the queue holds: the write index is the GMU's, in memory it writes, and one that is not
	 * where a message ends -- of firmware that does not round to four words, or of a GMU that has gone wrong -- would
	 * never be reached)
	 */
	for (unsigned taken = 0; queue->read != queue->write; taken++) {
		uint32_t message[8] = { 0 }, at = queue->read % HFI_QUEUE_WORDS, words = data[at] >> 8 & 0xff;

		if (taken >= HFI_QUEUE_WORDS / 4) {
			step_say("the GMU's queue %u does not end where it says (read %u, written %u): no more read of it\n",
			    which, queue->read, queue->write);
			break;
		}

		for (uint32_t i = 0; i < words; i++) {
			if (i < 8) {
				message[i] = data[at];
			}
			at = (at + 1) % HFI_QUEUE_WORDS;
		}
		if (adreno_legacy_gmu()) {
			queue->read = at % HFI_QUEUE_WORDS;
		} else {
			queue->read = (at + 3) / 4 * 4 % HFI_QUEUE_WORDS;
		}
		if ((message[0] >> 16 & 0xf) == (adreno_legacy_gmu() ? 2u : HFI_ANSWER) && message[1] >> 20 == number) {
			/* (fewer than three words hold no verdict: the 0 in its place would be ours, not the GMU's yes) */
			*verdict = words >= 3 ? message[2] : ~0u;
			hfi_last_payload = words >= 4 ? message[3] : 0;
			answered = true;
		} else {
			if ((message[0] & 0xff) == HFI_ERROR) {         /* vendor's adreno_a6xx_receive_err_req */
				/* (the GMU's bytes, not text of ours: what is not printable goes into the log as '?') */
				char text[21];

				step_say("THE GMU REPORTS AN ERROR: %u, %u, \"%s\"\n", message[1] >> 16, message[1] & 0xffff,
				    darwin_printable(text, sizeof(text), &message[2], sizeof(text) - 1));
			} else {
				step_say("the GMU says (queue %u, %u words): %#x %#x %#x %#x %#x %#x\n", which, words, message[0],
				    message[1], message[2], message[3], message[4], message[5]);
			}
		}
		if (words == 0) {
			break;
		}
	}
	return answered;
}

/* A word of the GMU's own data, by the GMU's address for it; only what lies in memory of ours. */
static uint32_t
gmu_data(uint32_t address)
{
	for (unsigned i = 0; i < gmu_block_count; i++) {
		if (address - (uint32_t)gmu_blocks[i].address < gmu_blocks[i].size - 3) {
			vm_offset_t at = gmu_blocks[i].memory + (address - (uint32_t)gmu_blocks[i].address);

			adreno_to_memory(at, 4);               /* what the GMU wrote, not what our cache remembers */
			return *(volatile uint32_t *)at;
		}
	}
	return 0xdeadbeef;
}

/*
 * What can be seen of a GMU that has stopped answering: the tail of its log (16 bytes an event:
 * which, the crystal's counter, two values; the firmware's function at 0x1a98; where it writes
 * next is in pwr_col_cp_resp), its record of what it was asked for and what it has (firmware
 * 1.8's data at 0x108454: +0x28 is what is in flight, +0x40.. what is in force), its RPMh
 * channel, and the 3D core's switch and PLLs, which only the GMU's firmware writes.
 */
#define GMU_STATE_ADDRESS       0x108454

static void
gmu_post_mortem(void)
{
	uint32_t next = rd(adreno_gmu.base + GMU_PWR_COL_CP_RESP) & 0xffff, entries = GMU_LOG_SIZE / 16;
	const volatile uint32_t *log = (const volatile uint32_t *)gmu_log.memory;

	adreno_to_memory(gmu_log.memory, GMU_LOG_SIZE);
	step_say("the GMU's log (event, time, two values), %u events in, the last 40:\n", next);
	for (uint32_t i = next > 40 ? next - 40 : 0; i < next && i + 4 <= entries; i += 4) {
		step_say("  %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", log[4 * i], log[4 * i + 1], log[4 * i + 2],
		    log[4 * i + 3], log[4 * i + 4], log[4 * i + 5], log[4 * i + 6], log[4 * i + 7], log[4 * i + 8],
		    log[4 * i + 9], log[4 * i + 10], log[4 * i + 11], log[4 * i + 12], log[4 * i + 13], log[4 * i + 14],
		    log[4 * i + 15]);
	}
	for (uint32_t i = 0; i < 24; i += 8) {
		step_say("the GMU's state +%#x: %x %x %x %x %x %x %x %x\n", 4 * i, gmu_data(GMU_STATE_ADDRESS + 4 * i),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 4), gmu_data(GMU_STATE_ADDRESS + 4 * i + 8),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 12), gmu_data(GMU_STATE_ADDRESS + 4 * i + 16),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 20), gmu_data(GMU_STATE_ADDRESS + 4 * i + 24),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 28));
	}
	rscc_show();
	get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&adreno_gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	get(&adreno_gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	get(&adreno_gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	get(&adreno_gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	get(&adreno_gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	get(&adreno_gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&adreno_gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&adreno_gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
}

/* Send a message whose first word is yet to be made and wait for the GMU's verdict on it. */
static bool
adreno_hfi_send(const char *what, uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue = &hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	hfi_last_payload = 0;
	step_say("about to send the GMU %s: message %u, %u words, number %u\n", what, id, words, number);
	step_did("sent the GMU message %u (%s)", id, what);
	hold(true);
	{
		uint32_t count = adreno_legacy_gmu() ? words : (words + 3) / 4 * 4;

		for (uint32_t i = 0; i < count; i++) {
			data[at] = i < words ? message[i] : 0xfafafafa;
			at = (at + 1) % HFI_QUEUE_WORDS;
		}
	}
	queue->write = at;
	darwin_barrier();
	wr(adreno_gmu.base + GMU_HOST2GMU_INTR_SET, 1);
	for (int i = 0; i < 10000 && !answered; i++) {
		sleep_us(100);
		waiting = rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO);
		if (waiting & 1) {
			wr(adreno_gmu.base + GMU_GMU2HOST_INTR_CLR, 1);
			answered = hfi_receive(1, number, &verdict);
		}
		if (rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT) & GMU_FAILED) {
			break;
		}
	}
	hfi_receive(2, ~0u, &waiting);
	if (!answered || verdict != 0) {
		step_say("the GMU %s (%#x) to %s; fw_init_result %#x, gmu2host_intr_info %#x\n",
		    answered ? "says no" : "does not answer", verdict, what, rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT),
		    rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO));
		adreno_space_faulted(&adreno_gmu_space);
		if (!post_mortem_done) {
			post_mortem_done = true;
			gmu_post_mortem();
		}
		return false;
	}
	step_say("the GMU accepts %s\n", what);
	return true;
}

/*
 * A vote for a level of a supply: the level, its place in RPMh's list for the rail, and the place
 * of the level the memories' rail must have with it (vendor's setup_volt_dependency_tbl).
 */
static bool
rail_vote(uint32_t level, const uint16_t *rail, unsigned rail_levels, const uint16_t *mx, unsigned mx_levels, uint32_t *vote)
{
	unsigned at, with = 0;

	for (at = 0; at < rail_levels && rail[at] < level; at++) {
	}
	if (at == rail_levels || mx_levels == 0) {
		return false;
	}
	while (with + 1 < mx_levels && mx[with] < rail[at]) {
		with++;
	}
	*vote = (uint32_t)rail[at] << 16 | with << 8 | at;
	return true;
}

/* dt: kgsl_3d0_reg_memory: the 3D core's registers; a6xx.xml counts in words */
struct block adreno_core = { "gpu", 0, 0x40000 };                        /* soc: adreno { } gpu */

uint32_t adreno_core_khz;               /* the 3D core's speed, as asked of the GMU */

/*
 * What the vendor's driver sends at this point (a6xx_hfi_start; Linux the same with fewer
 * levels): the table of speeds of the 3D core with the supply level each needs -- those the part's
 * speed bin may have (dt: qcom,gpu-pwrlevel-bins; on the first phone, bin 117: 315, 450, 550 MHz at
 * "levels" 64, 128, 192, and that is the most of it) -- and of the GMU itself; the table of bus bandwidth votes, of which Linux gets by with the one for "off"
 * (a6xx_hfi.c: adreno_7c3_build_bw_table); "start"; and the speed wanted now. Then the request
 * to keep the 3D core powered while we use it (a6xx_gmu_oob_set), and its registers can be read.
 */
bool
adreno_step_core_power(void)
{
	const struct adreno_speed *speeds;
	static struct hfi_perf_table perf;
	static struct hfi_perf_table_v1 perf1;
	static struct hfi_bw_table bw;
	uint32_t core_start[2] = { 0, 0 }, start[1] = { 0 }, vote[4] = { 0, 1, 3, HFI_NO_INDEX }, granted = 0, speed = 0;
	uint16_t gfx[16], cx[16], mx[16];
	unsigned gfx_levels, cx_levels, mx_levels;
	const bool legacy = adreno_legacy_gmu();

	if (adreno_profile == NULL) {
		return false;           /* (the driver does not start without one: darwin_adreno_init) */
	}
	speeds = adreno_profile->speeds;

	if (!adreno_cx_ready() || !adreno_is.gmu_talking) {
		return false;
	}
	if (!adreno_rpmh_resource("gfx.lvl", gfx, &gfx_levels) || !adreno_rpmh_resource("cx.lvl", cx, &cx_levels) ||
	    !adreno_rpmh_resource("mx.lvl", mx, &mx_levels)) {
		step_say("RPMh's list lacks one of the rails\n");
		return false;
	}
	vote[2] = adreno_speed_for_bin(adreno_profile, adreno_speed_bin);
	{
		const uint32_t levels = adreno_profile->speed_bin_count != 0 ? vote[2] + 1 : adreno_profile->speed_count;

		if (legacy) {
			perf1.gpu_levels = levels;
		} else {
			perf.gpu_levels = levels;
		}
		step_say("speed bin %u: %u speeds, up to %u MHz\n", adreno_speed_bin, levels - 1, speeds[levels - 1].khz / 1000);
		for (unsigned i = 0; i < levels; i++) {
			uint32_t v;

			if (!rail_vote(speeds[i].level, gfx, gfx_levels, mx, mx_levels, &v)) {
				step_say("RPMh has no level %u for the 3D core's rail\n", speeds[i].level);
				return false;
			}
			if (legacy) {
				perf1.gpu[i].vote = v;
				perf1.gpu[i].khz = speeds[i].khz;
			} else {
				perf.gpu[i].vote = v;
				perf.gpu[i].acd = 0xffffffff;           /* no adaptive clocking */
				perf.gpu[i].khz = speeds[i].khz;
			}
		}
	}
	{
		uint32_t cv0, cv48;

		if (!rail_vote(0, cx, cx_levels, mx, mx_levels, &cv0) ||
		    !rail_vote(48, cx, cx_levels, mx, mx_levels, &cv48)) {  /* "minimum SVS", the vendor's choice */
			return false;
		}
		if (legacy) {
			perf1.gmu_levels = 2;
			perf1.gmu[0].vote = cv0;
			perf1.gmu[0].khz = 0;
			perf1.gmu[1].vote = cv48;
			perf1.gmu[1].khz = 200000;
		} else {
			perf.gmu_levels = 2;
			perf.gmu[0].vote = cv0;
			perf.gmu[0].khz = 0;
			perf.gmu[1].vote = cv48;
			perf.gmu[1].khz = 200000;
		}
	}
	if (legacy) {
		step_say("legacy votes: 3D core default %#x, GMU %#x %#x\n", perf1.gpu[vote[2]].vote,
		    perf1.gmu[0].vote, perf1.gmu[1].vote);
	} else {
		step_say("votes: 3D core %#x %#x %#x %#x, GMU %#x %#x\n", perf.gpu[0].vote, perf.gpu[1].vote, perf.gpu[2].vote,
		    perf.gpu[3].vote, perf.gmu[0].vote, perf.gmu[1].vote);
	}

	if (legacy) {
		/* a618_build_bw_table: fixed votes; the 618 GMU does not scale the bus */
		bw.levels = 1;
		bw.ddr_commands = 3;
		bw.ddr_wait = 1;
		bw.ddr_address[0] = 0x50000;
		bw.ddr_address[1] = 0x5003c;
		bw.ddr_address[2] = 0x5000c;
		bw.ddr_data[0][0] = bw.ddr_data[0][1] = bw.ddr_data[0][2] = 0x40000000;
		bw.cnoc_commands = 1;
		bw.cnoc_wait = 1;
		bw.cnoc_address[0] = 0x5007c;
		bw.cnoc_data[0][0] = 0x40000000;
		bw.cnoc_data[1][0] = 0x60000001;
	} else {
		bw.levels = 1;
		bw.ddr_commands = 3;
		bw.ddr_wait = 7;
		bw.ddr_address[0] = adreno_rpmh_resource("SH0", NULL, NULL);
		bw.ddr_address[1] = adreno_rpmh_resource("MC0", NULL, NULL);
		bw.ddr_address[2] = adreno_rpmh_resource("ACV", NULL, NULL);
		bw.ddr_data[0][0] = bw.ddr_data[0][1] = bw.ddr_data[0][2] = 0x40000000;
		bw.cnoc_commands = 1;
		bw.cnoc_wait = 1;
		bw.cnoc_address[0] = adreno_rpmh_resource("CN0", NULL, NULL);
		bw.cnoc_data[0][0] = 0x40000000;
		bw.cnoc_data[1][0] = 0x60000001;
		step_say("RPMh's bus resources: SH0 %#x, MC0 %#x, ACV %#x, CN0 %#x (Linux has 0x50004, 0x50000, 0x50088, "
		    "0x5006c)\n", bw.ddr_address[0], bw.ddr_address[1], bw.ddr_address[2], bw.cnoc_address[0]);
		if (bw.ddr_address[0] == 0 || bw.ddr_address[1] == 0 || bw.ddr_address[2] == 0 || bw.cnoc_address[0] == 0) {
			return false;
		}
	}

	if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 &&
	    speed < (adreno_profile->speed_bin_count != 0 ? vote[2] + 1 : adreno_profile->speed_count)) {
		vote[2] = speed;
	}
	adreno_core_khz = speeds[vote[2]].khz;
	step_say("the speed wanted: %u MHz\n", adreno_core_khz / 1000);
	if (legacy) {
		uint32_t init[5] = { 0, 0, GMU_DEBUG_ADDRESS, 0x4000, 1 };
		uint32_t fwver[2] = { 0, 0x10070000 };
		uint32_t test[2] = { 0, 0 };

		announce("send the legacy GMU its messages: init, firmware version, speed table, bus votes and test");
		if (!adreno_hfi_send("the legacy GMU init", 0, init, 5) ||
		    !adreno_hfi_send("the firmware version check", 1, fwver, 2) ||
		    !adreno_hfi_send("the table of speeds", HFI_PERF_TABLE, &perf1.header, sizeof(perf1) / 4) ||
		    !adreno_hfi_send("the table of bus votes", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4) ||
		    !adreno_hfi_send("the test message", 5, test, 2)) {
			return false;
		}
		step_say("the GMU's firmware version answer: %#x\n", hfi_last_payload);
		announce("ask the GMU for the default speed through the OOB DCVS registers");
		put(&adreno_gmu, "dcvs_ack_option", GMU_DCVS_ACK_OPTION, 0);
		put(&adreno_gmu, "dcvs_perf_setting", GMU_DCVS_PERF_SETTING, 3u << 28 | (vote[2] & 0xff));
		put(&adreno_gmu, "dcvs_bw_setting", GMU_DCVS_BW_SETTING, 0xff);
		if (!gmu_oob_set(23, 31, "dcvs")) {
			return false;
		}
		gmu_oob_clear(31);
		{
			uint32_t result = get(&adreno_gmu, "dcvs_return", GMU_DCVS_RETURN);

			if (result != 0) {
				step_say("the GMU refuses the default speed: %u\n", result);
				return false;
			}
		}
	} else {
		announce("send the GMU its tables (speeds and supply levels, bus votes), \"start\", and the speed wanted; "
		    "from here on it casts votes in RPMh by itself");
		if (!adreno_hfi_send("the table of speeds", HFI_PERF_TABLE, &perf.header, sizeof(perf) / 4) ||
		    !adreno_hfi_send("the table of bus votes", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4) ||
		    !adreno_hfi_send("\"start the core firmware\"", HFI_CORE_FW_START, core_start, 2) ||
		    !adreno_hfi_send("the speed wanted", HFI_GX_BW_PERF_VOTE, vote, 4)) {
			return false;
		}
	}

	announce("ask the GMU to power the 3D core and keep it powered");
	get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	if (legacy) {
		if (!gmu_oob_set(16, 24, "gpu")) {
			adreno_space_faulted(&adreno_gmu_space);
			return false;
		}
		adreno_is.core_on = true;
		gmu_oob_clear(30);
		for (int i = 0; i < 1000 && (rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS) & 0xc0) != 0; i++) {
			sleep_us(100);
		}
	} else {
		put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, GMU_CORE_REQUEST);
		for (int i = 0; i < 5000 && !(granted & GMU_CORE_GRANTED); i++) {
			sleep_us(100);
			granted = rd(adreno_gmu.base + GMU_GMU2HOST_INTR_INFO);
		}
		adreno_is.core_on = true;                      /* asked for, at least: to be given back */
		put(&adreno_gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, GMU_CORE_GRANTED);
	}
	get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	if ((!legacy && !(granted & GMU_CORE_GRANTED)) || (rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS) & 0xc0) != 0) {
		step_say("the GMU does not power the 3D core (gmu2host_intr_info %#x, fw_init_result %#x)\n", granted,
		    rd(adreno_gmu.base + GMU_CM3_FW_INIT_RESULT));
		adreno_space_faulted(&adreno_gmu_space);
		return false;
	}
	if (!legacy && !adreno_hfi_send("\"start\"", HFI_START, start, 1)) {
		return false;
	}
	step_say("measured: the 3D core's clock runs at %u Hz (%u MHz was asked for), the GMU's in it at %u Hz\n",
	    adreno_measure_quietly(GPUCC_DEBUG_GX_GFX3D), adreno_core_khz / 1000, adreno_measure_quietly(GPUCC_DEBUG_GX_GMU));

	announce("read registers of the 3D core itself: the first time it has power");
	get(&adreno_core, "rbbm_status", RBBM_STATUS);
	get(&adreno_core, "rbbm_int_0_status", RBBM_INT_0_STATUS);
	get(&adreno_core, "rbbm_clock_cntl", RBBM_CLOCK_CNTL);
	get(&adreno_core, "cp_rb_base", CP_RB_BASE);
	step_say("THE 3D CORE HAS POWER AND ANSWERS\n");
	return !adreno_space_faulted(&adreno_gmu_space);
}

/*
 * The 3D core's own power switch is the GMU's to operate. Where the GMU is gone and has left it
 * on (it is in reset; it did not answer when told to slumber), the switch is turned off from
 * here (vendor's a6xx_gmu_suspend): a core that keeps its power while the rest of the block
 * loses it is found by the next start as the last one left it, in the middle of things.
 */
static void
gx_off(void)
{
	uint32_t gx = get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);

	if (gx & GDSC_POWER_ON) {
		put(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx | GDSC_SW_COLLAPSE);
		wait_for(&adreno_gpucc, GPUCC_GX_GDSCR, GDSC_POWER_ON, 0, 100);
		get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	}
}

/*
 * The GMU's channel to RPMh handed over to the always-on sequencer, which drops the GMU's votes (the vendor's
 * a6xx_rscc_sleep_sequence). Nothing is asked of a channel step 16 has not set up.
 */
void
adreno_gmu_rpmh_sleep(void)
{
	if (rd(adreno_rscc.base + RSCC_SEQ_MEM_0_DRV0) != (adreno_legacy_gmu() ? 0xa7a506a0u : RSCC_SEQUENCE_FIRST)) {
		return;
	}
	put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
	if (!wait_for(&adreno_rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100)) {
		step_say("the GMU's RPMh channel does not go to sleep\n");
	}
	get(&adreno_rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	put(&adreno_gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
}

/* The 3D core given back, the GMU told to drop what it holds for it, and the GMU's processor into reset: as far as each of them is up. */
void
adreno_gmu_slumber(void)
{
	uint32_t slumber[3] = { 0, 0, 0 };
	const bool legacy = adreno_legacy_gmu();

	if (adreno_is.core_on) {
		if (legacy) {
			put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << 24);     /* release OOB GPU */
			if (adreno_is.gmu_talking) {
				uint32_t idle = 0, sptp = 0;

				for (int i = 0; i < 2000; i++) {
					idle = rd(adreno_gmu.base + GMU_RPMH_POWER_STATE);
					sptp = rd(adreno_gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS);
					if (idle == 3 && (sptp & 0xc0) == 0xc0) break;
					sleep_us(100);
				}
				step_say("the GMU before slumber: RPMH power state %#x (3: IFPC), the 3D core's power and clock "
				    "off: %#x\n", idle, sptp & 0xc0);
			}
		} else {
			put(&adreno_gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << 31);
		}
		adreno_is.core_on = false;
	}
	if (adreno_is.gmu_talking) {
		if (legacy) {
			uint32_t state = 0;

			put(&adreno_gmu, "power_counter_enable", GMU_CX_GMU_POWER_COUNTER_ENABLE, 0);
			put(&adreno_gmu, "boot_slumber_option", GMU_BOOT_SLUMBER_OPTION, 1);
			if (gmu_oob_set(22, 30, "boot_slumber")) {
				gmu_oob_clear(30);
				for (int i = 0; i < 3000 && state != 0x0f; i++) {
					sleep_us(100);
					state = rd(adreno_gmu.base + GMU_RPMH_POWER_STATE);
				}
				get(&adreno_gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
				if (state != 0x0f) {
					step_say("the GMU did not go into slumber (RPMH power state %#x)\n", state);
				}
			}
			put(&adreno_gmu, "ao_ahb_fence_ctrl", GMU_AO_AHB_FENCE_CTRL, 0);
			if (!wait_for(&adreno_gmu, GMU_AO_GPU_CX_BUSY_STATUS, 1u << 23, 0, 100)) {
				get(&adreno_gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
			}
		} else {
			adreno_hfi_send("\"slumber\"", HFI_PREPARE_SLUMBER, slumber, 3);
			if (!wait_for(&adreno_gmu, GMU_AO_GPU_CX_BUSY_STATUS, 1u << 23, 0, 100)) {
				get(&adreno_gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
			}
		}
		get(&adreno_gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
		get(&adreno_gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
		adreno_is.gmu_talking = false;
	}
	if (adreno_is.gmu_running) {
		put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
		adreno_is.gmu_running = false;
		gx_off();                               /* (a GMU that has slumbered has done it itself) */
		adreno_is.core_running = false;                      /* (no register of the 3D core is to be reached from here on) */
	}
}

/* The same for the GMU an earlier kernel left running, which does not talk to this one: what the stop of the GPU takes down of it. */
void
adreno_gmu_stale_stop(void)
{
	need(&adreno_gmu);
	need(&adreno_rscc);
	put(&adreno_gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	gx_off();
	if (!(rd(adreno_rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP)) {
		adreno_gmu_rpmh_sleep();
	}
}
