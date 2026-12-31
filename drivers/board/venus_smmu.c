/*
 * The Venue SMMU address spaces and the apps-SMMU context banks (taken from the port's sm7150_mpss.c):
 * the video engine's stream groups (0x1080 mask 0x60) and their own IOVA, page tables in low DMA memory.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <machine/machine_routines.h>
#include <vm/memory_types.h>
#include "board.h"
#include "mmio.h"
#include "log.h"
#include "time.h"

#define ev(...) hakios_say(__VA_ARGS__)
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);

#define APPS_SMMU       0x15000000ull
#define APPS_SMMU_SIZE  0x10000u

#define CB_SCTLR        0x00
#define CB_TCR2         0x10
#define CB_TTBR0        0x20
#define CB_TTBR1        0x28
#define CB_TCR          0x30
#define CB_MAIR0        0x38
#define CB_MAIR1        0x3c
#define CB_FSR          0x58
#define CB_TLBIALL      0x618
#define CB_TLBSYNC      0x7f0
#define CB_TLBSTATUS    0x7f4

static volatile uint32_t *g_smmu;
static int g_smmu_bank = -1;
static volatile uint64_t *g_smmu_tab;           /* the bank's four 4 KiB tables: +0 identity L1, +0x1000 L0, +0x2000 sink L1, +0x3000 sink L2 */
static uint64_t g_smmu_tab_pa;
static uint8_t *g_sink;                         /* 2 MiB of host memory standing in for whatever the firmware writes to */
static uint64_t g_sink_pa, g_sink_far;

static uint64_t
smmu_rd64(uint32_t off)
{
	return g_smmu[off / 4] | ((uint64_t)g_smmu[off / 4 + 1] << 32);
}

static void
smmu_wr(uint32_t off, uint32_t v)
{
	g_smmu[off / 4] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static bool
wlfw_smmu_bank_setup(uint32_t page, uint32_t cbo, uint32_t cb, uint32_t pasize, uint64_t table_pa)
{
	uint64_t ttbr0 = table_pa | ((uint64_t)cb << 48);
	uint32_t sctlr = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 12);      /* M TRE AFE CFRE ASIDPNE */
	bool ok;

	smmu_wr(cbo + CB_SCTLR, 0);
	smmu_wr(page + 0x800 + 4 * cb, 1u);                                             /* CBA2R: VA64 */
	smmu_wr(page + 4 * cb, (1u << 16) | (3u << 8) | (0xfu << 12));                  /* CBAR: stage 1, S2 bypass */
	smmu_wr(cbo + CB_TCR2, (pasize & 7u) | (7u << 15));
	smmu_wr(cbo + CB_TTBR0, (uint32_t)ttbr0);
	smmu_wr(cbo + CB_TTBR0 + 4, (uint32_t)(ttbr0 >> 32));
	smmu_wr(cbo + CB_TTBR1, 0);
	smmu_wr(cbo + CB_TTBR1 + 4, 0);
	smmu_wr(cbo + CB_TCR, 16u | (1u << 23));                                        /* T0SZ 16 (48 bits), 4K, non-cacheable walks, EPD1 */
	smmu_wr(cbo + CB_MAIR0, 0x44u);                                                 /* attr 0: normal non-cacheable */
	smmu_wr(cbo + CB_MAIR1, 0);
	smmu_wr(cbo + CB_FSR, g_smmu[(cbo + CB_FSR) / 4]);
	smmu_wr(cbo + CB_TLBIALL, 0);
	smmu_wr(cbo + CB_TLBSYNC, 0);
	for (int i = 0; i < 1000 && (g_smmu[(cbo + CB_TLBSTATUS) / 4] & 1u); i++) {
		sleep_ms(1);
	}
	smmu_wr(cbo + CB_SCTLR, sctlr);
	ok = smmu_rd64(cbo + CB_TTBR0) == ttbr0 && (g_smmu[(cbo + CB_SCTLR) / 4] & 1u) && (g_smmu[(cbo + CB_TCR) / 4] & 0x3fu) == 16u;
	ev("WLAN SMMU: bank %u CBAR %#x TCR %#x TTBR0 %#llx SCTLR %#x: %s", cb, g_smmu[(page + 4 * cb) / 4], g_smmu[(cbo + CB_TCR) / 4],
	    smmu_rd64(cbo + CB_TTBR0), g_smmu[(cbo + CB_SCTLR) / 4], ok ? "taken" : "NOT taken");
	if (!ok) {
		smmu_wr(cbo + CB_SCTLR, 0);
	}
	return ok;
}

/*
 * An address space of a device's own (the video engine): a translating bank, a masked SMR per (sid, mask) group pointing
 * at it, and page tables for `size' bytes of IOVA from `iova' (2 MiB aligned, inside one 1 GiB stretch below 4 GiB). The
 * tables live in the loader's write-combined memory below 4 GiB (hakios_lowdma_take): the bank walks them non-cacheable,
 * so a page mapped or unmapped needs no cache maintenance, only the bank's TLB invalidated. Pages are mapped and unmapped
 * later, while the device runs. A group overlapping a valid SMR of someone else's is refused (a double match faults).
 */
struct hakios_smmu_space {
	int bank;
	uint32_t cbo;
	uint64_t iova, size;
	volatile uint64_t *l3;          /* the L3 tables, back to back: entry (iova - space iova) >> 12 */
};

extern uint64_t hakios_lowdma_take(size_t bytes, uint8_t **virt);      /* MiniIOSurface.cpp */

static void
smmu_space_tlb(const struct hakios_smmu_space *sp)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	smmu_wr(sp->cbo + CB_TLBIALL, 0);
	smmu_wr(sp->cbo + CB_TLBSYNC, 0);
	for (int i = 0; i < 100000 && (g_smmu[(sp->cbo + CB_TLBSTATUS) / 4] & 1u); i++) {
		delay(1);
	}
}

struct hakios_smmu_space *hakios_sm7150_smmu_space(const uint32_t *sids, const uint32_t *masks, unsigned n, uint64_t iova,
    uint64_t size);
struct hakios_smmu_space *
hakios_sm7150_smmu_space(const uint32_t *sids, const uint32_t *masks, unsigned n, uint64_t iova, uint64_t size)
{
	static struct hakios_smmu_space spaces[2];
	static unsigned made;
	struct hakios_smmu_space *sp;
	uint32_t idr0, idr1, idr2, nsmr, ncb, page, cb_base, pasize, smr_for[8];
	uint8_t used[128] = { 0 }, taken_smr[128] = { 0 };
	uint32_t l3n = (uint32_t)(size >> 21);
	volatile uint64_t *t;
	uint8_t *virt = NULL;
	uint64_t pt_pa;
	unsigned tries = 0;
	int cb = -1;

	if (made >= 2 || n == 0 || n > 8 || size == 0 || ((iova | size) & 0x1fffff) != 0 || iova + size > (1ull << 32) ||
	    (iova >> 30) != ((iova + size - 1) >> 30)) {
		return NULL;
	}
	if (g_smmu == NULL) {
		g_smmu = (volatile uint32_t *)ml_io_map_unmappable(APPS_SMMU, 0x100000, VM_WIMG_IO);
		if (g_smmu == NULL) {
			return NULL;
		}
	}
	idr0 = g_smmu[0x20 / 4];
	idr1 = g_smmu[0x24 / 4];
	idr2 = g_smmu[0x28 / 4];
	nsmr = MIN(idr0 & 0xffu, 128u);
	ncb = MIN(idr1 & 0xffu, 128u);
	page = (idr1 >> 31) ? 0x10000 : 0x1000;
	cb_base = (1u << (((idr1 >> 28) & 7u) + 1u)) * page;
	pasize = MIN((idr2 >> 4) & 0xfu, 2u);
	for (unsigned k = 0; k < n; k++) {
		uint32_t id = sids[k] & 0x7fffu, mk = masks[k] & 0x7fffu, free_i = ~0u;

		smr_for[k] = ~0u;
		for (uint32_t i = 0; i < nsmr; i++) {
			uint32_t smr = g_smmu[(0x800 + 4 * i) / 4], s2cr = g_smmu[(0xc00 + 4 * i) / 4];

			if (!(smr & (1u << 31))) {
				if (free_i == ~0u && !taken_smr[i]) {
					free_i = i;
				}
				continue;
			}
			if (((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < 128) {
				used[s2cr & 0xffu] = 1;
			}
			if ((((id ^ smr) & ~(mk | (smr >> 16))) & 0x7fffu) == 0) {
				ev("SMMU space: group %#x/%#x overlaps smr%u %#x: refused", id, mk, i, smr);
				return NULL;
			}
		}
		if (free_i == ~0u) {
			ev("SMMU space: no free SMR for %#x/%#x", id, mk);
			return NULL;
		}
		smr_for[k] = free_i;
		taken_smr[free_i] = 1;
	}
	/* L0, L1, L2 and the L3 tables, 4 KiB each, back to back */
	pt_pa = hakios_lowdma_take((size_t)(3 + l3n) * 0x1000, &virt);
	if (pt_pa == 0 || (pt_pa & 0xfff) != 0) {
		ev("SMMU space: no low memory for %u tables", 3 + l3n);
		return NULL;
	}
	t = (volatile uint64_t *)virt;
	for (uint32_t i = 0; i < (3 + l3n) * 512; i++) {
		t[i] = 0;
	}
	t[(iova >> 39) & 511] = (pt_pa + 0x1000) | 3;
	t[512 + ((iova >> 30) & 511)] = (pt_pa + 0x2000) | 3;
	for (uint32_t l = 0; l < l3n; l++) {
		t[1024 + ((iova >> 21) & 511) + l] = (pt_pa + 0x3000 + 0x1000ull * l) | 3;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (int b = (int)ncb - 1; b >= 0 && tries < 3; b--) {
		uint32_t cbo = cb_base + (uint32_t)b * page;

		if (used[b] || b == g_smmu_bank || cbo + page > 0x100000 || (g_smmu[(cbo + CB_SCTLR) / 4] & 1u)) {
			continue;
		}
		tries++;
		if (wlfw_smmu_bank_setup(page, cbo, (uint32_t)b, pasize, pt_pa)) {
			cb = b;
			break;
		}
	}
	if (cb < 0) {
		ev("SMMU space: no context bank taken");
		return NULL;
	}
	sp = &spaces[made++];
	sp->bank = cb;
	sp->cbo = cb_base + (uint32_t)cb * page;
	sp->iova = iova;
	sp->size = size;
	sp->l3 = t + 1536;
	for (unsigned k = 0; k < n; k++) {
		uint32_t i = smr_for[k], want = (1u << 31) | ((masks[k] & 0x7fffu) << 16) | (sids[k] & 0x7fffu);

		smmu_wr(0xc00 + 4 * i, (uint32_t)cb);                                   /* S2CR: translate, bank */
		smmu_wr(0x800 + 4 * i, want);                                           /* SMR: valid, masked */
		ev("SMMU space: %#x/%#x -> smr%u %#x s2cr %#x (bank %d), iova %#llx+%#llx", sids[k], masks[k], i,
		    g_smmu[(0x800 + 4 * i) / 4], g_smmu[(0xc00 + 4 * i) / 4], cb, iova, size);
	}
	return sp;
}

/* `bytes' of physical memory at `pa' shown at `iova' (pages); false outside the space */
bool hakios_sm7150_smmu_space_map(struct hakios_smmu_space *sp, uint64_t iova, uint64_t pa, uint64_t bytes);
bool
hakios_sm7150_smmu_space_map(struct hakios_smmu_space *sp, uint64_t iova, uint64_t pa, uint64_t bytes)
{
	if (sp == NULL || ((iova | pa | bytes) & 0xfff) != 0 || iova < sp->iova || iova + bytes > sp->iova + sp->size) {
		return false;
	}
	for (uint64_t o = 0; o < bytes; o += 0x1000) {
		sp->l3[(iova - sp->iova + o) >> 12] = (pa + o) | (1u << 10) | (2u << 8) | (1u << 6) | 3u;
	}
	smmu_space_tlb(sp);
	return true;
}

void hakios_sm7150_smmu_space_unmap(struct hakios_smmu_space *sp, uint64_t iova, uint64_t bytes);
void
hakios_sm7150_smmu_space_unmap(struct hakios_smmu_space *sp, uint64_t iova, uint64_t bytes)
{
	if (sp == NULL || ((iova | bytes) & 0xfff) != 0 || iova < sp->iova || iova + bytes > sp->iova + sp->size) {
		return;
	}
	for (uint64_t o = 0; o < bytes; o += 0x1000) {
		sp->l3[(iova - sp->iova + o) >> 12] = 0;
	}
	smmu_space_tlb(sp);
}

/* the context bank a space got (the choice is printed by the caller: it must not collide with GPU/ADSP/Wi-Fi/camera) */
int hakios_sm7150_smmu_space_bank(const struct hakios_smmu_space *sp);
int
hakios_sm7150_smmu_space_bank(const struct hakios_smmu_space *sp)
{
	return sp != NULL ? sp->bank : -1;
}

/*
 * The same without the TLB invalidation, for many runs at a time (a surface's scattered pages): `pa' ~0 clears the
 * entries. hakios_sm7150_smmu_space_sync() after the last: the entries are seen, and a cleared one's old translation
 * is gone. (A new entry where there was none needs no invalidation; the sync is for the clears and the barrier.)
 */
bool hakios_sm7150_smmu_space_set(struct hakios_smmu_space *sp, uint64_t iova, uint64_t pa, uint64_t bytes);
bool
hakios_sm7150_smmu_space_set(struct hakios_smmu_space *sp, uint64_t iova, uint64_t pa, uint64_t bytes)
{
	bool clear = pa == ~0ull;

	if (sp == NULL || ((iova | (clear ? 0 : pa) | bytes) & 0xfff) != 0 || iova < sp->iova ||
	    iova + bytes > sp->iova + sp->size) {
		return false;
	}
	for (uint64_t o = 0; o < bytes; o += 0x1000) {
		sp->l3[(iova - sp->iova + o) >> 12] = clear ? 0 : (pa + o) | (1u << 10) | (2u << 8) | (1u << 6) | 3u;
	}
	return true;
}

void hakios_sm7150_smmu_space_sync(struct hakios_smmu_space *sp);
void
hakios_sm7150_smmu_space_sync(struct hakios_smmu_space *sp)
{
	if (sp != NULL) {
		smmu_space_tlb(sp);
	}
}

/* the space's fault status and address; the global fault status and syndrome */
void hakios_sm7150_smmu_space_fault(const struct hakios_smmu_space *sp, uint32_t *fsr, uint64_t *far, uint32_t *gfsr,
    uint32_t *gfsynr1);
void
hakios_sm7150_smmu_space_fault(const struct hakios_smmu_space *sp, uint32_t *fsr, uint64_t *far, uint32_t *gfsr,
    uint32_t *gfsynr1)
{
	*fsr = sp != NULL ? g_smmu[(sp->cbo + CB_FSR) / 4] : 0;
	*far = sp != NULL ? smmu_rd64(sp->cbo + 0x60) : 0;
	*gfsr = g_smmu != NULL ? g_smmu[0x48 / 4] : 0;
	*gfsynr1 = g_smmu != NULL ? g_smmu[0x54 / 4] : 0;
}


