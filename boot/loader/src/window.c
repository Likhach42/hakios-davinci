/* Part of the loader (included by loader.c, not compiled alone): the kernel's memory: the firmware's map and the block chosen from it. */
/* ------------------------------------------------------------------------ */
/* Running the kernel                                                       */

static efi_gop *GOP;
/* The display handed to the kernel: the firmware's, or one we set up ourselves (QEMU). base 0 = none. */
static struct {
	uint64_t base;
	uint32_t width, height, stride;
} SCREEN;
static uint64_t win_base, win_size; /* XNU's physical memory window, claimed once */
static uint64_t resident_rd_size;   /* root image kept at win_base + RESIDENT_RD_OFFSET, 0 if none */
static uint64_t download_ramdisk_patch; /* "oem ramdisk patch": where the next download goes in it */
#define RAMDISK_CRC_CHUNK (256ULL << 20)
static char last_result[64] = "idle";

/* "getvar result": what the last command that runs the kernel came to, WHAT A (decimal) B (hex), at most 63 letters */
static void
set_result(const char *what, uint64_t a, uint64_t b)
{
	format_into(last_result, sizeof(last_result), "%s %d %x", what, a, b);
}

/* Every range of the firmware's memory map of 1 MB or more, and the total of each type. */
static void
print_memory_map(void)
{
	static uint8_t map_buf[65536] __attribute__((aligned(16)));    /* (read as efi_memory_descriptor) */
	uint64_t map_size = sizeof(map_buf), map_key, desc_size, totals[16];
	uint32_t desc_ver;

	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return;
	}
	memset(totals, 0, sizeof(totals));
	print("memory map (type 7 = free, 1/2 = loader, 3/4 = boot services, 5/6 = runtime, 0 = reserved):\n");
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);

		if (d->type < 16) {
			totals[d->type] += d->pages << 12;
		}
		if (d->pages >= 256) {
			print("  %x - %x  type %d  %d MB\n", d->phys_start, d->phys_start + (d->pages << 12), (uint64_t)d->type,
			    d->pages >> 8);
		}
	}
	for (int t = 0; t < 16; t++) {
		if (totals[t] != 0) {
			print("  total of type %d: %d MB\n", (uint64_t)t, totals[t] >> 20);
		}
	}
}

#define LOW_DMA_SIZE        0x8000000ULL    /* 128 MB: the sound (64 KiB), the Wi-Fi chip's firmware, its memory and rings, the driver's buffers (124 MB from 4 MB on; 60 ran out before the first receive buffers: run wifi22) */
static uint64_t low_dma;
static int win_uses_gap;                    /* the window crosses small UEFI descriptors not claimed from the firmware */
static uint8_t boot_map[65536];             /* the map as it was when the window was claimed (UEFI may use the gap once it is full of image) */
static uint64_t boot_map_size, boot_desc_size;

struct map_seg {
	uint64_t lo, hi;
	uint32_t type;
	uint32_t pad;
};

static void
snapshot_boot_map(void)
{
	uint64_t key;
	uint32_t ver;

	boot_map_size = sizeof(boot_map);
	if (EFI_ERROR(BS->get_memory_map(&boot_map_size, boot_map, &key, &boot_desc_size, &ver))) {
		boot_map_size = 0;
	}
}

/*
 * davinci's biggest free range ends at 4 GB: just below it sits a small ACPI-reclaim and boot-services
 * pair (44 KB), and above it the next free range. Neither the single blocks nor fastboot's 4 GB download
 * limit fit Darwin's 4.09 GB system image alone; together, with 128 MB kept below for lowdma and all
 * of them contiguous, they do. The descriptors in the gap stay firmware-owned, but the image writes
 * over them; the loader makes no firmware calls that need them afterwards (the map is snapshotted here,
 * entropy falls back to the counter).
 */
static void
consider_spanning_group(uint64_t glo, uint64_t ghi, uint64_t *best_base, uint64_t *best_size, int *best_span)
{
	uint64_t base = (glo + BASE_ALIGN - 1) & ~(BASE_ALIGN - 1);
	uint64_t end = ghi & ~(BASE_ALIGN - 1);
	uint64_t size;

	if (end <= base || !(base < 0x100000000ULL && end > 0x100000000ULL)) {
		return;
	}
	if (low_dma == 0) {
		if (base + LOW_DMA_SIZE >= end || base + LOW_DMA_SIZE > 0x100000000ULL) {
			return;
		}
		base += LOW_DMA_SIZE;
	}
	/* a window must never cover the payload reservation: leave that range to the single-block path, which skips it */
	if (base < PAYLOAD_BASE + PAYLOAD_MAX_SIZE && end > PAYLOAD_BASE) {
		return;
	}
	size = end - base;
	if (size > *best_size) {
		*best_base = base;
		*best_size = size;
		*best_span = 1;
	}
}

/*
 * davinci's UEFI leaves the access flag clear in some page-table entries (the
 * 44 KB at the 4 GB boundary), relying on its own access-flag fault handling.
 * The loader replaces the exception vectors, so touching such a page would
 * hang it; set AF on every leaf entry of the window before writing it.
 */
static void
mmu_fix_access_flags(uint64_t start, uint64_t end)
{
#if defined(__aarch64__)

	uint64_t ttbr0, tcr, root, fixed = 0;
	__asm__ volatile ("mrs %0, ttbr0_el1" : "=r" (ttbr0));
	__asm__ volatile ("mrs %0, tcr_el1" : "=r" (tcr));
	if (((tcr >> 14) & 3) != 0) {
		print("mmu: granularity is not 4K, access flags not fixed\n");
		return;
	}
	root = ttbr0 & 0x0000fffffffff000ULL;
	for (uint64_t a = start & ~0x1fffffULL; a < end; a += 0x200000ULL) {
		uint64_t e0 = ((uint64_t *)(uintptr_t)root)[(a >> 39) & 0x1ff];
		if ((e0 & 3) != 3) {
			continue;
		}
		uint64_t *l1 = (uint64_t *)(uintptr_t)(e0 & 0x0000fffffffff000ULL);
		uint64_t i1 = (a >> 30) & 0x1ff;
		uint64_t e1 = l1[i1];
		if ((e1 & 3) == 1) {
			if (!(e1 & 0x400)) {
				((volatile uint64_t *)l1)[i1] = e1 | 0x400;
				fixed++;
			}
			continue;
		}
		if ((e1 & 3) != 3) {
			continue;
		}
		uint64_t *l2 = (uint64_t *)(uintptr_t)(e1 & 0x0000fffffffff000ULL);
		uint64_t i2 = (a >> 21) & 0x1ff;
		uint64_t e2 = l2[i2];
		if ((e2 & 3) == 1) {
			if (!(e2 & 0x400)) {
				((volatile uint64_t *)l2)[i2] = e2 | 0x400;
				fixed++;
			}
			continue;
		}
		if ((e2 & 3) != 3) {
			continue;
		}
		uint64_t *l3 = (uint64_t *)(uintptr_t)(e2 & 0x0000fffffffff000ULL);
		uint64_t lo = start > a ? start : a;
		uint64_t hi = end < a + 0x200000ULL ? end : a + 0x200000ULL;
		for (uint64_t p = lo & ~0xfffULL; p < hi; p += 0x1000ULL) {
			uint64_t i3 = (p >> 12) & 0x1ff;
			uint64_t e3 = l3[i3];
			if ((e3 & 3) == 3 && !(e3 & 0x400)) {
				((volatile uint64_t *)l3)[i3] = e3 | 0x400;
				fixed++;
			}
		}
	}
	__asm__ volatile ("dsb ish\n\ttlbi vmalle1is\n\tdsb ish\n\tisb" ::: "memory");
	print("mmu: access flag set on %d entries for window %x..%x\n", fixed, start, end);

#else
	(void)start;
	(void)end;
#endif
}

static int
choose_window(const struct payload_info *pi)
{
	static uint8_t map_buf[65536] __attribute__((aligned(16)));    /* (read as efi_memory_descriptor) */
	static struct map_seg segs[512];
	uint64_t map_size = sizeof(map_buf), map_key, desc_size;
	uint32_t desc_ver;
	uint64_t best_base = 0, best_size = 0;
	uint64_t pay_lo = PAYLOAD_BASE, pay_hi = PAYLOAD_BASE + PAYLOAD_MAX_SIZE;
	int best_span = 0;
	int nseg = 0;

	if (win_size != 0) {
		return 1;
	}
	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return 0;
	}
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
		if (d->type != EfiConventionalMemory) {
			continue;
		}
		uint64_t lo = d->phys_start, hi = d->phys_start + (d->pages << 12);
		/* the payload sits in RAM that UEFI may consider free: stay clear of it */
		if (lo < pay_hi && hi > pay_lo) {
			/* (the larger of what is left below it and above it; either may be nothing, and neither sum wraps) */
			uint64_t below = pay_lo > lo ? pay_lo - lo : 0, above = hi > pay_hi ? hi - pay_hi : 0;

			if (below > above) {           /* (the same: above it, as before) */
				hi = pay_lo;
			} else {
				lo = pay_hi;
			}
		}
		lo = (lo + BASE_ALIGN - 1) & ~(BASE_ALIGN - 1);
		hi &= ~(BASE_ALIGN - 1);
		if (hi > lo && hi - lo > best_size) {
			best_base = lo;
			best_size = hi - lo;
		}
	}
	print("largest free block %x size %x\n", best_base, best_size);

	/* the whole map, sorted, for a range that spans a small non-free gap (see above) */
	for (uint64_t off = 0; off < map_size && nseg < (int)(sizeof(segs) / sizeof(segs[0])); off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
		segs[nseg].lo = d->phys_start;
		segs[nseg].hi = d->phys_start + (d->pages << 12);
		segs[nseg].type = d->type;
		segs[nseg].pad = 0;
		nseg++;
	}
	for (int i = 1; i < nseg; i++) {
		struct map_seg v = segs[i];
		int j = i;
		while (j > 0 && segs[j - 1].lo > v.lo) {
			segs[j] = segs[j - 1];
			j--;
		}
		segs[j] = v;
	}
	{
		uint64_t span_base = 0, span_size = 0;
		int span_ok = 0, open = 0;
		uint64_t glo = 0, ghi = 0, scanhi = 0, gap = 0;

		for (int i = 0; i <= nseg; i++) {
			if (i == nseg) {
				if (open) {
					consider_spanning_group(glo, ghi, &span_base, &span_size, &span_ok);
				}
				break;
			}
			struct map_seg *r = &segs[i];
			if (r->type == EfiConventionalMemory) {
				if (open && r->lo == scanhi) {
					ghi = r->hi;
					scanhi = ghi;
					gap = 0;
				} else {
					if (open) {
						consider_spanning_group(glo, ghi, &span_base, &span_size, &span_ok);
					}
					glo = r->lo;
					ghi = r->hi;
					scanhi = ghi;
					gap = 0;
					open = 1;
				}
			} else if (open && r->lo == scanhi && (r->type == 4 || r->type == 10) &&
			    r->hi - r->lo <= 0x40000 && gap + (r->hi - r->lo) <= 0x40000) {
				gap += r->hi - r->lo;
				scanhi = r->hi;
			} else if (open) {
				consider_spanning_group(glo, ghi, &span_base, &span_size, &span_ok);
				open = 0;
			}
		}
		if (span_ok && span_size > best_size) {
			print("spanning range %x size %x (crosses a small firmware gap)\n", span_base, span_size);
			best_base = span_base;
			best_size = span_size;
			best_span = 1;
		}
	}

	if (pi->forced_base != 0 && (pi->forced_base & (BASE_ALIGN - 1)) != 0) {
		/* (the kernel maps its memory in blocks of that size from its base: a base between two is none it can take) */
		print("physbase %x is not a multiple of %x: not taken\n", pi->forced_base, (uint64_t)BASE_ALIGN);
	} else if (pi->forced_base != 0) {
		best_base = pi->forced_base;
		best_size = MAX_MEM_SIZE;
		best_span = 0;
	}
	if (best_size > MAX_MEM_SIZE) {
		best_size = MAX_MEM_SIZE;
	}
	if (best_size == 0) {
		/* (said here: what a firmware answers to a claim of no pages at address 0 is its own affair) */
		print("no free range of 32 MB in the firmware's memory map: the kernel has nowhere to run (\"oem memmap\" shows the map)\n");
		return 0;
	}
	/* UEFI stays alive while the kernel runs, so the kernel must own all of its window. */
	if (!best_span) {
		uint64_t claim = best_base;
		efi_status s = BS->allocate_pages(AllocateAddress, EfiLoaderData, best_size >> 12, &claim);
		print("phys window %x size %x, claim status %x\n", best_base, best_size, s);
		if (EFI_ERROR(s) || claim != best_base) {
			return 0;
		}
	} else {
		uint64_t base = best_base, end = best_base + best_size;
		uint64_t done[16], dlen[16];
		int ndone = 0, ok = 1;

		for (int i = 0; i < nseg; i++) {
			if (segs[i].type != EfiConventionalMemory) {
				continue;
			}
			uint64_t lo = segs[i].lo > base ? segs[i].lo : base;
			uint64_t hi = segs[i].hi < end ? segs[i].hi : end;
			if (hi <= lo) {
				continue;
			}
			uint64_t at = lo;
			efi_status s = BS->allocate_pages(AllocateAddress, EfiLoaderData, (hi - lo) >> 12, &at);
			if (EFI_ERROR(s) || at != lo) {
				print("phys window chunk %x size %x, claim status %x\n", lo, hi - lo, s);
				ok = 0;
				break;
			}
			if (ndone < 16) {
				done[ndone] = lo;
				dlen[ndone] = hi - lo;
				ndone++;
			}
		}
		if (!ok) {
			for (int i = 0; i < ndone; i++) {
				BS->free_pages(done[i], dlen[i] >> 12);
			}
			return 0;
		}
		print("phys window %x size %x, %d chunks across a firmware gap\n", base, end - base, ndone);
		win_uses_gap = 1;
	}
	win_base = best_base;
	win_size = best_size;
	if (win_uses_gap) {
		mmu_fix_access_flags(win_base, win_base + win_size);
	}
	/*
	 * Memory below 4 GB for devices that take only 32-bit addresses (the audio DSP's buffers): every
	 * page of the kernel's window is above. Once, kept for the kernel (UEFI stays alive), and handed to
	 * it as boot-arg lowdma=<address> (LOW_DMA_SIZE bytes).
	 */
	if (low_dma == 0) {
		uint64_t at = 0xFFFFFFFFULL;
		if (EFI_ERROR(BS->allocate_pages(AllocateMaxAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
			at = 0;
		}
		if (at != 0 && at < pay_hi && at + LOW_DMA_SIZE > pay_lo) {
			/* (over the payload, which UEFI may count as free: the devices would write into the next run's) */
			BS->free_pages(at, LOW_DMA_SIZE >> 12);
			at = pay_lo - 1;
			if (pay_lo <= LOW_DMA_SIZE ||
			    EFI_ERROR(BS->allocate_pages(AllocateMaxAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
				at = 0;
			}
		}
		if (at != 0 && at < win_base + win_size && at + LOW_DMA_SIZE > win_base) {
			BS->free_pages(at, LOW_DMA_SIZE >> 12);
			at = 0;
		}
		low_dma = at;
		print("low DMA memory %x\n", low_dma);
	}
	if (PAYLOAD_BASE >= win_base && PAYLOAD_BASE < win_base + win_size) {
		uint64_t p = win_base + win_size - PANIC_LOG_RESERVE - PAYLOAD_MAX_SIZE;

		p &= ~0xFFFULL;
		if (p > win_base) {
			payload_at = p;
			print("payload area moved to %x\n", payload_at);
		}
	}
	snapshot_boot_map();
	return 1;
}
