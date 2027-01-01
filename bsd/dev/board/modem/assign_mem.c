/*
 * TrustZone's assign-memory call used by the WCN3990 Wi-Fi QMI code (Linux's qcom_scm_assign_mem()).
 * Works on a page of ours as the modem-engine's rmtfs buffer does, with the descriptor layout at +0,
 * source VMIDs at +64, destinations at +128 and the remaining arguments at +240.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "cache.h"
#include "scm.h"

extern uint64_t kvtophys(vm_offset_t va);

#define SCM_MP_ASSIGN           SCM_CALL(0xc, 0x16)
#define SCM_ASSIGN_ARGUMENTS    0x1117

int
darwin_mpss_assign_mem(uint64_t address, uint64_t size, uint32_t source_vmids, const uint32_t *vmids,
    const uint32_t *permissions, unsigned count)
{
	struct {
		uint64_t address, size;
		uint64_t pad0[6];
		uint32_t sources[3];
		uint32_t pad1[13];
		struct {
			uint32_t vmid, permission;
			uint64_t context;
			uint32_t context_size, unused;
		} destinations[3];
		uint8_t pad2[40];
		uint64_t more[7];
	} *page;
	vm_offset_t memory = 0;
	uint64_t answer = ~0ull, pa;
	unsigned sources = 0, i;
	int32_t result;

	if (vmids == NULL || permissions == NULL || count == 0 || count > 3) {
		return -EINVAL;
	}
	for (i = 0; i < 32; i++) {
		if ((source_vmids & (1u << i)) != 0) {
			if (sources >= 3) {
				return -EINVAL;
			}
			sources++;
		}
	}
	if (kmem_alloc(kernel_map, &memory, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return -ENOMEM;
	}
	page = (void *)memory;
	page->address = address;
	page->size = size;
	i = 0;
	for (unsigned bit = 0; bit < 32; bit++) {
		if ((source_vmids & (1u << bit)) != 0) {
			page->sources[i++] = bit;
		}
	}
	for (i = 0; i < count; i++) {
		page->destinations[i].vmid = vmids[i];
		page->destinations[i].permission = permissions[i];
	}
	pa = kvtophys(memory);
	page->more[0] = (uint64_t)sources * 4;
	page->more[1] = pa + 128;
	page->more[2] = (uint64_t)count * sizeof(page->destinations[0]);
	page->more[3] = 0;
	darwin_cache_flush(memory, memory + PAGE_SIZE);
	darwin_barrier();
	result = darwin_scm_call4(SCM_MP_ASSIGN, SCM_ASSIGN_ARGUMENTS, pa, 16, pa + 64, pa + 240, &answer);
	kmem_free(kernel_map, memory, PAGE_SIZE);
	if (result != 0 || answer != 0) {
		printf("mpss: TRUSTZONE DOES NOT ASSIGN THE MEMORY: return %d, answer %#llx\n", result, answer);
		return -EIO;
	}
	return 0;
}
