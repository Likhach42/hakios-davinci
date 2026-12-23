/*
 * The linux layer's side of the second radio this object carries: WCN3990-family Wi-Fi on SNOC
 * (davinci's WCN3998), driven by Linux's ath10k.  The kernel (board/wifi.c) powers the chip,
 * gives the radio its SMMU memory and the modem's QRTR transport for WLFW; this file gives
 * ath10k the Linux platform/OF/IRQ/regulator/clock surface it expects and runs its SNOC probe.
 */
#include <lx_os.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/property.h>
#include <linux/clk.h>
#include <linux/regulator/consumer.h>
#include <linux/pwrseq/consumer.h>
#include <linux/nvmem-consumer.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/soc/qcom/smem.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/iommu.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/netdevice.h>
#include <linux/printk.h>
#include <linux/dma-mapping.h>
#include <net/mac80211.h>
#include <net/cfg80211.h>
#include <sys/time.h>
#include <stdarg.h>
#include <lx.h>

#define LX_WIFI_SNOC_BASE	0x18800000ull
#define LX_WIFI_SNOC_SIZE	0x800000u
#define LX_WIFI_FIRST_SPI	414u
#define LX_WIFI_IRQS		12u

extern int lx_platform_driver_start(void);

static const char lx_compat[] = "qcom,wcn3990-wifi";
static const char lx_cal_variant[] = "xiaomi_davinci";
static const struct property lx_wifi_props[] = {
	{ .name = "compatible", .length = sizeof(lx_compat), .value = lx_compat },
	{ .name = "qcom,ath10k-calibration-variant", .length = sizeof(lx_cal_variant), .value = lx_cal_variant },
};
static struct device_node lx_wifi_node = {
	.name = "wifi",
	.full_name = "wifi@18800000",
	.properties = lx_wifi_props,
	.nproperties = sizeof(lx_wifi_props) / sizeof(lx_wifi_props[0]),
};
static const struct resource lx_wifi_resources[] = {
	{ .start = LX_WIFI_SNOC_BASE, .end = LX_WIFI_SNOC_BASE + LX_WIFI_SNOC_SIZE - 1, .name = "membase",
	  .flags = IORESOURCE_MEM },
};
static struct platform_device lx_wifi_pdev = {
	.name = "ath10k_snoc",
	.id = -1,
	.resource = lx_wifi_resources,
	.num_resources = sizeof(lx_wifi_resources) / sizeof(lx_wifi_resources[0]),
};
static struct platform_driver *lx_wifi_driver;
static int lx_wifi_dma_priv;

int
lx_platform_driver_register(struct platform_driver *drv)
{
	int error;

	lx_wifi_driver = drv;
	lx_wifi_pdev.dev.of_node = &lx_wifi_node;
	lx_wifi_pdev.dev.driver = &drv->driver;
	lx_wifi_pdev.dev.dma_priv = &lx_wifi_dma_priv;
	error = drv->probe != NULL ? drv->probe(&lx_wifi_pdev) : 0;
	lx_tell("lx: ath10k snoc probe returns %d\n", error);
	return error;
}

int
platform_driver_register(struct platform_driver *drv)
{
	return lx_platform_driver_register(drv);
}

void
platform_driver_unregister(struct platform_driver *drv)
{
	(void)drv;
}

struct resource *
platform_get_resource_byname(struct platform_device *pdev, unsigned int type, const char *name)
{
	if (pdev == NULL || name == NULL) {
		return NULL;
	}
	for (unsigned i = 0; i < pdev->num_resources; i++) {
		const struct resource *r = &pdev->resource[i];
		if ((r->flags & type) != 0 && r->name != NULL && strcmp(r->name, name) == 0) {
			return (struct resource *)(uintptr_t)r;
		}
	}
	return NULL;
}

int
platform_get_irq(struct platform_device *pdev, unsigned int index)
{
	(void)pdev;
	return index < LX_WIFI_IRQS ? (int)(LX_WIFI_FIRST_SPI + index) : -ENXIO;
}

struct platform_device *
platform_device_register_full(const struct platform_device_info *info)
{
	(void)info;
	return ERR_PTR(-ENODEV);
}

void
platform_device_unregister(struct platform_device *pdev)
{
	(void)pdev;
}

/* ---- the twelve copy-engine interrupts: GIC SPIs 414..425, level high, on lx_os_irq -------- */

struct lx_irq_slot {
	irq_handler_t handler;
	void *argument;
	int irq;
};

static struct lx_irq_slot lx_irq_slots[LX_WIFI_IRQS];
static bool lx_irq_ready;

static void
lx_irq_callback(void *argument)
{
	struct lx_irq_slot *slot = argument;

	if (slot->handler != NULL) {
		(void)slot->handler(slot->irq, slot->argument);
	}
}

int
lkpi_request_irq(struct device *dev, unsigned int irq, irq_handler_t handler, irq_handler_t thread,
    unsigned long flags, const char *name, void *arg)
{
	unsigned vector;
	int error;

	(void)dev; (void)thread; (void)name;
	if (irq < LX_WIFI_FIRST_SPI || irq >= LX_WIFI_FIRST_SPI + LX_WIFI_IRQS || handler == NULL) {
		return -EINVAL;
	}
	if (!lx_irq_ready) {
		error = lx_os_irq_platform(LX_WIFI_FIRST_SPI, 0);
		if (error != 0) {
			return -error;
		}
		lx_irq_ready = true;
	}
	vector = irq - LX_WIFI_FIRST_SPI;
	lx_irq_slots[vector].handler = handler;
	lx_irq_slots[vector].argument = arg;
	lx_irq_slots[vector].irq = (int)irq;
	error = lx_os_irq_attach(vector, lx_irq_callback, &lx_irq_slots[vector]);
	if (error != 0) {
		return -error;
	}
	if ((flags & IRQ_NOAUTOEN) == 0) {
		lx_os_irq_enable(vector);
	}
	return 0;
}

int
lkpi_enable_irq(unsigned int irq)
{
	if (irq >= LX_WIFI_FIRST_SPI && irq < LX_WIFI_FIRST_SPI + LX_WIFI_IRQS) {
		lx_os_irq_enable(irq - LX_WIFI_FIRST_SPI);
	}
	return 0;
}

void
lkpi_disable_irq(unsigned int irq)
{
	if (irq >= LX_WIFI_FIRST_SPI && irq < LX_WIFI_FIRST_SPI + LX_WIFI_IRQS) {
		lx_os_irq_disable(irq - LX_WIFI_FIRST_SPI);
	}
}

int
lkpi_bind_irq_to_cpu(unsigned int irq, int cpu)
{
	(void)irq; (void)cpu;
	return 0;
}

void
lkpi_free_irq(unsigned int irq, void *arg)
{
	(void)arg;
	lkpi_disable_irq(irq);
}

void
lkpi_devm_free_irq(struct device *dev, unsigned int irq, void *arg)
{
	(void)dev;
	lkpi_free_irq(irq, arg);
}

int
enable_irq_wake(unsigned int irq)
{
	(void)irq;
	return 0;
}

int
disable_irq_wake(unsigned int irq)
{
	(void)irq;
	return 0;
}

/* ---- power, clocks, IOMMU: the kernel's board code does the real power/SMMU work ------------ */

int
devm_regulator_bulk_get(struct device *dev, int num, struct regulator_bulk_data *data)
{
	(void)dev;
	for (int i = 0; i < num; i++) {
		data[i].consumer = (struct regulator *)1;
	}
	return 0;
}

int
regulator_bulk_enable(int num, struct regulator_bulk_data *data)
{
	(void)num; (void)data;
	return 0;
}

int
regulator_bulk_disable(int num, struct regulator_bulk_data *data)
{
	(void)num; (void)data;
	return 0;
}

int
devm_clk_bulk_get_optional(struct device *dev, int num, struct clk_bulk_data *clks)
{
	(void)dev;
	for (int i = 0; i < num; i++) {
		clks[i].clk = NULL;
	}
	return 0;
}

int
clk_bulk_prepare_enable(int num, struct clk_bulk_data *clks)
{
	(void)num; (void)clks;
	return 0;
}

void
clk_bulk_disable_unprepare(int num, struct clk_bulk_data *clks)
{
	(void)num; (void)clks;
}

struct clk *
devm_clk_get(struct device *dev, const char *id)
{
	(void)dev; (void)id;
	return NULL;
}

unsigned long
clk_get_rate(struct clk *clk)
{
	(void)clk;
	return 0;
}

struct pwrseq_desc *
devm_pwrseq_get(struct device *dev, const char *name)
{
	(void)dev; (void)name;
	return ERR_PTR(-EPROBE_DEFER);
}

int
pwrseq_power_on(struct pwrseq_desc *p)
{
	(void)p;
	return 0;
}

int
pwrseq_power_off(struct pwrseq_desc *p)
{
	(void)p;
	return 0;
}

struct iommu_domain *
iommu_paging_domain_alloc(struct device *dev)
{
	(void)dev;
	return ERR_PTR(-ENODEV);
}

int
iommu_attach_device(struct iommu_domain *domain, struct device *dev)
{
	(void)domain; (void)dev;
	return -ENODEV;
}

void
iommu_detach_device(struct iommu_domain *domain, struct device *dev)
{
	(void)domain; (void)dev;
}

int
iommu_map(struct iommu_domain *domain, unsigned long iova, phys_addr_t paddr, size_t size, int prot, gfp_t gfp)
{
	(void)domain; (void)iova; (void)paddr; (void)size; (void)prot; (void)gfp;
	return -ENODEV;
}

size_t
iommu_unmap(struct iommu_domain *domain, unsigned long iova, size_t size)
{
	(void)domain; (void)iova;
	return size;
}

void
iommu_domain_free(struct iommu_domain *domain)
{
	(void)domain;
}

/* ---- the modem and its memory, and nvmem: what the WCN3990 QMI code asks -------------------- */

extern int lx_os_assign_mem(unsigned long long address, unsigned long long size, unsigned int source_vmids,
    const unsigned int *vmids, const unsigned int *permissions, unsigned count);
extern void *lx_os_map_memory(unsigned long long physical, unsigned long size);

void *
devm_memremap(struct device *dev, resource_size_t offset, size_t size, unsigned long flags)
{
	void *memory;

	(void)dev; (void)flags;
	memory = lx_os_map_memory((unsigned long long)offset, size);
	return memory != NULL ? memory : ERR_PTR(-ENOMEM);
}

int
qcom_scm_assign_mem(phys_addr_t addr, size_t size, u64 *src_perms, struct qcom_scm_vmperm *dst_perms,
    unsigned int dst_perms_count)
{
	unsigned int vmids[4], permissions[4];
	u64 next = 0;
	int ret;

	if (src_perms == NULL || dst_perms == NULL || dst_perms_count == 0 || dst_perms_count > 4) {
		return -EINVAL;
	}
	for (unsigned i = 0; i < dst_perms_count; i++) {
		vmids[i] = (unsigned int)dst_perms[i].vmid;
		permissions[i] = (unsigned int)dst_perms[i].perm;
		next |= 1ull << dst_perms[i].vmid;
	}
	ret = lx_os_assign_mem((unsigned long long)addr, (unsigned long long)size, (unsigned int)*src_perms,
	    vmids, permissions, dst_perms_count);
	if (ret < 0) {
		return ret;
	}
	*src_perms = next;
	return 0;
}

void *
qcom_smem_get(int host, unsigned int item, size_t *size)
{
	(void)host; (void)item;
	if (size != NULL) {
		*size = 0;
	}
	return ERR_PTR(-ENODEV);
}

static bool lx_modem_notifier_dummy;
void *
qcom_register_ssr_notifier(const char *name, struct notifier_block *nb)
{
	(void)name; (void)nb;
	return &lx_modem_notifier_dummy;
}

int
qcom_unregister_ssr_notifier(void *notifier, struct notifier_block *nb)
{
	(void)notifier; (void)nb;
	return 0;
}

struct nvmem_cell *
devm_nvmem_cell_get(struct device *dev, const char *id)
{
	(void)dev; (void)id;
	return ERR_PTR(-ENODEV);
}

void *
nvmem_cell_read(struct nvmem_cell *cell, size_t *len)
{
	(void)cell;
	if (len != NULL) {
		*len = 0;
	}
	return ERR_PTR(-ENODEV);
}

void
nvmem_cell_put(struct nvmem_cell *cell)
{
	(void)cell;
}

/* ---- entries dispatched by lx_bus.c when lx_os_radio_model() says 2 --------------------------- */

int
lx_ath10k_prepare(void)
{
	return (lx_base_init() != 0 || lx_pool_init() != 0 ? ENOMEM : 0);
}

int
lx_ath10k_start(void)
{
	int error = lx_platform_driver_start();

	if (error != 0) {
		lx_tell("lx: ath10k's snoc probe failed: %d\n", error);
		return error < 0 ? -error : error;
	}
	/* probe starts the firmware asynchronously: wait for mac80211 to register the radio, then
	 * offer its station to the kernel (wifi_station is set by wifi=1). */
	for (unsigned ms = 0; ms < 60000; ms += 100) {
		if (lx_os_option("wifi_ending")) {
			return EIO;
		}
		if (lx_station_offer() == 0) {
			lx_tell("lx: ath10k's radio is registered; its station is the kernel's, %u ms after probe\n", ms);
			return lx_os_option("wifi_scan") ? lx_station_scan() : 0;
		}
		lx_pause_ms(100);
	}
	lx_tell("lx: ath10k's probe returned, but the radio did not register within 60 s\n");
	return ETIMEDOUT;
}

void
lx_ath10k_stop(void)
{
}

int
lx_ath10k_transmit(const unsigned char *frame, unsigned long length)
{
	return lx_station_send(frame, length);
}


/* ---- more of FreeBSD's LinuxKPI that ath10k reaches at link time ----------------------------- */

void
linuxkpi_init_dummy_netdev(struct net_device *ndev)
{
	bzero(ndev, sizeof(*ndev));
	ndev->reg_state = NETREG_DUMMY;
}

struct net_device *
linuxkpi_alloc_netdev(size_t len, const char *name, uint32_t flags, void (*setup)(struct net_device *))
{
	struct net_device *ndev = kzalloc(sizeof(*ndev) + len, GFP_KERNEL);

	(void)flags;
	if (ndev == NULL) {
		return NULL;
	}
	linuxkpi_init_dummy_netdev(ndev);
	strlcpy(ndev->name, name != NULL ? name : "wifi", sizeof(ndev->name));
	if (setup != NULL) {
		setup(ndev);
	}
	return ndev;
}

void
linuxkpi_free_netdev(struct net_device *ndev)
{
	kfree(ndev);
}

void
linuxkpi_netif_napi_add(struct net_device *ndev, struct napi_struct *napi,
    int (*poll)(struct napi_struct *, int))
{
	napi->dev = ndev;
	napi->poll = poll;
	napi->budget = NAPI_POLL_WEIGHT;
	napi->rx_count = 0;
	napi->state = 0;
}

void
linuxkpi_netif_napi_del(struct napi_struct *napi)
{
	(void)napi;
}

bool
linuxkpi_napi_schedule_prep(struct napi_struct *napi)
{
	if (napi == NULL || napi->poll == NULL || (napi->state & (1UL << LKPI_NAPI_FLAG_IS_SCHEDULED)) != 0) {
		return false;
	}
	napi->state |= 1UL << LKPI_NAPI_FLAG_IS_SCHEDULED;
	return true;
}

void
linuxkpi___napi_schedule(struct napi_struct *napi)
{
	if (napi == NULL || napi->poll == NULL) {
		return;
	}
	for (unsigned round = 0; round < 16; round++) {
		int n = napi->poll(napi, napi->budget);
		if (n < napi->budget) {
			break;
		}
	}
	napi->state &= ~(1UL << LKPI_NAPI_FLAG_IS_SCHEDULED);
}

bool
linuxkpi_napi_schedule(struct napi_struct *napi)
{
	if (!linuxkpi_napi_schedule_prep(napi)) {
		return false;
	}
	linuxkpi___napi_schedule(napi);
	return true;
}

void
linuxkpi_napi_reschedule(struct napi_struct *napi)
{
	(void)linuxkpi_napi_schedule(napi);
}

bool
linuxkpi_napi_complete_done(struct napi_struct *napi, int ret)
{
	(void)ret;
	if (napi != NULL) {
		napi->state &= ~(1UL << LKPI_NAPI_FLAG_IS_SCHEDULED);
	}
	return true;
}

bool
linuxkpi_napi_complete(struct napi_struct *napi)
{
	return linuxkpi_napi_complete_done(napi, 0);
}

void
linuxkpi_napi_disable(struct napi_struct *napi)
{
	(void)napi;
}

void
linuxkpi_napi_enable(struct napi_struct *napi)
{
	(void)napi;
}

void
linuxkpi_napi_synchronize(struct napi_struct *napi)
{
	(void)napi;
}

int
linux_dma_tag_init(struct device *dev, u64 mask)
{
	(void)dev; (void)mask;
	return 0;
}

int
linux_dma_tag_init_coherent(struct device *dev, u64 mask)
{
	(void)dev; (void)mask;
	return 0;
}

void *
linuxkpi_dmam_alloc_coherent(struct device *dev, size_t size, dma_addr_t *dma_handle, gfp_t flag)
{
	return linux_dma_alloc_coherent(dev, size, dma_handle, flag);
}

void *
lkpi_devres_alloc(void (*release)(struct device *, void *), size_t size, gfp_t flags)
{
	(void)release;
	return kzalloc(size, flags);
}

void
lkpi_devres_add(struct device *dev, void *res)
{
	(void)dev; (void)res;
}

void
lkpi_devm_kmalloc_release(struct device *dev, void *p)
{
	(void)dev; (void)p;
}

int
lkpi_hex_dump_to_buffer(const void *buf, size_t len, int rowsize, int groupsize,
    char *linebuf, size_t linebuflen, bool ascii)
{
	(void)buf; (void)len; (void)rowsize; (void)groupsize; (void)ascii;
	if (linebuf != NULL && linebuflen > 0) {
		linebuf[0] = '\0';
	}
	return 0;
}

int
device_printf(device_t dev, const char *fmt, ...)
{
	char line[256];
	va_list list;

	(void)dev;
	va_start(list, fmt);
	if (fmt != NULL && strcmp(fmt, "%pV") == 0) {
		struct va_format *vaf = va_arg(list, struct va_format *);

		if (vaf != NULL && vaf->fmt != NULL && vaf->va != NULL) {
			vsnprintf(line, sizeof(line), vaf->fmt, *vaf->va);
		} else {
			line[0] = '\0';
		}
	} else if (fmt != NULL) {
		vsnprintf(line, sizeof(line), fmt, list);
	} else {
		line[0] = '\0';
	}
	va_end(list);
	lx_tell("%s", line);
	return 0;
}

void
DELAY(int usec)
{
	unsigned long long end;

	if (usec <= 0) {
		return;
	}
	end = lx_os_nanoseconds() + (unsigned long long)usec * 1000ull;
	while (lx_os_nanoseconds() < end) {
	}
}

int
pause_sbt(const char *wmesg, sbintime_t sbt, sbintime_t pr, int flags)
{
	unsigned long long ns;
	unsigned ms;

	(void)wmesg; (void)pr; (void)flags;
	if (sbt <= 0) {
		return 0;
	}
	ns = ((unsigned long long)sbt * 1000000000ull) >> 32;
	ms = (unsigned)((ns + 999999ull) / 1000000ull);
	if (ms == 0) {
		ms = 1;
	}
	lx_pause_ms(ms);
	return 0;
}

void
mtx_sysinit(const void *arg)
{
	(void)arg;
}

int
eventratecheck(struct timeval *lasttime, int *cureps, int maxeps)
{
	(void)lasttime; (void)cureps; (void)maxeps;
	return 0;
}

const uint32_t crc32_tab[256] = { 0x00000000, 0x77073096, 0xee0e612c, 0x990951ba, 0x076dc419, 0x706af48f, 0xe963a535, 0x9e6495a3, 0x0edb8832, 0x79dcb8a4, 0xe0d5e91e, 0x97d2d988, 0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91, 0x1db71064, 0x6ab020f2, 0xf3b97148, 0x84be41de, 0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7, 0x136c9856, 0x646ba8c0, 0xfd62f97a, 0x8a65c9ec, 0x14015c4f, 0x63066cd9, 0xfa0f3d63, 0x8d080df5, 0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172, 0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b, 0x35b5a8fa, 0x42b2986c, 0xdbbbc9d6, 0xacbcf940, 0x32d86ce3, 0x45df5c75, 0xdcd60dcf, 0xabd13d59, 0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116, 0x21b4f4b5, 0x56b3c423, 0xcfba9599, 0xb8bda50f, 0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924, 0x2f6f7c87, 0x58684c11, 0xc1611dab, 0xb6662d3d, 0x76dc4190, 0x01db7106, 0x98d220bc, 0xefd5102a, 0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433, 0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818, 0x7f6a0dbb, 0x086d3d2d, 0x91646c97, 0xe6635c01, 0x6b6b51f4, 0x1c6c6162, 0x856530d8, 0xf262004e, 0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457, 0x65b0d9c6, 0x12b7e950, 0x8bbeb8ea, 0xfcb9887c, 0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65, 0x4db26158, 0x3ab551ce, 0xa3bc0074, 0xd4bb30e2, 0x4adfa541, 0x3dd895d7, 0xa4d1c46d, 0xd3d6f4fb, 0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0, 0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9, 0x5005713c, 0x270241aa, 0xbe0b1010, 0xc90c2086, 0x5768b525, 0x206f85b3, 0xb966d409, 0xce61e49f, 0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4, 0x59b33d17, 0x2eb40d81, 0xb7bd5c3b, 0xc0ba6cad, 0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a, 0xead54739, 0x9dd277af, 0x04db2615, 0x73dc1683, 0xe3630b12, 0x94643b84, 0x0d6d6a3e, 0x7a6a5aa8, 0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1, 0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe, 0xf762575d, 0x806567cb, 0x196c3671, 0x6e6b06e7, 0xfed41b76, 0x89d32be0, 0x10da7a5a, 0x67dd4acc, 0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5, 0xd6d6a3e8, 0xa1d1937e, 0x38d8c2c4, 0x4fdff252, 0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b, 0xd80d2bda, 0xaf0a1b4c, 0x36034af6, 0x41047a60, 0xdf60efc3, 0xa867df55, 0x316e8eef, 0x4669be79, 0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236, 0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f, 0xc5ba3bbe, 0xb2bd0b28, 0x2bb45a92, 0x5cb36a04, 0xc2d7ffa7, 0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d, 0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a, 0x9c0906a9, 0xeb0e363f, 0x72076785, 0x05005713, 0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38, 0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7, 0x0bdbdf21, 0x86d3d2d4, 0xf1d4e242, 0x68ddb3f8, 0x1fda836e, 0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777, 0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c, 0x8f659eff, 0xf862ae69, 0x616bffd3, 0x166ccf45, 0xa00ae278, 0xd70dd2ee, 0x4e048354, 0x3903b3c2, 0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db, 0xaed16a4a, 0xd9d65adc, 0x40df0b66, 0x37d83bf0, 0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9, 0xbdbdf21c, 0xcabac28a, 0x53b39330, 0x24b4a3a6, 0xbad03605, 0xcdd70693, 0x54de5729, 0x23d967bf, 0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94, 0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d };
const uint8_t rfc1042_header[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

/* ---- mac80211/cfg80211 helpers that the full LinuxKPI source would bring ---------------------- */

uint8_t
linuxkpi_ieee80211_get_tid(struct ieee80211_hdr *hdr, bool nonqos_ok)
{
	uint16_t fc;

	if (hdr == NULL) {
		return 0;
	}
	fc = hdr->frame_control;
	if (!ieee80211_is_data_qos(fc)) {
		return nonqos_ok ? 0 : 0;
	}
	return ieee80211_get_qos_ctl(hdr)[0] & 0xf;
}

void
linuxkpi_ieee80211_txq_get_depth(struct ieee80211_txq *txq, unsigned long *frames, unsigned long *bytes)
{
	(void)txq;
	if (frames != NULL) {
		*frames = 0;
	}
	if (bytes != NULL) {
		*bytes = 0;
	}
}

struct sk_buff *
linuxkpi_ieee80211_tx_dequeue(struct ieee80211_hw *hw, struct ieee80211_txq *txq)
{
	(void)hw; (void)txq;
	return NULL;
}

struct ieee80211_txq *
linuxkpi_ieee80211_next_txq(struct ieee80211_hw *hw, uint8_t ac)
{
	(void)hw; (void)ac;
	return NULL;
}

void
linuxkpi_ieee80211_schedule_txq(struct ieee80211_hw *hw, struct ieee80211_txq *txq, bool force)
{
	(void)hw; (void)txq; (void)force;
}

void
linuxkpi_ieee80211_txq_schedule_start(struct ieee80211_hw *hw, uint8_t ac)
{
	(void)hw; (void)ac;
}

void
linuxkpi_ieee80211_stop_queue(struct ieee80211_hw *hw, int queue)
{
	(void)hw; (void)queue;
}

void
linuxkpi_ieee80211_wake_queue(struct ieee80211_hw *hw, int queue)
{
	(void)hw; (void)queue;
}

uint32_t
linuxkpi_cfg80211_calculate_bitrate(struct rate_info *rate)
{
	if (rate == NULL) {
		return 0;
	}
	if (rate->flags & (RATE_INFO_FLAGS_MCS | RATE_INFO_FLAGS_VHT_MCS | RATE_INFO_FLAGS_HE_MCS)) {
		return 6000 * (rate->nss != 0 ? rate->nss : 1);
	}
	return rate->legacy;
}

struct linuxkpi_ieee80211_regdomain *
lkpi_get_linuxkpi_ieee80211_regdomain(size_t n)
{
	(void)n;
	return kzalloc(sizeof(struct linuxkpi_ieee80211_regdomain), GFP_KERNEL);
}

struct sk_buff *
linuxkpi_skb_copy(const struct sk_buff *skb, gfp_t gfp)
{
	struct sk_buff *fresh;
	unsigned headroom;
	uint8_t *to;
	size_t len;

	if (skb == NULL) {
		return NULL;
	}
	len = (size_t)(skb->end - skb->head) + skb->data_len;
	fresh = linuxkpi_dev_alloc_skb(len, gfp);
	if (fresh == NULL) {
		return NULL;
	}
	headroom = skb_headroom(skb);
	skb_reserve(fresh, headroom);
	to = skb_put(fresh, skb->len);
	memcpy(to, skb->data, skb->len);
	memcpy(fresh->cb, skb->cb, sizeof(skb->cb));
	fresh->protocol = skb->protocol;
	fresh->priority = skb->priority;
	fresh->pkt_type = skb->pkt_type;
	fresh->dev = skb->dev;
	fresh->mac_header = skb->mac_header;
	fresh->mac_len = skb->mac_len;
	return fresh;
}
