#ifndef _LX_LINUX_PLATFORM_DEVICE_H_
#define _LX_LINUX_PLATFORM_DEVICE_H_
#include <linux/device.h>
#include <linux/ioport.h>
#ifndef IORESOURCE_MEM
#define IORESOURCE_MEM 0x00000200
#endif
struct platform_device_info {
	struct fwnode_handle *fwnode;
	struct device *parent;
	const char *name;
	int id;
	unsigned int num_resources;
	const struct resource *resources;
	unsigned int num_irqs;
	const unsigned int *irqs;
	const void *properties;
	u64 dma_mask;
};
struct platform_device {
	const char *name;
	int id;
	bool id_auto;
	struct device dev;
	unsigned int num_resources;
	const struct resource *resource;
	unsigned int num_irqs;
	const unsigned int *irqs;
};
struct platform_driver {
	int (*probe)(struct platform_device *);
	void (*remove)(struct platform_device *);
	void (*shutdown)(struct platform_device *);
	struct device_driver driver;
};
#define platform_get_drvdata(_dev) dev_get_drvdata(&((_dev)->dev))
#define platform_set_drvdata(_dev, _data) dev_set_drvdata(&((_dev)->dev), (_data))
#define to_platform_device(x) container_of((x), struct platform_device, dev)
int platform_driver_register(struct platform_driver *);
void platform_driver_unregister(struct platform_driver *);
struct resource *platform_get_resource_byname(struct platform_device *, unsigned int, const char *);
int platform_get_irq(struct platform_device *, unsigned int);
struct platform_device *platform_device_register_full(const struct platform_device_info *);
void platform_device_unregister(struct platform_device *);
int lx_platform_driver_register(struct platform_driver *);
/* no module loader here: snoc.c's module_platform_driver() defines this entry for lx_ath10k_start() */
#define module_platform_driver(_drv) \
	int lx_platform_driver_start(void) { return lx_platform_driver_register(&(_drv)); }
#endif
