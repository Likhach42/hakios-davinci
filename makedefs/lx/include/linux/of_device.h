#ifndef _LX_LINUX_OF_DEVICE_H_
#define _LX_LINUX_OF_DEVICE_H_
#include <linux/of.h>
struct device;
int of_dma_configure(struct device *dev, struct device_node *np, bool force_dma);
const void *of_device_get_match_data(const struct device *dev);
#endif
