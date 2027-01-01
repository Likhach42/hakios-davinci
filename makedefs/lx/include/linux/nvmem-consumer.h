#ifndef _LX_LINUX_NVMEM_CONSUMER_H_
#define _LX_LINUX_NVMEM_CONSUMER_H_
#include <linux/device.h>
struct nvmem_cell;
struct nvmem_cell *devm_nvmem_cell_get(struct device *dev, const char *id);
void *nvmem_cell_read(struct nvmem_cell *cell, size_t *len);
void nvmem_cell_put(struct nvmem_cell *cell);
#endif
