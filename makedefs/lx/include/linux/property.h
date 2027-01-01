#ifndef _LX_LINUX_PROPERTY_H_
#define _LX_LINUX_PROPERTY_H_
#include <linux/types.h>
struct device; struct fwnode_handle;
const void *device_get_match_data(const struct device *dev);
int device_property_read_u32(struct device *dev, const char *name, u32 *val);
int device_property_read_u64(struct device *dev, const char *name, u64 *val);
int device_property_read_string(struct device *dev, const char *name, const char **val);
bool device_property_present(struct device *dev, const char *name);
#endif
