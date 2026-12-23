#ifndef _LX_LINUX_OF_ADDRESS_H_
#define _LX_LINUX_OF_ADDRESS_H_
#include <linux/of.h>
#include <linux/ioport.h>
int of_address_to_resource(struct device_node *np, int index, struct resource *r);
const void *of_get_address(struct device_node *np, int index, u64 *size, unsigned int *flags);
u64 of_translate_address(struct device_node *np, const void *addr);
#endif
