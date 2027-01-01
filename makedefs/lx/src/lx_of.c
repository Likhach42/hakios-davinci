/*
 * The device tree as the Linux drivers here read it: a static node made by lx_ath10k.c for the
 * WCN3990 on SNOC (compatible qcom,wcn3990-wifi, calibration variant xiaomi_davinci), with the
 * property queries the drivers use.  The ath11k (WCN6750) path asks only for a string and a
 * reserved region, both of which find nothing here, as before.
 */
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/property.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/string.h>

const struct property *
of_find_property(const struct device_node *np, const char *name, int *lenp)
{
	if (np == NULL || name == NULL) {
		return NULL;
	}
	for (int i = 0; i < np->nproperties; i++) {
		const struct property *p = &np->properties[i];
		if (p->name != NULL && strcmp(p->name, name) == 0) {
			if (lenp != NULL) {
				*lenp = p->length;
			}
			return p;
		}
	}
	return NULL;
}

const void *
of_get_property(const struct device_node *np, const char *name, int *lenp)
{
	const struct property *p = of_find_property(np, name, lenp);
	return p == NULL ? NULL : p->value;
}

int
of_property_read_u32_index(const struct device_node *np, const char *name, u32 index, u32 *out)
{
	int len = 0;
	const uint8_t *v = of_get_property(np, name, &len);

	if (v == NULL || out == NULL || (size_t)(index + 1) * 4 > (size_t)len) {
		return -EINVAL;
	}
	v += (size_t)index * 4;
	*out = (u32)v[0] << 24 | (u32)v[1] << 16 | (u32)v[2] << 8 | (u32)v[3];
	return 0;
}

int
of_property_read_u8_array(const struct device_node *np, const char *name, u8 *out, size_t count)
{
	int len = 0;
	const void *v = of_get_property(np, name, &len);

	if (v == NULL || out == NULL) {
		return -EINVAL;
	}
	if ((size_t)len < count) {
		return -EOVERFLOW;
	}
	memcpy(out, v, count);
	return 0;
}

int
of_property_read_u8(const struct device_node *np, const char *name, u8 *out)
{
	return of_property_read_u8_array(np, name, out, 1);
}

int
of_property_read_string(const struct device_node *np, const char *name, const char **out)
{
	int len = 0;
	const char *s = of_get_property(np, name, &len);

	if (s == NULL || len <= 0 || out == NULL) {
		return -EINVAL;
	}
	if (s[len - 1] != '\0') {
		return -EILSEQ;
	}
	*out = s;
	return 0;
}

int
of_property_read_string_index(const struct device_node *np, const char *name, int index, const char **out)
{
	int len = 0;
	const char *s = of_get_property(np, name, &len);
	const char *end = s != NULL ? s + len : NULL;

	if (s == NULL || index < 0 || out == NULL) {
		return -EINVAL;
	}
	for (int i = 0; i < index; i++) {
		size_t l = strnlen(s, (size_t)(end - s));
		if (s + l >= end) {
			return -ENODATA;
		}
		s += l + 1;
	}
	if (s >= end) {
		return -ENODATA;
	}
	*out = s;
	return 0;
}

bool
of_device_is_compatible(const struct device_node *np, const char *compatible)
{
	int len = 0;
	const char *list = of_get_property(np, "compatible", &len);

	if (list == NULL || compatible == NULL || len <= 0) {
		return false;
	}
	for (const char *s = list, *end = list + len; s < end; s += strnlen(s, (size_t)(end - s)) + 1) {
		if (s + strnlen(s, (size_t)(end - s)) >= end) {
			break;
		}
		if (strcmp(s, compatible) == 0) {
			return true;
		}
	}
	return false;
}

bool
of_machine_is_compatible(const char *compatible)
{
	(void)compatible;
	return false;
}

struct device_node *
of_get_child_by_name(const struct device_node *np, const char *name)
{
	if (np == NULL || name == NULL) {
		return NULL;
	}
	for (struct device_node *c = np->child; c != NULL; c = c->sibling) {
		if (c->name != NULL && strcmp(c->name, name) == 0) {
			return c;
		}
	}
	return NULL;
}

struct device_node *
of_find_node_by_phandle(phandle handle)
{
	(void)handle;
	return NULL;
}

struct device_node *
of_parse_phandle(const struct device_node *np, const char *name, int index)
{
	(void)np; (void)name; (void)index;
	return NULL;
}

const struct of_device_id *
of_match_node(const struct of_device_id *matches, const struct device_node *np)
{
	for (; matches != NULL && matches->compatible[0] != '\0'; matches++) {
		if (of_device_is_compatible(np, matches->compatible)) {
			return matches;
		}
	}
	return NULL;
}

int
of_dma_configure(struct device *dev, struct device_node *np, bool force_dma)
{
	(void)dev; (void)np; (void)force_dma;
	return 0;
}

const void *
of_device_get_match_data(const struct device *dev)
{
	const struct of_device_id *match;

	if (dev == NULL || dev->of_node == NULL || dev->driver == NULL || dev->driver->of_match_table == NULL) {
		return NULL;
	}
	match = of_match_node(dev->driver->of_match_table, dev->of_node);
	return match == NULL ? NULL : match->data;
}

const void *
device_get_match_data(const struct device *dev)
{
	return of_device_get_match_data(dev);
}

int
device_property_read_u32(struct device *dev, const char *name, u32 *val)
{
	if (dev == NULL || dev->of_node == NULL) {
		return -ENODEV;
	}
	return of_property_read_u32(dev->of_node, name, val);
}

int
device_property_read_u64(struct device *dev, const char *name, u64 *val)
{
	int len = 0;
	const u8 *v;

	if (dev == NULL || dev->of_node == NULL || val == NULL) {
		return -ENODEV;
	}
	v = of_get_property(dev->of_node, name, &len);
	if (v == NULL || len < 4) {
		return -EINVAL;
	}
	if (len >= 8) {
		*val = 0;
		for (int i = 0; i < 8; i++) {
			*val = (*val << 8) | v[i];
		}
	} else {
		*val = (u64)v[0] << 24 | (u64)v[1] << 16 | (u64)v[2] << 8 | v[3];
	}
	return 0;
}

int
device_property_read_string(struct device *dev, const char *name, const char **val)
{
	if (dev == NULL || dev->of_node == NULL) {
		return -ENODEV;
	}
	return of_property_read_string(dev->of_node, name, val);
}

bool
device_property_present(struct device *dev, const char *name)
{
	return dev != NULL && dev->of_node != NULL && of_property_read_bool(dev->of_node, name);
}

int
of_reserved_mem_region_to_resource(const struct device_node *np, unsigned int index, struct resource *res)
{
	/* davinci's wlan_msa_mem: the memory the modem's WLAN PD (and its SCM VMIDs) use (mainline sm7150-xiaomi-davinci.dtsi) */
	if (np == NULL || res == NULL || index != 0 || !of_device_is_compatible(np, "qcom,wcn3990-wifi")) {
		return -ENODEV;
	}
	res->start = 0x97d00000ull;
	res->end = 0x97d00000ull + 0x180000ull - 1;
	res->flags = IORESOURCE_MEM;
	res->name = "wlan_msa_mem";
	return 0;
}

int
of_address_to_resource(struct device_node *np, int index, struct resource *r)
{
	(void)np; (void)index; (void)r;
	return -ENODEV;
}

const void *
of_get_address(struct device_node *np, int index, u64 *size, unsigned int *flags)
{
	(void)np; (void)index; (void)size; (void)flags;
	return NULL;
}

u64
of_translate_address(struct device_node *np, const void *addr)
{
	(void)np; (void)addr;
	return ~0ull;
}
