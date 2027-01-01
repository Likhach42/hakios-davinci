#ifndef _LX_LINUX_PWRSEQ_CONSUMER_H_
#define _LX_LINUX_PWRSEQ_CONSUMER_H_
#include <linux/device.h>
struct pwrseq_desc;
struct pwrseq_desc *devm_pwrseq_get(struct device *dev, const char *name);
int pwrseq_power_on(struct pwrseq_desc *p);
int pwrseq_power_off(struct pwrseq_desc *p);
#endif
