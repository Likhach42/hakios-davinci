#ifndef _LX_LINUX_SOC_QCOM_SMEM_H_
#define _LX_LINUX_SOC_QCOM_SMEM_H_
#include <linux/types.h>
#define QCOM_SMEM_HOST_ANY 1
void *qcom_smem_get(int host, unsigned int item, size_t *size);
#endif
