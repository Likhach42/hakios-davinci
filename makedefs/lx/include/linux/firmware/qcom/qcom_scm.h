#ifndef _LX_LINUX_FIRMWARE_QCOM_QCOM_SCM_H_
#define _LX_LINUX_FIRMWARE_QCOM_QCOM_SCM_H_
#include <linux/types.h>
#define QCOM_SCM_VMID_HLOS 3
#define QCOM_SCM_VMID_MSS_MSA 15
#define QCOM_SCM_VMID_WLAN 24
#define QCOM_SCM_VMID_WLAN_CE 25
#define QCOM_SCM_PERM_RW 6
struct qcom_scm_vmperm { int vmid; int perm; };
int qcom_scm_assign_mem(phys_addr_t addr, size_t size, u64 *src_perms,
    struct qcom_scm_vmperm *dst_perms, unsigned int dst_perms_count);
#endif
