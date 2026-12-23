#ifndef _LX_LINUX_REMOTEPROC_QCOM_RPROC_H_
#define _LX_LINUX_REMOTEPROC_QCOM_RPROC_H_
#include <linux/notifier.h>
enum qcom_ssr_notify_type {
	QCOM_SSR_BEFORE_POWERUP,
	QCOM_SSR_AFTER_POWERUP,
	QCOM_SSR_BEFORE_SHUTDOWN,
	QCOM_SSR_AFTER_SHUTDOWN,
};
struct qcom_ssr_notify_data { bool crashed; };
void *qcom_register_ssr_notifier(const char *name, struct notifier_block *nb);
int qcom_unregister_ssr_notifier(void *notifier, struct notifier_block *nb);
#endif
