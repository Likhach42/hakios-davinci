/*
 * Included before every file of the driver. FreeBSD's 802.11 headers define the access categories
 * (WME_AC_BE ...) as macros and ath11k's core.h declares them as an enumeration with the same values:
 * the headers are read first, here, and the macros dropped, so the driver's own declaration stands.
 */
#include <net/mac80211.h>
#undef WME_AC_BE
#undef WME_AC_BK
#undef WME_AC_VI
#undef WME_AC_VO
#undef WME_NUM_AC
#include <lx_more.h>
#include <linux/delay.h>
#include <linux/spinlock.h>
#include <linux/cleanup.h>
/* Linux 7.0 has spin_lock_bh() guards; FreeBSD 15.1's LinuxKPI has only spinlock_irqsave. */
DEFINE_LOCK_GUARD_1(spinlock_bh, spinlock_t,
    spin_lock_bh(_T->lock), spin_unlock_bh(_T->lock))
#ifndef trace_ath_log
#define trace_ath_log(_wiphy, _vaf) do { (void)(_wiphy); (void)(_vaf); } while (0)
#endif
