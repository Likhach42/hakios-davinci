#ifndef _FAKE_OSCACHECONTROL_H
#define _FAKE_OSCACHECONTROL_H
#include <stddef.h>
static inline void sys_icache_invalidate(void *start, size_t len) { (void)start; (void)len; }
#endif
