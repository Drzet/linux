/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Test-only contract; no physical Oneli claims. */
#ifndef _LINUX_ONELI_DIRECT_QEMU_H
#define _LINUX_ONELI_DIRECT_QEMU_H
#include <linux/init.h>
#include <linux/panic.h>
#include <linux/types.h>
#include <linux/kconfig.h>

enum { DQ_NORMAL, DQ_REG_FAIL, DQ_ACT_FAIL };
#ifdef CONFIG_ARM64_ONELI_DIRECT_QEMU
extern int oneli_direct_fault __initdata;
void __init oneli_direct_header_protect(void);
void __init oneli_direct_post_map(void);
static inline bool dq_enabled(void) { return true; }
static inline bool dq_fault(int which) { return oneli_direct_fault == which; }
#else
static inline bool dq_enabled(void) { return false; }
static inline bool dq_fault(int which) { return false; }
static inline void oneli_direct_header_protect(void) {}
static inline void oneli_direct_post_map(void) {}
#endif
static inline void dq_stop(const char *stage, const char *name, int err)
{
	if (dq_enabled())
		panic("DQ STOP stage=%s name=%s err=%d", stage, name, err);
}
#endif
