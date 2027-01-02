/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONELI_WATCHDOG_H
#define _LINUX_ONELI_WATCHDOG_H
#include <linux/types.h>
#include <linux/errno.h>
#include <linux/kconfig.h>

/* Call under flip's output lock. Join only after confirmed inhibit; leave
 * only after CE, both paths and charge state are confirmed off.
 */
#if IS_ENABLED(CONFIG_ONELI_GUNYAH_WATCHDOG)
int oneli_watchdog_flip_join(u64 *token);
int oneli_watchdog_flip_heartbeat(u64 token);
s64 oneli_watchdog_flip_age(u64 token);
int oneli_watchdog_flip_leave(u64 token);
#else
static inline int oneli_watchdog_flip_join(u64 *token) { return -ENODEV; }
static inline int oneli_watchdog_flip_heartbeat(u64 token) { return -ENODEV; }
static inline s64 oneli_watchdog_flip_age(u64 token) { return -1; }
static inline int oneli_watchdog_flip_leave(u64 token) { return -ENODEV; }
#endif
#endif
