// SPDX-License-Identifier: GPL-2.0-only
/* Flip client of the built-in Oneli system watchdog. It never directly
 * arms, pets or disarms Gunyah. The enclosing output mutex serializes
 * this single fixed-device lease.
 */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneli_watchdog.h>
#include <linux/watchdog.h>

static bool watching;
static u64 flip_token;
static struct watchdog_device wdd;
static atomic_t watch_claimed = ATOMIC_INIT(0);

static int core_start(struct watchdog_device *w)
{
	int ret;

	if (watching || !try_module_get(THIS_MODULE))
		return -EBUSY;
	ret = oneli_watchdog_flip_join(&flip_token);
	if (ret) {
		module_put(THIS_MODULE);
		return ret;
	}
	watching = true;
	return 0;
}

static int core_ping(struct watchdog_device *w)
{
	return watching ? oneli_watchdog_flip_heartbeat(flip_token) : -EIO;
}

static int core_stop(struct watchdog_device *w)
{
	int ret;

	if (!watching)
		return 0;
	/* Only after enclosing stop_outputs() confirmed off. */
	ret = oneli_watchdog_flip_leave(flip_token);
	if (ret)
		return ret;
	watching = false;
	flip_token = 0;
	module_put(THIS_MODULE);
	return 0;
}

static s64 oneli_watchcat_age_ms(void)
{
	return watching ? oneli_watchdog_flip_age(flip_token) : -1;
}

static void release_watch_claim(void *unused)
{
	if (!watching)
		atomic_set(&watch_claimed, 0);
}

static int claim_watch(struct device *dev)
{
	if (atomic_cmpxchg(&watch_claimed, 0, 1))
		return -EBUSY;
	return devm_add_action_or_reset(dev, release_watch_claim, NULL);
}

static int __init core_init(void)
{
	if (!of_machine_is_compatible("motorola,oneli"))
		return -ENODEV;
	/* The shared backend owns the system timeout, not this client. */
	return 0;
}

static void core_exit(void)
{
	WARN_ON(watching);
}
