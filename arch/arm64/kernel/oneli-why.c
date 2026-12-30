// SPDX-License-Identifier: GPL-2.0-only
/*
 * No storage a minute after the start: say on the screen why, so that a photo is enough. Without storage there is no
 * log, and mostly no USB either. The text comes from the ramdisk's own shell. With storage this does nothing.
 */
#include <linux/blkdev.h>
#include <linux/device/class.h>
#include <linux/init.h>
#include <linux/umh.h>
#include <linux/workqueue.h>

static char script[] =
	"exec > /dev/tty1 2>&1; echo; echo '  NO STORAGE. Please take a photo.'; "
	"read v s x < /sys/firmware/oneli_fdt_status; "
	"case $s in 1) echo '  device tree: ours';; "
	"*) echo \"  device tree: OURS WAS REFUSED, code $s $(cat /sys/firmware/oneli_fdt_reason /sys/firmware/oneli_fdt_site | tr '\\n' ' ')\";; esac; "
	"echo '  waiting:'; head -n 14 /sys/kernel/debug/devices_deferred | cut -c 1-150; "
	"echo '  last errors:'; dmesg -r | grep '^<[0-3]>' | tail -n 10 | cut -c 1-150";

static void oneli_why(struct work_struct *work)
{
	char *argv[] = { "/bin/sh", "-c", script, NULL };
	char *envp[] = { "PATH=/bin:/sbin", "HOME=/", NULL };
	struct device *disk = class_find_device_by_name(&block_class, "sda");

	if (disk) {
		put_device(disk);
		return;
	}
	call_usermodehelper(argv[0], argv, envp, UMH_WAIT_EXEC);
}
static DECLARE_DELAYED_WORK(why, oneli_why);

static int __init oneli_why_init(void)
{
	schedule_delayed_work(&why, 60 * HZ);
	return 0;
}
late_initcall(oneli_why_init);
