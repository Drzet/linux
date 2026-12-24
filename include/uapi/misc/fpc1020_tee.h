/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * /dev/fpc1020: power, reset and interrupt of a fingerprint sensor whose SPI
 * bus belongs to a trusted application. Opening it powers the sensor. read()
 * returns a __u32 with the interrupts since the last read. The two calls below
 * have the numbers and meaning of OpenDuo's fpc1020_tee driver (patch 0150).
 */
#ifndef _UAPI_MISC_FPC1020_TEE_H
#define _UAPI_MISC_FPC1020_TEE_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FPC1020_IOC_MAGIC	0xB9
/* Reset pulse, returns the level of the interrupt line after it. */
#define FPC1020_IOC_RESET	_IOR(FPC1020_IOC_MAGIC, 0x01, __u32)
/* Level of the interrupt line now. */
#define FPC1020_IOC_IRQ_LEVEL	_IOR(FPC1020_IOC_MAGIC, 0x02, __u32)

#endif
