/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef ONELI_FDT_STATUS_H
#define ONELI_FDT_STATUS_H
/* Stable v1 nonsecret result codes. Stored outside transaction capacity. */
enum oneli_fdt_status {
	ONELI_UNRUN = 0, ONELI_SELECTED = 1, ONELI_BOUNDS = 2,
	ONELI_MALFORMED = 3, ONELI_IDENTITY = 4, ONELI_MEMORY = 5,
	ONELI_CHOSEN = 6, ONELI_PLACEMENT = 7, ONELI_RESERVATION = 8,
	ONELI_UNSUPPORTED = 9, ONELI_DYNAMIC = 10, ONELI_SPACE = 11,
	ONELI_TEMPLATE = 12,
};
struct oneli_fdt_report {
	u64 status;
	u64 valid;
};
#endif
