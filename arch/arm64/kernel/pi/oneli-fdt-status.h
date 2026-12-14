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
/* Independent v1 reason ABI: only fixed site IDs, no loader contents. */
enum oneli_fdt_reason {
	ONELI_REASON_NONE = 0,
	ONELI_REASON_ROOT_SHAPE = 1,
	ONELI_REASON_DDR_CHILDREN = 2,
	ONELI_REASON_DDR_KEYS = 3,
	ONELI_REASON_MEM_OFFLINE = 4,
	ONELI_REASON_EFI = 5,
	ONELI_REASON_PLACEHOLDER_METADATA = 6,
	ONELI_REASON_PLACEHOLDER_DYNAMIC = 7,
	ONELI_REASON_DYNAMIC_POOL = 8,
	ONELI_REASON_PLACEHOLDER_FIXED = 9,
	ONELI_REASON_RAMOOPS_LAYOUT = 10,
	ONELI_REASON_FIXED_PROPERTIES = 11,
	ONELI_REASON_FIXED_COMPATIBLE = 12,
	ONELI_REASON_UNKNOWN = 13,
};
static inline u64 oneli_reason_code(u64 status, u64 reason)
{
	if (status != ONELI_UNSUPPORTED)
		return ONELI_REASON_NONE;
	if (reason < ONELI_REASON_ROOT_SHAPE ||
	    reason > ONELI_REASON_FIXED_COMPATIBLE)
		return ONELI_REASON_UNKNOWN;
	return reason;
}
/* Independent v1 CHOSEN site ABI. No input-derived data. */
enum oneli_chosen_site {
	ONELI_SITE_NONE = 0,
	ONELI_SITE_SHAPE = 1,
	ONELI_SITE_KEYS = 2,
	ONELI_SITE_MMI = 3,
	ONELI_SITE_ARGS_SHAPE = 4,
	ONELI_SITE_ARGS_SYNTAX = 5,
	ONELI_SITE_ARGS_FORBIDDEN = 6,
	ONELI_SITE_LINUX_STDOUT = 7,
	ONELI_SITE_STDOUT = 8,
	ONELI_SITE_TEMPLATE_CONSOLE = 9,
	ONELI_SITE_KASLR = 10,
	ONELI_SITE_RNG = 11,
	ONELI_SITE_INITRD_SHAPE = 12,
	ONELI_SITE_INITRD_RANGE = 13,
	ONELI_SITE_INITRD_WINDOW = 14,
};
static inline u64 oneli_site_code(u64 status, u64 valid, u64 site)
{
	return status == ONELI_CHOSEN && valid == 1 &&
		site >= ONELI_SITE_SHAPE && site <= ONELI_SITE_INITRD_WINDOW ? site : 0;
}
struct oneli_fdt_report {
	u64 status;
	u64 valid;
};
#endif
