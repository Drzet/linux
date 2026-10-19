/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Host-only hooks for including the EXACT production earlycon .c into a
 * libfdt-backed test translation unit. No stubs are linked into the kernel.
 * libfdt traversal is real; OF translation and physical mapping are mocked.
 */
#ifndef SIMPLEFB_EARLYCON_HOST_SHIM_H
#define SIMPLEFB_EARLYCON_HOST_SHIM_H
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <libfdt.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef fdt32_t __be32;

#define __ref
#define __init
#define early_initcall(fn)
#define late_initcall(fn)
#define EARLYCON_DECLARE(name, fn)
#define PAGE_KERNEL 0
#define MEMREMAP_WC 1
#define OF_BAD_ADDR UINT64_MAX
#define BITS_TO_BYTES(n) (((n) + 7) / 8)
#define pgprot_writecombine(x) (x)
#define pgprot_val(x) (x)
#define be32_to_cpup(p) fdt32_to_cpu(*(p))
#define be32_to_cpu(x) fdt32_to_cpu(x)
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))

struct console {
	void (*write)(struct console *, const char *, unsigned int);
};
struct earlycon_device { struct console *con; };
struct font_desc {
	int width, height, charcount;
	const u8 *data;
};
static inline void memset32(void *ptr, u32 value, size_t n)
{
	u32 *p = ptr;
	while (n--)
		*p++ = value;
}
extern const void *initial_boot_params;
int of_get_flat_dt_root(void);
int of_get_flat_dt_subnode_by_name(int node, const char *name);
int of_flat_dt_is_compatible(int node, const char *compatible);
const void *of_get_flat_dt_prop(int node, const char *name, int *len);
u64 of_flat_dt_translate_address(int node);
const struct font_desc *find_font(const char *name);
const struct font_desc *get_default_font(int x, int y, unsigned int *a,
					 unsigned int *b);
bool console_is_registered(const struct console *con);
void *early_memremap_prot(u64 address, unsigned long length, unsigned long prot);
void early_memunmap(void *address, unsigned long length);
void *memremap(u64 address, size_t length, int flags);
void memunmap(void *address);
#endif
