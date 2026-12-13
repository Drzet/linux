// SPDX-License-Identifier: GPL-2.0-or-later
#include <linux/mm.h>
#include "pi.h"
#include "oneli-fdt-test.h"
#include "oneli-fdt-virt-trace.h"

extern u8 oneli_fdt_template[], oneli_fdt_template_end[];
extern u8 oneli_fdt_scratch[], oneli_fdt_scratch_end[];
extern u8 oneli_fdt_output[], oneli_fdt_output_end[];

static struct oneli_virt_trace *trace(void)
{
	return (void *)(oneli_fdt_output_end - sizeof(struct oneli_virt_trace));
}

/* Bounded equality witness only. Do not retain or print source hashes. */
static u64 checksum(const u8 *p, size_t n)
{
	u64 h = 14695981039346656037ULL;
	while (n--)
		h = (h ^ *p++) * 1099511628211ULL;
	return h;
}

phys_addr_t oneli_fdt_test_select(phys_addr_t fdt, phys_addr_t mapped_end)
{
	unsigned long image_start = (unsigned long)_text;
	unsigned long image_end = (unsigned long)_end;
	unsigned long source = fdt & PAGE_MASK;
	unsigned long source_end;
	struct placement placement;
	struct oneli_virt_trace *r = trace();
	u64 before;
	size_t bytes;
	phys_addr_t selected = fdt;

	memset(r, 0, sizeof(*r));
	r->original = r->selected = fdt;
	if (mapped_end < fdt || mapped_end - fdt < sizeof(struct fdt_header) ||
	    fdt > ULONG_MAX - FDT_TEST_BYTES - (PAGE_SIZE - 1) ||
	    fdt_check_header((void *)fdt))
		return fdt;

	bytes = fdt_totalsize((void *)fdt);
	if (bytes < sizeof(struct fdt_header) || bytes > mapped_end - fdt ||
	    bytes > MAX_DT)
		return fdt;

	r->source_bytes = bytes;
	before = checksum((void *)fdt, bytes);
	source_end = PAGE_ALIGN(fdt + FDT_TEST_BYTES);
	if (mapped_end - fdt >= FDT_TEST_BYTES &&
	    !(source < image_end && image_start < source_end)) {
		placement = (struct placement){
			.image = { image_start, image_end - image_start },
			.source = { source, source_end - source },
		};
		selected = select_fdt((struct input){ oneli_fdt_template,
				oneli_fdt_template_end - oneli_fdt_template },
			  (struct input){ (void *)fdt, mapped_end - fdt },
			  (struct buffer){ oneli_fdt_output,
				(u8 *)r - oneli_fdt_output },
			  (struct buffer){ oneli_fdt_scratch,
				oneli_fdt_scratch_end - oneli_fdt_scratch },
			  &placement);
	}

	r->selected = selected;
	if (selected == fdt) {
		r->rejected_unchanged = before == checksum((void *)fdt, bytes);
	} else {
		/* The emulator fixture explicitly grants write ownership of its
		 * original seed. Stage already validated the exact field. */
		int len, chosen = fdt_path_offset((void *)fdt, CH);
		void *seed = fdt_getprop_w((void *)fdt, chosen, SEED, &len);
		if (seed && len == sizeof(u64)) {
			volatile u8 *p = seed;
			for (int i = 0; i < len; i++)
				p[i] = 0;
			r->source_retired = !be64(seed);
		}
	}
	return selected;
}

void oneli_virt_after_consumers(phys_addr_t fdt, bool feature)
{
	struct oneli_virt_trace *r = trace();
	const void *t = (void *)fdt;
	const void *seed = get(t, CH, SEED, 8);

	r->early_chosen = exact(t, CH, BOOT, VIRT_BOOT_ONE) ? 1 :
			  exact(t, CH, BOOT, VIRT_BOOT_TWO) ? 2 : 0;
	r->feature = feature;
	r->seed_consumed = seed && !be64(seed);
}
