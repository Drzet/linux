// SPDX-License-Identifier: GPL-2.0-or-later
#include <linux/mm.h>
#include "pi.h"
#include "oneli-fdt-test.h"

extern u8 oneli_fdt_template[], oneli_fdt_template_end[];
extern u8 oneli_fdt_scratch[], oneli_fdt_scratch_end[];
extern u8 oneli_fdt_output[], oneli_fdt_output_end[];

phys_addr_t oneli_fdt_test_select(phys_addr_t fdt, phys_addr_t mapped_end)
{
	unsigned long image_start = (unsigned long)_text;
	unsigned long image_end = (unsigned long)_end;
	unsigned long source = fdt & PAGE_MASK;
	unsigned long source_end;
	struct placement placement;

	if (mapped_end < fdt || mapped_end - fdt < FDT_TEST_BYTES ||
	    fdt > ULONG_MAX - FDT_TEST_BYTES - (PAGE_SIZE - 1))
		return fdt;

	source_end = PAGE_ALIGN(fdt + FDT_TEST_BYTES);

	if (source < image_end && image_start < source_end)
		return fdt;

	placement = (struct placement){
		.image = { image_start, image_end - image_start },
		.source = { source, source_end - source },
	};

	return select_fdt((struct input){ oneli_fdt_template,
				oneli_fdt_template_end - oneli_fdt_template },
			  (struct input){ (void *)fdt, mapped_end - fdt },
			  (struct buffer){ oneli_fdt_output,
				oneli_fdt_output_end - oneli_fdt_output },
			  (struct buffer){ oneli_fdt_scratch,
				oneli_fdt_scratch_end - oneli_fdt_scratch },
			  &placement);
}
