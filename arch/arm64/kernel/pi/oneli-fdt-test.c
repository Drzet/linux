// SPDX-License-Identifier: GPL-2.0-or-later
#include <linux/mm.h>
#include <linux/pageblock-flags.h>
#include <linux/cma.h>
#include <asm/cpufeature.h>
#include <asm/sysreg.h>
#include "pi.h"
#include "oneli-fdt-test.h"

extern u8 oneli_fdt_template[], oneli_fdt_template_end[];
extern u8 oneli_fdt_scratch[], oneli_fdt_scratch_end[];
extern u8 oneli_fdt_output[], oneli_fdt_output_end[];
extern u64 oneli_fdt_reason;
extern u64 oneli_fdt_site;

static struct oneli_fdt_report *report(void)
{
	return (void *)(oneli_fdt_output_end-sizeof(struct oneli_fdt_report));
}
static u64 phys_limit(void)
{
	u64 mmfr0=read_sysreg(id_aa64mmfr0_el1);
	u64 parange=cpuid_feature_extract_unsigned_field(mmfr0,
							 ID_AA64MMFR0_EL1_PARANGE_SHIFT);
	unsigned bits=id_aa64mmfr0_parange_to_phys_shift(parange);
	if (bits>CONFIG_ARM64_PA_BITS) bits=CONFIG_ARM64_PA_BITS;
	return 1ULL<<bits;
}
bool oneli_fdt_test_can_map(phys_addr_t fdt)
{
	u64 limit=phys_limit();
	return fdt && !(fdt%8) && fdt<=limit-MAX_DT &&
		(fdt<(u64)_text || fdt>=(u64)_end);
}
bool oneli_fdt_test_input_valid(void)
{
	return report()->valid;
}
phys_addr_t oneli_fdt_test_select(phys_addr_t fdt, phys_addr_t mapped_end)
{
	struct oneli_fdt_report *r=report();
	size_t bytes;
	r->status=ONELI_BOUNDS;
	r->valid=0;
	oneli_fdt_reason=ONELI_REASON_NONE;
	oneli_fdt_site=ONELI_SITE_NONE;
	if (!oneli_fdt_test_can_map(fdt) || mapped_end<fdt ||
	    mapped_end-fdt<sizeof(struct fdt_header))
		return fdt;

	/* The loader must supply actual initialized RAM at x0. The ID
	 * mapping limits addressability; it does not prove backing. */
	struct input mapped={(void *)fdt,mapped_end-fdt};
	r->status=ONELI_MALFORMED;
	if (!valid_tree(mapped,&bytes))
		return fdt;
	r->valid=1;
	struct placement p={
		.image={(u64)_text,(u64)_end},
		.limit=phys_limit(),
		/* Match rmem_cma_validate, not the upper pageblock order.
		 * The option excludes variable hugepage pageblock order. */
		.cma_align=CMA_MIN_ALIGNMENT_BYTES,
	};
	if (!rounded((struct region){fdt,fdt+bytes},p.limit,&p.source)) {
		r->status=ONELI_PLACEMENT;
		return fdt;
	}
	struct result result=adapt(
		(struct input){oneli_fdt_template,oneli_fdt_template_end-oneli_fdt_template},
		(struct input){(void *)fdt,bytes},
		(struct buffer){oneli_fdt_output,(u8 *)r-oneli_fdt_output},
		(struct buffer){oneli_fdt_scratch,oneli_fdt_scratch_end-oneli_fdt_scratch},
		&p);
	r->status=result.status;
	oneli_fdt_reason=oneli_reason_code(result.status,result.reason);
	oneli_fdt_site=oneli_site_code(result.status,r->valid,result.site);
	if (result.status!=ONELI_SELECTED)
		return fdt;
	retire_seeds((void *)fdt);
	return (phys_addr_t)oneli_fdt_output;
}
