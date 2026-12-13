/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Included only by of_reserved_mem.c under the test-only option.
 * Verify the exact R53 input contract; the real OF/memblock path applies it.
 */
int oneli_direct_fault __initdata;
static bool dq_alt __initdata;
static unsigned dq_headers __initdata;
static u64 dq_header_base[2] __initdata, dq_header_size[2] __initdata;
static unsigned dq_dynamic_count __initdata;
static u64 dq_alloc_base[DQ_POOLS] __initdata;

static u64 dq_u64(const void *p)
{
	fdt64_t x;
	memcpy(&x,p,8);
	return fdt64_to_cpu(x);
}
static bool dq_overlap(u64 a,u64 z,u64 b,u64 w)
{
	return a < b+w && b < a+z;
}
static bool dq_prop(const void *fdt,int n,const char *k,const void *v,int size)
{
	int len;
	const void *p=fdt_getprop(fdt,n,k,&len);
	return p && len==size && (!size || !memcmp(p,v,size));
}
static bool dq_flag(const void *fdt,int n,const char *k,bool expected)
{
	int len;
	const void *p=fdt_getprop(fdt,n,k,&len);
	return expected ? p && len==0 : !p && len==-FDT_ERR_NOTFOUND;
}
static bool dq_num(const void *fdt,int n,const char *k,u64 v)
{
	fdt64_t c=cpu_to_fdt64(v);
	return dq_prop(fdt,n,k,&c,sizeof(c));
}
static bool dq_pair(const void *fdt,int n,const char *k,u64 a,u64 z)
{
	fdt64_t c[2]={cpu_to_fdt64(a),cpu_to_fdt64(z)};
	return dq_prop(fdt,n,k,c,sizeof(c));
}
static bool dq_string(const void *fdt,int n,const char *k,const char *s)
{
	return dq_prop(fdt,n,k,s,strlen(s)+1);
}
static bool dq_bank(u64 a,u64 z)
{
	return z && a+z>a &&
		((a>=0x40000000ULL && a+z<=0xef000000ULL) ||
		 (dq_alt && a>=0x100000000ULL && a+z<=0x102800000ULL) ||
		 (a>=0x110000000ULL && a+z<=0x113800000ULL));
}
/* Full interval coverage, not memblock_is_region_reserved's intersection. */
static bool dq_covered(struct memblock_type *t,u64 a,u64 z,int nomap)
{
	u64 cur=a,end=a+z;
	for (unsigned long i=0;i<t->cnt && cur<end;i++) {
		struct memblock_region *r=&t->regions[i];
		u64 re=r->base+r->size;
		if (re<=cur) continue;
		if (r->base>cur || (nomap>=0 && !!(r->flags&MEMBLOCK_NOMAP)!=nomap))
			return false;
		cur=re;
	}
	return cur>=end;
}
static void __init dq_preflight(int rm)
{
	const void *fdt=initial_boot_params;
	const char *case_name;
	int n,len,i=0;
	fdt64_t banks[6];
	u64 a,z;
	bool baseline,partial;
	case_name=fdt_getprop(fdt,0,"test,oneli-direct-case",&len);
	if (!case_name || len<2 || len>32 || case_name[len-1] ||
	    strlen(case_name)+1!=len)
		dq_stop("preflight","case",-EINVAL);
	baseline=!strcmp(case_name,"baseline");
	partial=!strcmp(case_name,"partial-overlap");
	dq_alt=!strcmp(case_name,"alternate-fit") || partial ||
		!strcmp(case_name,"registration-fail") || !strcmp(case_name,"activation-fail");
	if (!baseline && !dq_alt && strcmp(case_name,"no-alternate-fit"))
		dq_stop("preflight","case",-EINVAL);
	if (!strcmp(case_name,"registration-fail")) oneli_direct_fault=DQ_REG_FAIL;
	if (!strcmp(case_name,"activation-fail")) oneli_direct_fault=DQ_ACT_FAIL;
	banks[0]=cpu_to_fdt64(0x40000000ULL);
	banks[1]=cpu_to_fdt64(0xaf000000ULL);
	banks[2]=cpu_to_fdt64(dq_alt?0x100000000ULL:0x110000000ULL);
	banks[3]=cpu_to_fdt64(dq_alt?0x2800000ULL:0x3800000ULL);
	banks[4]=cpu_to_fdt64(0x110000000ULL);
	banks[5]=cpu_to_fdt64(0x3800000ULL);
	n=fdt_path_offset(fdt,"/memory@40000000");
	if (n<0 || !dq_prop(fdt,n,"reg",banks,dq_alt?48:32) ||
	    !dq_string(fdt,n,"device_type","memory") ||
	    fdt_getprop(fdt,n,"linux,usable-memory",NULL))
		dq_stop("preflight","banks",-EINVAL);
	/* No other memory nodes, no zero/invented banks. */
	fdt_for_each_subnode(n,fdt,0) {
		const char *type=fdt_getprop(fdt,n,"device_type",&len);
		if (type && len==7 && !memcmp(type,"memory",7) &&
		    strcmp(fdt_get_name(fdt,n,NULL),"memory@40000000"))
			dq_stop("preflight","extra-memory",-EINVAL);
	}
	/* Effective banks after architecture clipping, before NOMAP splits. */
	if (memblock.memory.cnt!=(dq_alt?3:2) ||
	    !dq_covered(&memblock.memory,0x40000000ULL,0xaf000000ULL,0) ||
	    !dq_covered(&memblock.memory,0x110000000ULL,0x3800000ULL,0) ||
	    (dq_alt && !dq_covered(&memblock.memory,0x100000000ULL,0x2800000ULL,0)))
		dq_stop("preflight","effective-banks",-EINVAL);
	if (dt_root_addr_cells!=2 || dt_root_size_cells!=2 ||
	    CMA_MIN_ALIGNMENT_BYTES!=0x200000 || CONFIG_CMA_AREAS<DQ_POOLS)
		dq_stop("preflight","config",-EINVAL);
	fdt_for_each_subnode(n,fdt,rm) {
		const char *name=fdt_get_name(fdt,n,NULL);
		if (i<DQ_FIXED) {
			const struct dq_fixed_spec *f=&dq_fixed_specs[i];
			if (!name || strcmp(name,f->name) ||
			    !dq_pair(fdt,n,"reg",f->base,f->size) ||
			    !dq_flag(fdt,n,"no-map",f->nomap) ||
			    !dq_flag(fdt,n,"reusable",false) ||
			    fdt_getprop(fdt,n,"compatible",NULL) ||
			    fdt_getprop(fdt,n,"size",NULL) ||
			    !dq_bank(f->base,f->size) ||
			    memblock_is_region_reserved(f->base,f->size))
				dq_stop("preflight","fixed",-EINVAL);
		} else if (i<DQ_FIXED+DQ_POOLS) {
			const struct dq_pool_spec *p=&dq_pool_specs[i-DQ_FIXED];
			if (!name || strcmp(name,p->name) ||
			    !dq_string(fdt,n,"compatible","shared-dma-pool") ||
			    !dq_flag(fdt,n,"reusable",true) ||
			    !dq_flag(fdt,n,"no-map",false) ||
			    !dq_flag(fdt,n,"linux,cma-default",p->def) ||
			    !dq_num(fdt,n,"size",p->size) ||
			    !dq_pair(fdt,n,"alloc-ranges",p->start,p->end-p->start) ||
			    (p->align ? !dq_num(fdt,n,"alignment",p->align) :
			     fdt_getprop(fdt,n,"alignment",NULL)!=NULL) ||
			    fdt_getprop(fdt,n,"reg",NULL))
				dq_stop("preflight","pool",-EINVAL);
		} else dq_stop("preflight","extra-region",-EINVAL);
		if (!of_fdt_device_is_available(fdt,n))
			dq_stop("preflight","disabled",-EINVAL);
		i++;
	}
	if (i!=DQ_FIXED+DQ_POOLS)
		dq_stop("preflight","count",-EINVAL);
	if (fdt_num_mem_rsv(fdt)!=(baseline?0:2))
		dq_stop("preflight","headers",-EINVAL);
	dq_headers=baseline?0:2;
	for (i=0;i<dq_headers;i++) {
		if (fdt_get_mem_rsv(fdt,i,&a,&z) || !dq_bank(a,z) || ((a|z)&4095) ||
		    memblock_is_region_reserved(a,z))
			dq_stop("preflight","header-bounds",-EINVAL);
		dq_header_base[i]=a; dq_header_size[i]=z;
		if (i==0 && (a!=0x110000000ULL || z!=0x2800000ULL))
			dq_stop("preflight","competitor",-EINVAL);
		for (int j=0;j<DQ_FIXED;j++) {
			const struct dq_fixed_spec *f=&dq_fixed_specs[j];
			if (dq_overlap(a,z,f->base,f->size) &&
			    (a!=f->base || z!=f->size))
				dq_stop("partial-overlap","header",-EINVAL);
		}
		if (i==1 && (a!=0x80000000ULL || z!=0x600000ULL))
			dq_stop("preflight","duplicate",-EINVAL);
	}
	if (partial)
		dq_stop("preflight","partial-not-detected",-EINVAL);
	pr_info("DQ PREFLIGHT case=%s x0=%llx fixed=42 pools=14 cma_min=%lu slots=%d\n",
		case_name,(unsigned long long)initial_boot_params_pa,
		(unsigned long)CMA_MIN_ALIGNMENT_BYTES,CONFIG_CMA_AREAS);
}
/* Called between the original fixed and dynamic loops. */
void __init oneli_direct_header_protect(void)
{
	for (int i=0;i<dq_headers;i++) {
		int err=memblock_reserve(dq_header_base[i],dq_header_size[i]);
		if (err) dq_stop("header-reserve","header",err);
		if (!dq_covered(&memblock.reserved,dq_header_base[i],dq_header_size[i],-1))
			dq_stop("header-coverage","header",-EINVAL);
		pr_info("DQ HEADER base=%llx size=%llx\n",
			(unsigned long long)dq_header_base[i],(unsigned long long)dq_header_size[i]);
	}
}
static void __init dq_check_fixed(const char *phase)
{
	for (int i=0;i<DQ_FIXED;i++) {
		const struct dq_fixed_spec *f=&dq_fixed_specs[i];
		bool ok=dq_covered(f->nomap?&memblock.memory:&memblock.reserved,
				   f->base,f->size,f->nomap?1:-1);
		if (!ok) dq_stop("fixed-coverage",f->name,-EINVAL);
		pr_info("DQ FIXED phase=%s name=%s base=%llx size=%llx nomap=%d\n",
			phase,f->name,(unsigned long long)f->base,(unsigned long long)f->size,f->nomap);
	}
	for (int i=0;i<dq_headers;i++)
		if (!dq_covered(&memblock.reserved,dq_header_base[i],dq_header_size[i],-1))
			dq_stop("header-coverage","header",-EINVAL);
}
static void __init dq_allocated(const char *name,u64 base,u64 size,u64 align)
{
	unsigned i=dq_dynamic_count;
	const struct dq_pool_spec *p;
	if (i>=DQ_POOLS) dq_stop("allocation","extra",-EINVAL);
	p=&dq_pool_specs[i];
	if (strcmp(name,p->name) || size!=p->size || align!=max_t(u64,p->align,0x200000ULL) ||
	    base%align || !dq_bank(base,size) || base<p->start || base+size>p->end ||
	    !dq_covered(&memblock.memory,base,size,0) ||
	    !dq_covered(&memblock.reserved,base,size,-1))
		dq_stop("allocation-geometry",name,-EINVAL);
	for (int j=0;j<DQ_FIXED;j++)
		if (dq_overlap(base,size,dq_fixed_specs[j].base,dq_fixed_specs[j].size))
			dq_stop("allocation-fixed",name,-EINVAL);
	for (int j=0;j<dq_headers;j++)
		if (dq_overlap(base,size,dq_header_base[j],dq_header_size[j]))
			dq_stop("allocation-header",name,-EINVAL);
	for (int j=0;j<i;j++)
		if (dq_overlap(base,size,dq_alloc_base[j],dq_pool_specs[j].size))
			dq_stop("allocation-pool",name,-EINVAL);
	dq_alloc_base[i]=base; dq_dynamic_count++;
	pr_info("DQ ALLOC name=%s base=%llx size=%llx align=%llx\n",name,
		(unsigned long long)base,(unsigned long long)size,(unsigned long long)align);
}
void __init oneli_direct_post_map(void)
{
	dq_check_fixed("post-map");
	if (dq_dynamic_count!=DQ_POOLS)
		dq_stop("post-map","allocation-count",-EINVAL);
	pr_info("DQ POSTMAP PASS\n");
}
