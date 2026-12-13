/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Bounded FDT walk reused from the opt-in Oneli adapter, K=87a3382f.
 * Only for QEMU synthetic input; backing is a loader/host precondition.
 */
#define DQ_BOOT_LOW 0x40000000ULL
#define DQ_BOOT_END 0x60000000ULL
#define MAX_DT (2u << 20)
#define MAX_HEADER 64
#define MAX_NODES 8192
#define MAX_PROPS 65536
#define MAX_DEPTH 64
struct input { const void *p; size_t n; };
static u64 __init be64(const void *p)
{
	fdt64_t x;
	memcpy(&x,p,sizeof(x));
	return fdt64_to_cpu(x);
}
static bool __init bounded(struct input a)
{
	return a.p && !((unsigned long)a.p % 8) &&
		a.n >= sizeof(struct fdt_header) && a.n <= MAX_DT &&
		(unsigned long)a.p <= ULONG_MAX-a.n;
}
static bool __init valid_tree(struct input a, size_t *bytes)
{
	const void *t = a.p;
	unsigned total, rs, st, ss, zst, zss, nr=0;
	int pos=0, depth=0;
	unsigned nodes=0, props=0;
	u64 children=0;
	bool closed=false;

	if (!bounded(a) || fdt_magic(t)!=FDT_MAGIC ||
	    fdt_version(t)!=17 || fdt_last_comp_version(t)>17)
		return false;
	total=fdt_totalsize(t);
	if (total<sizeof(struct fdt_header) || total>a.n || fdt_check_header(t))
		return false;
	rs=fdt_off_mem_rsvmap(t); st=fdt_off_dt_struct(t);
	ss=fdt_off_dt_strings(t); zst=fdt_size_dt_struct(t); zss=fdt_size_dt_strings(t);
	if (rs<sizeof(struct fdt_header) || rs%8 || st%4 ||
	    rs>st || st>ss || ss>total || zst>ss-st || zss>total-ss)
		return false;
	for (;;) {
		const u8 *p;
		if (st-rs<16)
			return false;
		p=(const u8 *)t+rs;
		rs+=16;
		if (!be64(p) && !be64(p+8))
			break;
		if (!be64(p+8) || ++nr>MAX_HEADER)
			return false;
	}
	for (;;) {
		int next;
		uint32_t tag=fdt_next_tag(t,pos,&next);
		if (next<0 || (unsigned)next>zst)
			return false;
		switch (tag) {
		case FDT_BEGIN_NODE: {
			const char *name=fdt_get_name(t,pos,NULL);
			if (closed || ++nodes>MAX_NODES || ++depth>MAX_DEPTH ||
			    !name || (depth==1 && *name) ||
			    (depth>1 && (!*name || memchr(name,'/',strlen(name)))))
				return false;
			if (depth>1) children|=1ULL<<(depth-2);
			children&=~(1ULL<<(depth-1));
			break;
		}
		case FDT_END_NODE:
			if (!depth)
				return false;
			closed=!--depth;
			break;
		case FDT_PROP: {
			const char *key;
			if (!depth || (children&(1ULL<<(depth-1))) ||
			    ++props>MAX_PROPS ||
			    !fdt_getprop_by_offset(t,pos,&key,NULL) || !*key)
				return false;
			break;
		}
		case FDT_NOP:
			break;
		case FDT_END:
			if (!closed || (unsigned)next!=zst)
				return false;
			*bytes=total;
			return true;
		default:
			return false;
		}
		pos=next;
	}
}

static bool __init dq_exact(const void *fdt,int n,const char *k,const char *expected)
{
	int len;
	const void *p=fdt_getprop(fdt,n,k,&len);
	return p && len==strlen(expected)+1 && !memcmp(p,expected,len);
}
static bool __init dq_pi_ok(const void *fdt, phys_addr_t mapped_end)
{
	size_t bytes;
	int chosen,len;
	const void *p;
	u64 a,b,f=(u64)fdt;
	if (f<DQ_BOOT_LOW || f>DQ_BOOT_END-MAX_DT || f%8 ||
	    mapped_end<f || mapped_end-f>MAX_DT ||
	    (u64)_text<DQ_BOOT_LOW || (u64)_end>DQ_BOOT_END ||
	    !valid_tree((struct input){fdt,mapped_end-f},&bytes))
		return false;
	if (f<(u64)_end && (u64)_text<f+bytes)
		return false;
	if (!dq_exact(fdt,0,"oneli,native-base","round47-native-base-v1") ||
	    !dq_exact(fdt,0,"oneli,native-overlay","round47-pvt-c000-v1") ||
	    !fdt_getprop(fdt,0,"test,oneli-direct-case",NULL))
		return false;
	chosen=fdt_path_offset(fdt,"/chosen");
	if (chosen<0 || !dq_exact(fdt,chosen,"bootargs",
	    "console=ttyAMA0 earlycon=pl011,0x9000000 rdinit=/init nokaslr panic=-1") ||
	    fdt_getprop(fdt,chosen,"kaslr-seed",NULL) ||
	    fdt_getprop(fdt,chosen,"rng-seed",NULL) ||
	    fdt_getprop(fdt,chosen,"linux,usable-memory-range",NULL) ||
	    fdt_getprop(fdt,chosen,"linux,kho-fdt",NULL))
		return false;
	p=fdt_getprop(fdt,chosen,"linux,initrd-start",&len);
	if (!p || len!=8)
		return false;
	a=be64(p);
	p=fdt_getprop(fdt,chosen,"linux,initrd-end",&len);
	if (!p || len!=8)
		return false;
	b=be64(p);
	return a>=DQ_BOOT_LOW && a<b && b<=DQ_BOOT_END &&
		!(a<(u64)_end && (u64)_text<b) && !(a<f+bytes && f<b);
}
