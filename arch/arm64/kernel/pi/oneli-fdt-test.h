/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Native Oneli runtime contract. Reuses Round 36/37 bounded libfdt
 * transaction and Round 38 source-entropy retirement. Firmware backing
 * is a caller/ARM64 boot protocol obligation, not established by mapping.
 * No firmware peripheral nodes or numeric phandles are transplanted.
 */
#ifdef __KERNEL__
#include <linux/libfdt.h>
#include <linux/string.h>
#define PTR_MAX ULONG_MAX
#else
#include <libfdt.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#define PTR_MAX UINTPTR_MAX
typedef uint64_t u64;
typedef unsigned char u8;
#endif
#include "oneli-fdt-status.h"

#define RM "/reserved-memory"
#define CH "/chosen"
#define MEM "/memory@a0000000"
#define MAX_DT (2u << 20)
#define CAP (256u << 10)
#define META (16u << 10)
#define PAGE 4096ULL
#define BLOCK (2ULL << 20)
#define MAX_BANKS 32
#define MAX_FIXED 192
#define MAX_STOCK 128
#define MAX_POOLS 20
#define MAX_HEADER 64
#define MAX_NODES 8192
#define MAX_PROPS 65536
#define MAX_DEPTH 64
#define CMD_BYTES 2048

struct region { u64 start, end; };
struct input { const void *p; size_t n; };
struct buffer { void *p; size_t n; };
struct placement { struct region image, source; u64 limit, cma_align; };
enum { NOMAP = 1, NATIVE = 2, PROTECTED = 4 };
struct fixed { struct region r; unsigned flags; };
struct work {
	struct region physical[MAX_BANKS], banks[MAX_BANKS], stock[MAX_STOCK];
	struct fixed fixed[MAX_FIXED];
	fdt64_t cells[2*MAX_BANKS];
	int pools[MAX_POOLS];
	unsigned np, nb, nf, ns, nd;
	unsigned default_cma;
};
struct result { enum oneli_fdt_status status; size_t bytes; bool valid;
	enum oneli_fdt_reason reason; enum oneli_chosen_site site; };

static u64 be64(const void *p)
{
	fdt64_t x;
	memcpy(&x, p, sizeof(x));
	return fdt64_to_cpu(x);
}
static uint32_t be32(const void *p)
{
	fdt32_t x;
	memcpy(&x, p, sizeof(x));
	return fdt32_to_cpu(x);
}
static bool bounded(struct input a)
{
	return a.p && !((unsigned long)a.p % 8) &&
		a.n >= sizeof(struct fdt_header) && a.n <= MAX_DT &&
		(unsigned long)a.p <= PTR_MAX-a.n;
}
static bool overlap(struct region a, struct region b)
{
	return a.start < b.end && b.start < a.end;
}
static bool within(struct region a, struct region b)
{
	return b.start <= a.start && a.start < a.end && a.end <= b.end;
}
static bool equal(struct region a, struct region b)
{
	return a.start == b.start && a.end == b.end;
}
static bool region(u64 start, u64 size, u64 limit, struct region *r)
{
	if (!size || start >= limit || size > limit-start)
		return false;
	*r = (struct region){start,start+size};
	return true;
}
static bool pair(const u8 *p, u64 limit, struct region *r)
{
	return region(be64(p), be64(p+8), limit, r);
}
static bool aligned(struct region r)
{
	return !(r.start % PAGE || r.end % PAGE);
}
static bool rounded(struct region r, u64 limit, struct region *out)
{
	if (r.end > limit-(PAGE-1) && r.end % PAGE)
		return false;
	*out = (struct region){r.start & ~(PAGE-1), (r.end+PAGE-1)&~(PAGE-1)};
	return out->start < out->end && out->end <= limit;
}
static bool in_list(struct region r, const struct region *list, unsigned count)
{
	for (unsigned i=0; i<count; i++)
		if (within(r,list[i]))
			return true;
	return false;
}
static bool insert(struct region r, struct region *list, unsigned *n, unsigned max)
{
	if (*n >= max)
		return false;
	for (unsigned i=0; i<*n; i++)
		if (overlap(r,list[i]))
			return false;
	list[(*n)++] = r;
	return true;
}
static bool in_bank(const struct work *w, struct region r)
{
	return in_list(r,w->banks,w->nb);
}
static bool whole_or_outside(const struct work *w, struct region r)
{
	if (in_bank(w,r))
		return true;
	for (unsigned i=0; i<w->nb; i++)
		if (overlap(r,w->banks[i]))
			return false;
	return true;
}
static bool occupy(struct work *w, struct region r, unsigned flags)
{
	if (w->nf >= MAX_FIXED || !whole_or_outside(w,r))
		return false;
	for (unsigned i=0; i<w->nf; i++)
		if (overlap(r,w->fixed[i].r))
			return false;
	w->fixed[w->nf++] = (struct fixed){r,flags};
	return true;
}
/* Full FDT v17 walk; accept padding, NOPs and variable node/property counts.
 * Check section extents and reservation terminator before libfdt traversal.
 */
static bool valid_tree(struct input a, size_t *bytes)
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
static const void *prop(const void *t, int n, const char *k, int *len)
{
	return fdt_getprop(t,n,k,len);
}
static bool exact(const void *t, int n, const char *k, const char *s)
{
	int len;
	const void *p=prop(t,n,k,&len);
	return p && len==(int)strlen(s)+1 && !memcmp(p,s,len);
}
static bool flag(const void *t, int n, const char *k)
{
	int len;
	return prop(t,n,k,&len) && len==0;
}
static bool has(const void *t, int n, const char *k)
{
	return prop(t,n,k,NULL)!=NULL;
}
static bool status_ok(const void *t, int n)
{
	return !has(t,n,"status") || exact(t,n,"status","ok") ||
		exact(t,n,"status","okay");
}
static bool cells2(const void *t, int n)
{
	int a,b;
	const void *p=prop(t,n,"#address-cells",&a), *q=prop(t,n,"#size-cells",&b);
	return p && q && a==4 && b==4 && be32(p)==2 && be32(q)==2;
}
/* Relevant nodes have a small, unambiguous property set. */
static bool unique_props(const void *t, int n, unsigned max)
{
	int a,b;
	unsigned count=0;
	fdt_for_each_property_offset(a,t,n) {
		const char *key;
		if (++count>max || !fdt_getprop_by_offset(t,a,&key,NULL))
			return false;
		fdt_for_each_property_offset(b,t,n) {
			const char *other;
			if (a==b)
				break;
			if (!fdt_getprop_by_offset(t,b,&other,NULL) || !strcmp(key,other))
				return false;
		}
	}
	return a==-FDT_ERR_NOTFOUND;
}
static bool key_in(const char *key, const char list[][48], unsigned n)
{
	for (unsigned i=0; i<n; i++)
		if (!strcmp(key,list[i]))
			return true;
	return false;
}
static bool props_only(const void *t, int n, const char list[][48], unsigned count)
{
	int off;
	fdt_for_each_property_offset(off,t,n) {
		const char *key;
		if (!fdt_getprop_by_offset(t,off,&key,NULL) || !key_in(key,list,count))
			return false;
	}
	return off==-FDT_ERR_NOTFOUND;
}
#define KEYS(t,n,...) ({ static const char keys[][48]={__VA_ARGS__}; \
	props_only(t,n,keys,sizeof(keys)/sizeof(*keys)); })

static bool identity(const void *t)
{
	int len;
	const u8 *board=prop(t,0,"qcom,board-id",&len);
	if (!unique_props(t,0,128) || !cells2(t,0) || !board || len!=8 ||
	    be32(board)!=0x45 || be32(board+4)!=0xc000 ||
	    fdt_node_check_compatible(t,0,"moto,oneli"))
		return false;
	const u8 *soc=prop(t,0,"qcom,msm-id",&len);
	if (!soc || len<=0 || len%8)
		return false;
	for (int i=0; i<len; i+=8)
		if (be32(soc+i)==530 && be32(soc+i+4)==0x10000)
			return true;
	return false;
}
static bool no_children(const void *t, int n)
{
	return fdt_first_subnode(t,n)==-FDT_ERR_NOTFOUND;
}
/* The adapter only uses absolute paths. Unlike the public libfdt path
 * resolver this cannot recurse through firmware-supplied aliases. */
static int absolute_path(const void *t,const char *path)
{
	int offset=0;
	if (!path || *path!='/')
		return -FDT_ERR_BADPATH;
	while (*path) {
		const char *end;
		while (*path=='/') path++;
		if (!*path) break;
		end=strchr(path,'/');
		if (!end) end=path+strlen(path);
		offset=fdt_subnode_offset_namelen(t,offset,path,end-path);
		if (offset<0) return offset;
		path=end;
	}
	return offset;
}
/*
 * Cape's optional PASR driver consumes this geometry, not the allocator.
 * Motorola removes mem-offline; refuse active/ambiguous instances below.
 * Validate the closed loader grammar, then discard. Never derive a RAM
 * bank, an exclusion or a refresh operation from these records.
 */
static bool ddr_metadata(const void *t, int n, u64 limit)
{
	static const char keys[][48]={"region0","region1","region2","region3"};
	struct region spans[4];
	unsigned count=0;
	if (!unique_props(t,n,7) ||
	    !KEYS(t,n,"phandle","linux,phandle","name",
		  "region0","region1","region2","region3"))
		return false;
	for (unsigned i=0;i<4;i++) {
		int len;
		const u8 *v=prop(t,n,keys[i],&len);
		struct region r;
		u64 offset,index,granule,g,segments;
		if (!v)
			continue;
		if (i!=count || len!=40 || !pair(v,limit,&r) || !aligned(r))
			return false;
		offset=be64(v+16); index=be64(v+24); granule=be64(v+32);
		if (offset>=r.end-r.start || offset%PAGE || index>255 ||
		    granule>0xffffffffULL || granule>(limit>>20))
			return false;
		if (!granule) {
			if (offset || index)
				return false;
		} else {
			g=granule<<20;
			if ((granule&(granule-1)) || (r.start+offset)%g ||
			    g>r.end-r.start-offset)
				return false;
			segments=(r.end-r.start-offset)/g;
			if (segments>0x100000000ULL-index)
				return false;
		}
		if (!insert(r,spans,&count,4))
			return false;
	}
	return true;
}
static bool base_name(const char *name,const char *base)
{
	size_t len=strlen(base);
	return !strncmp(name,base,len) && (!name[len] || name[len]=='@');
}
/* No alternate name, duplicate, nested instance, or ambiguous status
 * may hide an enabled PASR consumer. Only one exact disabled root node
 * (or complete absence) is accepted.
 */
static bool offline_inactive(const void *t)
{
	int n=-1, found=-1;
	while ((n=fdt_next_node(t,n,NULL))>=0) {
		const char *name=fdt_get_name(t,n,NULL);
		if (!name)
			return false;
		if (!base_name(name,"mem-offline") &&
		    fdt_node_check_compatible(t,n,"qcom,mem-offline"))
			continue;
		if (found>=0 || strcmp(name,"mem-offline") ||
		    fdt_parent_offset(t,n)!=0 || !unique_props(t,n,32) ||
		    !no_children(t,n) || !exact(t,n,"status","disabled"))
			return false;
		found=n;
	}
	return n==-FDT_ERR_NOTFOUND;
}
static enum oneli_fdt_reason unknown_memory_reason(const void *t,u64 limit)
{
	int n;
	unsigned chosen=0, rm=0;
	fdt_for_each_subnode(n,t,0) {
		const char *name=fdt_get_name(t,n,NULL);
		if (!strcmp(name,CH+1)) chosen++;
		else if (!strncmp(name,"chosen@",7)) return ONELI_REASON_ROOT_SHAPE;
		if (!strcmp(name,RM+1)) rm++;
		else if (!strncmp(name,"reserved-memory@",16)) return ONELI_REASON_ROOT_SHAPE;
	}
	if (chosen!=1 || rm!=1) return ONELI_REASON_ROOT_SHAPE;
	n=absolute_path(t,"/ddr-regions");
	if (n>=0) {
		unsigned count=0;
		int child;
		if (!no_children(t,n))
			return ONELI_REASON_DDR_CHILDREN;
		fdt_for_each_subnode(child,t,0) {
			const char *name=fdt_get_name(t,child,NULL);
			if (base_name(name,"ddr-regions"))
				count++;
		}
		if (count!=1 || strcmp(fdt_get_name(t,n,NULL),"ddr-regions") ||
		    !ddr_metadata(t,n,limit))
			return ONELI_REASON_DDR_KEYS;
	}
	if (!offline_inactive(t))
		return ONELI_REASON_MEM_OFFLINE;
	if (absolute_path(t,"/firmware/efi")>=0)
		return ONELI_REASON_EFI;
	if (absolute_path(t,"/chosen@0")>=0)
		return ONELI_REASON_ROOT_SHAPE;
	return ONELI_REASON_NONE;
}
static bool memory(const void *t, int chosen, struct work *w, u64 limit)
{
	int n;
	fdt_for_each_subnode(n,t,0) {
		int len, ul;
		const char *name=fdt_get_name(t,n,NULL);
		bool is_mem=exact(t,n,"device_type","memory");
		if (!is_mem && strcmp(name,"memory") && strncmp(name,"memory@",7))
			continue;
		if (!status_ok(t,n))
			continue;
		if (!is_mem || fdt_subnode_offset(t,0,name)!=n ||
		    !unique_props(t,n,16) || !no_children(t,n) ||
		    !KEYS(t,n,"device_type","reg","linux,usable-memory","status","name",
			  "phandle","linux,phandle","ddr_device_type"))
			return false;
		const u8 *type=prop(t,n,"ddr_device_type",&len);
		/* Exact loader node only. No native consumer of this downstream
		 * hint in the reviewed diagnostic configuration; never copy it.
		 */
		if (type) {
			int child;
			unsigned count=0;
			if (strcmp(name,"memory") || len!=4 ||
			    (be32(type)!=7 && be32(type)!=8))
				return false;
			fdt_for_each_subnode(child,t,0)
				if (!strcmp(fdt_get_name(t,child,NULL),"memory"))
					count++;
			if (count!=1)
				return false;
		}
		const u8 *r=prop(t,n,"reg",&len);
		const u8 *u=prop(t,n,"linux,usable-memory",&ul);
		unsigned first=w->np;
		if (!r || len<=0 || len%16 || (u && (ul<=0 || ul%16)))
			return false;
		for (int i=0; i<len; i+=16) {
			struct region x;
			if (!pair(r+i,limit,&x) || !aligned(x) ||
			    !insert(x,w->physical,&w->np,MAX_BANKS))
				return false;
		}
		if (!u) {
			u=r; ul=len;
		}
		for (int i=0; i<ul; i+=16) {
			struct region x;
			if (!pair(u+i,limit,&x) || !aligned(x) ||
			    !in_list(x,w->physical+first,w->np-first) ||
			    !insert(x,w->banks,&w->nb,MAX_BANKS))
				return false;
		}
	}
	if (!w->nb)
		return false;
	int len;
	const u8 *p=prop(t,chosen,"linux,usable-memory-range",&len);
	if (p) {
		struct region x[2];
		unsigned count=0;
		/* Pinned OF caps first range and adds the second. Reject
		 * any addition outside already validated usable RAM. */
		if (len!=16 && len!=32)
			return false;
		for (int i=0; i<len; i+=16) {
			struct region r;
			if (!pair(p+i,limit,&r) || !aligned(r) || !in_bank(w,r) ||
			    !insert(r,x,&count,2))
				return false;
		}
		memcpy(w->banks,x,count*sizeof(*x));
		w->nb=count;
	}
	for (unsigned i=1; i<w->nb; i++) {
		struct region x=w->banks[i];
		unsigned j=i;
		while (j && w->banks[j-1].start>x.start) {
			w->banks[j]=w->banks[j-1]; j--;
		}
		w->banks[j]=x;
	}
	/* Coalesce adjacent effective RAM spans, not holes. */
	unsigned count=0;
	for (unsigned i=0;i<w->nb;i++) {
		if (count && w->banks[count-1].end==w->banks[i].start)
			w->banks[count-1].end=w->banks[i].end;
		else
			w->banks[count++]=w->banks[i];
	}
	w->nb=count;
	return true;
}
static bool number(const void *t, int n, const char *key, u64 *value)
{
	int len;
	const void *p=prop(t,n,key,&len);
	if (!p || (len!=4 && len!=8))
		return false;
	*value=len==8?be64(p):be32(p);
	return true;
}
static bool bootargs(const char *s, int len, bool *nokaslr, enum oneli_chosen_site *site)
{
	static const char forbidden[][48]={
		"mem=", "memmap=", "initrd=", "cma=", "crashkernel=",
		"elfcorehdr=", "acpi=", "efi=", "rodata=off", "arm64_sw.rodataoff=",
		"hugetlb_cma=", "movablecore=", "kernelcore="
	};
	if (!s || len<2 || len>CMD_BYTES || s[len-1] || memchr(s,0,len-1))
		return (*site=ONELI_SITE_ARGS_SHAPE, false);
	*nokaslr=false;
	for (int i=0; i<len-1;) {
		int start;
		while (i<len-1 && (s[i]==' ' || s[i]=='\t')) i++;
		start=i;
		while (i<len-1 && s[i]!=' ' && s[i]!='\t') {
			/* Reject quoting/escaping rather than misparse sensitive
			 * memory overrides relative to the kernel parser. */
			if ((unsigned char)s[i]<32 || s[i]=='"' || s[i]=='\'' || s[i]=='\\')
				return (*site=ONELI_SITE_ARGS_SYNTAX, false);
			i++;
		}
		for (unsigned j=0; j<sizeof(forbidden)/sizeof(*forbidden); j++)
			if (i-start>=(int)strlen(forbidden[j]) &&
			    !memcmp(s+start,forbidden[j],strlen(forbidden[j])))
				return (*site=ONELI_SITE_ARGS_FORBIDDEN, false);
		if (i-start==7 && !memcmp(s+start,"nokaslr",7))
			*nokaslr=true;
	}
	return true;
}
/* Motorola's private string is not Linux bootconfig. Validate only a
 * bounded single text string; never interpret, copy or append it.
 */
static bool mmi_bootconfig(const void *t,int n, enum oneli_chosen_site *site)
{
	int len;
	const u8 *v=prop(t,n,"mmi,bootconfig",&len);
	if (!v)
		return len==-FDT_ERR_NOTFOUND ? true : (*site=ONELI_SITE_MMI, false);
	if (len<2 || len>4096 || v[len-1])
		return (*site=ONELI_SITE_MMI, false);
	for (int i=0;i<len-1;i++)
		if (v[i]!='\t' && v[i]!='\n' && (v[i]<32 || v[i]>126))
			return (*site=ONELI_SITE_MMI, false);
	return true;
}
/* Bounded metadata is checked in the original tree and never imported.
 * These are reader limits for the reviewed Oneli configuration, not a
 * claim of a universal firmware schema. No metadata value is authoritative.
 */
#define CHOSEN_METADATA_BYTES 2592
static bool metadata_charge(unsigned *bytes, int len)
{
	if (len<0 || *bytes>CHOSEN_METADATA_BYTES ||
	    (unsigned)len>CHOSEN_METADATA_BYTES-*bytes)
		return false;
	*bytes+=(unsigned)len;
	return true;
}
static bool metadata_text(const u8 *v,int len,unsigned min,unsigned max)
{
	if (len<0 || (unsigned)len<min || (unsigned)len>max || v[len-1])
		return false;
	for (int i=0;i<len-1;i++)
		if (v[i]<32 || v[i]>126)
			return false;
	return true;
}
static bool metadata_size(const u8 *v,int len)
{
	uint32_t value=0;
	if (!metadata_text(v,len,4,13) || v[len-3]!='G' || v[len-2]!='B' ||
	    (len>4 && v[0]=='0'))
		return false;
	for (int i=0;i<len-3;i++) {
		unsigned digit=v[i]-'0';
		if (digit>9 || value>(0xffffffffU-digit)/10)
			return false;
		value=value*10+digit;
	}
	return true;
}
static bool metadata_storage(const void *fw,int n,unsigned *bytes)
{
	static const char keys[][48]={"type","size","manufacturer","product","firmware"};
	static const unsigned caps[]={4,13,9,17,5};
	if (!unique_props(fw,n,5) || !no_children(fw,n) ||
	    !props_only(fw,n,keys,5))
		return false;
	for (unsigned i=0;i<5;i++) {
		int len;
		const u8 *v=prop(fw,n,keys[i],&len);
		if (!v || !metadata_charge(bytes,len) ||
		    !metadata_text(v,len,2,caps[i]))
			return false;
		if (i==0 && (len!=4 || memcmp(v,"UFS",4)))
			return false;
		if (i==1 && !metadata_size(v,len))
			return false;
	}
	return true;
}
static bool metadata_signatures(const void *fw,int n,unsigned *bytes)
{
	unsigned seen=0,count=0;
	int off;
	if (!unique_props(fw,n,18) || !no_children(fw,n))
		return false;
	fdt_for_each_property_offset(off,fw,n) {
		const char *key;
		int len;
		const u8 *v=fdt_getprop_by_offset(fw,off,&key,&len);
		if (!v || !key[0] || key[1] || key[0]<'0' || key[0]>'A')
			return false;
		unsigned i=key[0]-'0';
		if ((seen&(1U<<i)) || !metadata_charge(bytes,len))
			return false;
		if (i==0 ? (len!=1 || v[0]) : !metadata_text(v,len,2,138))
			return false;
		seen|=1U<<i;
		count++;
	}
	return off==-FDT_ERR_NOTFOUND && count && seen==((1U<<count)-1);
}
static bool metadata_children(const void *fw,int n,unsigned *bytes)
{
	unsigned seen=0;
	int child;
	fdt_for_each_subnode(child,fw,n) {
		const char *name=fdt_get_name(fw,child,NULL);
		if (!name)
			return false;
		if (!strcmp(name,"mmi,storage")) {
			if ((seen&1) || !metadata_storage(fw,child,bytes))
				return false;
			seen|=1;
		} else if (!strcmp(name,"mmi,bl_sigs")) {
			if ((seen&2) || !metadata_signatures(fw,child,bytes))
				return false;
			seen|=2;
		} else {
			return false;
		}
	}
	return child==-FDT_ERR_NOTFOUND;
}
static bool metadata_root(const void *fw,int n,unsigned *bytes)
{
	static const char old[][48]={"bootargs","stdout-path","linux,stdout-path",
		"linux,initrd-start","linux,initrd-end","linux,usable-memory-range",
		"kaslr-seed","rng-seed","phandle","linux,phandle","name","mmi,bootconfig"};
	static const char words[][48]={"mmi,display_auto_detect_s","mmi,display_auto_detect",
		"mmi,prod_id","linux,serialhigh","linux,seriallow","linux,hwrev",
		"mmi,boot_seq","mmi,mbmversion","mmi,powerup_reason"};
	static const char longs[][48]={"mmi,panel_ver_s","mmi,panel_id_s",
		"mmi,panel_ver","mmi,panel_id"};
	static const char strings[][48]={"mmi,displayport","mmi,ecompass","mmi,fps",
		"mmi,nfc","mmi,uwb","mmi,battid","mmi,chipid","mmi,panel_name_s",
		"mmi,panel_name","mmi,msm_hw"};
	static const unsigned caps[]={5,5,5,7,6,11,17,20,39,14};
	int off;
	fdt_for_each_property_offset(off,fw,n) {
		const char *key;
		int len;
		const u8 *v=fdt_getprop_by_offset(fw,off,&key,&len);
		if (!v)
			return false;
		if (key_in(key,old,sizeof(old)/sizeof(*old)))
			continue;
		if (!metadata_charge(bytes,len))
			return false;
		if (key_in(key,words,sizeof(words)/sizeof(*words))) {
			if (len!=4)
				return false;
		} else if (key_in(key,longs,sizeof(longs)/sizeof(*longs))) {
			if (len!=8)
				return false;
		} else {
			unsigned i;
			for (i=0;i<sizeof(strings)/sizeof(*strings);i++)
				if (!strcmp(key,strings[i]))
					break;
			if (i==sizeof(strings)/sizeof(*strings) ||
			    !metadata_text(v,len,i<5?caps[i]:2,caps[i]))
				return false;
		}
	}
	return off==-FDT_ERR_NOTFOUND;
}
static bool chosen_ok(const void *fw, int n, const void *t,
		      struct region *initrd, const struct placement *p,
		      bool *nokaslr, enum oneli_chosen_site *site)
{
	int len;
	unsigned metadata_bytes=0;
	const char *args=prop(fw,n,"bootargs",&len);
	if (n<0 || !unique_props(fw,n,64) ||
	    !metadata_children(fw,n,&metadata_bytes))
		return (*site=ONELI_SITE_SHAPE, false);
	if (!metadata_root(fw,n,&metadata_bytes))
		return (*site=ONELI_SITE_KEYS, false);
	if (!mmi_bootconfig(fw,n,site) || !bootargs(args,len,nokaslr,site))
		return false;
	/* Source Cape UART and pinned native serial0 describe the same
	 * UART MMIO. Do not copy downstream console paths/phandles. */
	const char *console=prop(fw,n,"stdout-path",&len);
	if (has(fw,n,"linux,stdout-path"))
		return (*site=ONELI_SITE_LINUX_STDOUT, false);
	if (console) {
		if (!exact(fw,n,"stdout-path","/soc/qcom,qup_uart@99c000:115200n8") &&
		    !(exact(fw,n,"stdout-path","serial0:115200n8") &&
		      exact(fw,absolute_path(fw,"/aliases"),"serial0",
			    "/soc/qcom,qup_uart@99c000")))
			return (*site=ONELI_SITE_STDOUT, false);
	}
	if (!exact(t,absolute_path(t,CH),"stdout-path","serial0:115200n8") ||
	    !exact(t,absolute_path(t,"/aliases"),"serial0",
		   "/soc@0/geniqup@9c0000/serial@99c000"))
		return (*site=ONELI_SITE_TEMPLATE_CONSOLE, false);
	const void *seed=prop(fw,n,"kaslr-seed",&len);
	if (seed && len!=8)
		return (*site=ONELI_SITE_KASLR, false);
	seed=prop(fw,n,"rng-seed",&len);
	if (seed && (len<=0 || len>512))
		return (*site=ONELI_SITE_RNG, false);
	u64 a,b;
	if (!number(fw,n,"linux,initrd-start",&a) ||
	    !number(fw,n,"linux,initrd-end",&b))
		return (*site=ONELI_SITE_INITRD_SHAPE, false);
	if (b<=a || !region(a,b-a,p->limit,initrd))
		return (*site=ONELI_SITE_INITRD_RANGE, false);
	/* ARM64 boot protocol: both fit a 1 GiB aligned, <=32 GiB window. */
	u64 low=a<p->image.start?a:p->image.start;
	u64 high=b>p->image.end?b:p->image.end;
	return high-(low&~((1ULL<<30)-1)) <= (32ULL<<30) ? true :
		(*site=ONELI_SITE_INITRD_WINDOW, false);
}
static bool copy_prop(void *s,int dst,const void *fw,int n,const char *key)
{
	int len;
	const void *v=prop(fw,n,key,&len);
	return v && !fdt_setprop(s,dst,key,v,len);
}
static bool add_span(void *s,struct region r,bool nomap)
{
	char name[26]="firmware@";
	static const char digits[]="0123456789abcdef";
	unsigned i=9;
	bool started=false;
	for (int shift=60;shift>=0;shift-=4) {
		unsigned d=(r.start>>shift)&15;
		if (d || started || !shift) {
			name[i++]=digits[d]; started=true;
		}
	}
	name[i]=0;
	int n=fdt_add_subnode(s,absolute_path(s,RM),name);
	fdt64_t reg[]={cpu_to_fdt64(r.start),cpu_to_fdt64(r.end-r.start)};
	return n>=0 && !fdt_setprop(s,n,"reg",reg,sizeof(reg)) &&
		(!nomap || !fdt_setprop(s,n,"no-map",NULL,0));
}
/* Exact source-level identities from Cape reserved-memory and oneli base.
 * Only these names can share existing native spans. XBL is a reviewed split. */
static bool known_native(const char *name,struct region r)
{
	static const struct { char name[40]; u64 start,size; } known[]={
		{"hyp_region@80000000",0x80000000,0x600000},
		{"xbl_dtlog_region@80600000",0x80600000,0x40000},
		{"xbl_ramdump_region@80640000",0x80640000,0x1c0000},
		{"aop_image_region@80800000",0x80800000,0x60000},
		{"aop_cmd_db_region@80860000",0x80860000,0x20000},
		{"aop_config_region@80880000",0x80880000,0x20000},
		{"tme_crash_dump_region@808a0000",0x808a0000,0x40000},
		{"tme_log_region@808e0000",0x808e0000,0x4000},
		{"uefi_log_region@808e4000",0x808e4000,0x10000},
		{"smem_region@80900000",0x80900000,0x200000},
		{"cpucp_fw_region@80b00000",0x80b00000,0x100000},
		{"cdsp_secure_heap_region@80c00000",0x80c00000,0x4600000},
		{"adsp_region@85700000",0x85700000,0x2800000},
		{"slpi_region@88000000",0x88000000,0x1900000},
		{"cdsp_region@89900000",0x89900000,0x2000000},
		{"ipa_fw_region@8b900000",0x8b900000,0x10000},
		{"ipa_gsi_region@8b910000",0x8b910000,0xa000},
		{"gpu_microcode_region@8b91a000",0x8b91a000,0x2000},
		{"spss_region_region@8ba00000",0x8ba00000,0x180000},
		{"spu_tz_shared_mem@8bb80000",0x8bb80000,0x60000},
		{"spu_modem_shared_mem@8bbe0000",0x8bbe0000,0x20000},
		{"mpss_region@8bc00000",0x8bc00000,0x13200000},
		{"cvp_region@9ee00000",0x9ee00000,0x700000},
		{"camera_region@9f500000",0x9f500000,0x800000},
		{"video_region@9fd00000",0x9fd00000,0x700000},
		{"xbl_sc_region@a6e00000",0xa6e00000,0x40000},
		{"global_sync_region@a6f00000",0xa6f00000,0x100000},
		{"cpusys_vm_region@e0600000",0xe0600000,0x400000},
		{"hyp_reserved_region@e0a00000",0xe0a00000,0x100000},
		{"tz_stat_region@e8800000",0xe8800000,0x100000},
		{"tags_region@e8900000",0xe8900000,0x1200000},
		{"qtee_region@e9b00000",0xe9b00000,0x500000},
	};
	for (unsigned i=0;i<sizeof(known)/sizeof(*known);i++)
		if (!strcmp(name,known[i].name) && r.start==known[i].start &&
		    r.end-r.start==known[i].size)
			return true;
	return false;
}
static bool covered(const struct work *w,struct region r,unsigned flags,bool exact_only)
{
	u64 cur=r.start;
	for (;;) {
		bool found=false;
		for (unsigned i=0;i<w->nf;i++) {
			struct fixed f=w->fixed[i];
			if ((f.flags&flags)!=flags || f.r.start>cur || cur>=f.r.end)
				continue;
			if (exact_only && !equal(f.r,r))
				continue;
			cur=f.r.end; found=true; break;
		}
		if (!found) return false;
		if (cur>=r.end) return true;
	}
}
static bool intersects(const struct work *w,struct region r)
{
	for (unsigned i=0;i<w->nf;i++)
		if (overlap(r,w->fixed[i].r)) return true;
	return false;
}
static bool placeholder(const char *name)
{
	static const char names[][48]={
		"qheebsp_reserved_region@e0000000","trust_ui_vm_region@e0b00000",
		"trust_ui_vm_qrtr@e55f3000","trust_ui_vm_vblk0_ring@e55fc000",
		"trust_ui_vm_swiotlb@e5600000"
	};
	return key_in(name,names,sizeof(names)/sizeof(*names));
}
/* Offline base0/PVT3 confirms these two zero-extent nodes. Values are
 * from pinned Cape source, not the sanitized report (which has lengths).
 * No reg/size means OF allocates nothing; the labels are not native
 * consumers. Reject an allocated or differently labelled live node. */
static bool placeholder_ok(const void *fw,int n,const char *name,bool nomap)
{
	int len;
	const u8 *label=prop(fw,n,"gunyah-label",&len);
	if (!placeholder(name) || !nomap)
		return false;
	if (label) {
		u64 expected=!strcmp(name,"trust_ui_vm_vblk0_ring@e55fc000")?0x11:
			     !strcmp(name,"trust_ui_vm_swiotlb@e5600000")?0x12:0;
		return expected && len==4 && be32(label)==expected &&
			KEYS(fw,n,"no-map","status","name","phandle","linux,phandle","gunyah-label");
	}
	return KEYS(fw,n,"no-map","status","name","phandle","linux,phandle");
}
/* Exact PVT3 splash exclusion. The report retains the label length, not
 * its value. Treat only a well-formed 19-byte string as metadata on this
 * exact named range; never carry the label or activate a stock consumer. */
static bool splash_label(const void *fw,int n,const char *name,struct region r)
{
	int len;
	const char *v=prop(fw,n,"label",&len);
	return !strcmp(name,"splash_region") && r.start==0xb8000000 &&
		r.end-r.start==0x2b00000 && !has(fw,n,"compatible") &&
		v && len==19 && !v[len-1] && !memchr(v,0,len-1) &&
		KEYS(fw,n,"reg","label","no-map","status","name","phandle","linux,phandle");
}
/* Stock Cape overlay and native diagnostic share exactly one ramoops
 * range. Require the recorded layout, no alternate allocation or mapping. */
static bool ramoops_u32(const void *f,int n,const char *key,unsigned value,bool optional)
{
	int len;
	const u8 *v=prop(f,n,key,&len);
	return v ? len==4 && be32(v)==value : optional && !has(f,n,key);
}
static bool ramoops_layout(const void *f,int n,struct region r)
{
	return r.start==0xae000000 && r.end==0xae060000 &&
		exact(f,n,"compatible","ramoops") && flag(f,n,"no-map") &&
		unique_props(f,n,48) && no_children(f,n) &&
		KEYS(f,n,"reg","compatible","no-map","status","name","phandle",
		     "linux,phandle","record-size","console-size","pmsg-size",
		     "ftrace-size","mem-type","ecc-size") &&
		ramoops_u32(f,n,"record-size",0x20000,false) &&
		ramoops_u32(f,n,"console-size",0x40000,false) &&
		ramoops_u32(f,n,"pmsg-size",0,true) &&
		ramoops_u32(f,n,"ftrace-size",0,true) &&
		ramoops_u32(f,n,"mem-type",0,true) &&
		ramoops_u32(f,n,"ecc-size",0,true);
}
/* Keep the first terminal rejection only. */
static enum oneli_fdt_status unsupported(enum oneli_fdt_reason *reason,
					  enum oneli_fdt_reason site)
{
	if (*reason == ONELI_REASON_NONE)
		*reason = site;
	return ONELI_UNSUPPORTED;
}

static enum oneli_fdt_status reservations(const void *t,const void *fw,void *s,
					  struct work *w,const struct placement *p,
					  struct region initrd, enum oneli_fdt_reason *reason)
{
	int n, len, rm=absolute_path(t,RM), fm=absolute_path(fw,RM);
	struct region source=p->source;
	const struct region logram={0xae000000,0xae060000};
	bool native_log=false,stock_log=false;
	if (rm<0 || fm<0 || !cells2(t,rm) || !cells2(fw,fm) ||
	    !flag(t,rm,"ranges") || !flag(fw,fm,"ranges") ||
	    !unique_props(fw,fm,16) ||
	    !KEYS(fw,fm,"#address-cells","#size-cells","ranges","name","phandle","linux,phandle") ||
	    fdt_num_mem_rsv(t)!=0)
		return ONELI_RESERVATION;
	fdt_for_each_subnode(n,t,rm) {
		struct region r;
		const u8 *v=prop(t,n,"reg",&len);
		if (!status_ok(t,n) || !v || len!=16 || !pair(v,p->limit,&r) ||
		    !aligned(r) || !occupy(w,r,NATIVE|(flag(t,n,"no-map")?NOMAP:0)))
			return ONELI_TEMPLATE;
		if (exact(t,n,"compatible","ramoops") || overlap(r,logram)) {
			const char *name=fdt_get_name(t,n,NULL);
			if (native_log || !name || strcmp(name,"ramoops@ae000000") ||
			    !ramoops_layout(t,n,r)) return ONELI_TEMPLATE;
			native_log=true;
		}
	}
	if (!native_log) return ONELI_TEMPLATE;
	struct region ir;
	if (!rounded(initrd,p->limit,&ir) || !in_bank(w,ir) ||
	    !in_bank(w,p->image) || !aligned(p->image) ||
	    !in_bank(w,source) || !aligned(source) ||
	    !occupy(w,p->image,PROTECTED) || !occupy(w,ir,PROTECTED) ||
	    !occupy(w,source,PROTECTED))
		return ONELI_PLACEMENT;
	fdt_for_each_subnode(n,fw,fm) {
		if (!status_ok(fw,n))
			continue;
		const char *name=fdt_get_name(fw,n,NULL);
		bool nomap=flag(fw,n,"no-map");
		if (!name || fdt_subnode_offset(fw,fm,name)!=n ||
		    !unique_props(fw,n,48) || !no_children(fw,n) ||
		    (has(fw,n,"no-map") && !nomap))
			return ONELI_RESERVATION;
		const u8 *v=prop(fw,n,"reg",&len);
		if (!v) {
			if (!has(fw,n,"size")) {
				if (!placeholder_ok(fw,n,name,nomap))
					return unsupported(reason, ONELI_REASON_PLACEHOLDER_METADATA);
				continue;
			}
			/* A live allocation of a formerly unallocated secure node
			 * is outside the reviewed policy, even without its label. */
			if (placeholder(name))
				return unsupported(reason, ONELI_REASON_PLACEHOLDER_DYNAMIC);
			/* Only standard reusable CMA pools, without downstream
			 * references/unknown allocation semantics. */
			if (nomap || !flag(fw,n,"reusable") ||
			    !exact(fw,n,"compatible","shared-dma-pool") ||
			    !KEYS(fw,n,"compatible","size","alignment","alloc-ranges","reusable",
				  "linux,cma-default","status","name","phandle","linux,phandle") ||
			    w->nd>=MAX_POOLS ||
			    (has(fw,n,"linux,cma-default") &&
			     (!flag(fw,n,"linux,cma-default") || ++w->default_cma>1)))
				return unsupported(reason, ONELI_REASON_DYNAMIC_POOL);
			w->pools[w->nd++]=n;
			continue;
		}
		struct region r;
		if (placeholder(name))
			return unsupported(reason, ONELI_REASON_PLACEHOLDER_FIXED);
		if (len!=16 || !pair(v,p->limit,&r) || !aligned(r) ||
		    !insert(r,w->stock,&w->ns,MAX_STOCK))
			return ONELI_RESERVATION;
		/* The exact native ramoops node already owns this reservation.
		 * Do not copy the stock node or create another span. */
		bool ramoops=exact(fw,n,"compatible","ramoops");
		bool splash=exact(fw,n,"compatible","qcom,cont-splash");
		if (ramoops) {
			if (stock_log || strcmp(name,"ramoops_mem") ||
			    !ramoops_layout(fw,n,r))
				return unsupported(reason, ONELI_REASON_RAMOOPS_LAYOUT);
			if (!covered(w,r,NATIVE|NOMAP,true))
				return ONELI_RESERVATION;
			stock_log=true;
			continue;
		} else if (!splash_label(fw,n,name,r) &&
			   !KEYS(fw,n,"reg","no-map","compatible","status","name",
				 "phandle","linux,phandle"))
			return unsupported(reason, ONELI_REASON_FIXED_PROPERTIES);
		if (intersects(w,r)) {
			bool split=r.start==0x80640000 && r.end==0x80800000;
			if (!nomap || !known_native(name,r) ||
			    !covered(w,r,NATIVE|NOMAP,!split) ||
			    (has(fw,n,"compatible") &&
			     !(r.start==0x80860000 && exact(fw,n,"compatible","qcom,cmd-db")) &&
			     !(r.start==0x80900000 && exact(fw,n,"compatible","qcom,smem"))))
				return ONELI_RESERVATION;
		} else {
			if (has(fw,n,"compatible") &&
			    !(splash && r.start==0xb8000000 && r.end-r.start==0x2b00000))
				return unsupported(reason, ONELI_REASON_FIXED_COMPATIBLE);
			if (!occupy(w,r,nomap?NOMAP:0) || !add_span(s,r,nomap))
				return ONELI_RESERVATION;
		}
	}
	if (!stock_log) return unsupported(reason, ONELI_REASON_RAMOOPS_LAYOUT);
	/* Keep retired source backing owned until reboot; no consumer can
	 * allocate over it. The selected output is inside reserved Image. */
	if (!add_span(s,source,false))
		return ONELI_SPACE;
	int nr=fdt_num_mem_rsv(fw);
	if (nr<0 || nr>MAX_HEADER)
		return ONELI_RESERVATION;
	for (int i=0;i<nr;i++) {
		u64 a,z;
		struct region r, page;
		if (fdt_get_mem_rsv(fw,i,&a,&z) || !region(a,z,p->limit,&r) ||
		    !rounded(r,p->limit,&page))
			return ONELI_RESERVATION;
		/* The reviewed stock layout has no header alias of log RAM. */
		if (overlap(page,logram)) return ONELI_RESERVATION;
		/* Linux scans dynamic reserved-memory before header memreserve.
		 * Mirror uncovered ranges before that scan; existing full
		 * coverage (including source, Image and initrd) is enough. */
		if (intersects(w,page)) {
			if (!covered(w,page,0,false))
				return ONELI_RESERVATION;
		} else if (!occupy(w,page,0) || !add_span(s,page,false))
			return ONELI_RESERVATION;
		if (fdt_add_mem_rsv(s,a,z))
			return ONELI_SPACE;
	}
	/* The entry protocol forbids DTB in a 2 MiB block with special
	 * mapping attributes. No claim about unreported physical holes. */
	struct region block={source.start&~(BLOCK-1),(source.end+BLOCK-1)&~(BLOCK-1)};
	for (unsigned i=0;i<w->nf;i++)
		if ((w->fixed[i].flags&NOMAP) && overlap(block,w->fixed[i].r))
			return ONELI_PLACEMENT;
	return ONELI_SELECTED;
}
static bool fit(const struct work *w,struct region window,u64 size,u64 align,
		struct region *out)
{
	/* Finite top-down interval search, no physical allocation. */
	for (unsigned b=0;b<w->nb;b++) {
		struct region bank=w->banks[b];
		u64 low=window.start>bank.start?window.start:bank.start;
		u64 hi=window.end<bank.end?window.end:bank.end;
		for (unsigned step=0; step<=w->nf && hi>low && hi-low>=size; step++) {
			u64 a=(hi-size)&~(align-1);
			if (a<low) break;
			struct region r={a,a+size};
			bool conflict=false;
			for (unsigned i=0;i<w->nf;i++)
				if (overlap(r,w->fixed[i].r)) {
					hi=w->fixed[i].r.start; conflict=true; break;
				}
			if (!conflict) { *out=r; return true; }
		}
	}
	return false;
}
static enum oneli_fdt_status dynamic(const void *fw,void *s,struct work *w,
				     const struct placement *p)
{
	/* fdt_add_subnode prepends. Insert pools in reverse, retaining
	 * source order. The preflight below checks a feasible disjoint
	 * assignment; normal OF/memblock performs the actual allocation. */
	for (unsigned j=0;j<w->nd;j++) {
		int n=w->pools[j], len;
		const u8 *v=prop(fw,n,"size",&len);
		if (!v || len!=8) return ONELI_DYNAMIC;
		u64 size=be64(v), align=p->cma_align;
		v=prop(fw,n,"alignment",&len);
		if (v) {
			if (len!=8 || !be64(v) || (be64(v)&(be64(v)-1)))
				return ONELI_DYNAMIC;
			if (be64(v)>align) align=be64(v);
		}
		if (!align || (align&(align-1)) || !size || size%p->cma_align)
			return ONELI_DYNAMIC;
		v=prop(fw,n,"alloc-ranges",&len);
		struct region r;
		bool found=false;
		if (!v) {
			found=fit(w,(struct region){0,p->limit},size,align,&r);
		} else {
			if (len<=0 || len%16 || len>16*MAX_BANKS)
				return ONELI_DYNAMIC;
			for (int i=0;i<len;i+=16) {
				struct region window;
				/* Cape's high-bank window is intentionally much
				 * larger than physical RAM. Clip in fit(). */
				if (!pair(v+i,~0ULL,&window))
					return ONELI_DYNAMIC;
				if (!found && fit(w,window,size,align,&r))
					found=true;
			}
		}
		if (!found || !occupy(w,r,0)) return ONELI_DYNAMIC;
	}
	for (unsigned j=w->nd;j>0;j--) {
		int n=w->pools[j-1];
		int dst=fdt_add_subnode(s,absolute_path(s,RM),fdt_get_name(fw,n,NULL));
		static const char keys[][48]={"compatible","size","alignment",
			"alloc-ranges","reusable","linux,cma-default"};
		if (dst<0) return ONELI_SPACE;
		for (unsigned k=0;k<sizeof(keys)/sizeof(*keys);k++)
			if (has(fw,n,keys[k]) && !copy_prop(s,dst,fw,n,keys[k]))
				return ONELI_SPACE;
	}
	return ONELI_SELECTED;
}
static enum oneli_fdt_status stage(const void *t,const void *fw,void *s,size_t cap,
				    struct work *w,const struct placement *p,
			    enum oneli_fdt_reason *reason, enum oneli_chosen_site *site)
{
	int n=absolute_path(fw,CH), dst;
	struct region ir;
	bool nokaslr;
	if (!identity(fw)) return ONELI_IDENTITY;
	enum oneli_fdt_reason why=unknown_memory_reason(fw,p->limit);
	if (why!=ONELI_REASON_NONE) return unsupported(reason,why);
	if (!chosen_ok(fw,n,t,&ir,p,&nokaslr,site)) return ONELI_CHOSEN;
	if (!memory(fw,n,w,p->limit)) return ONELI_MEMORY;
	if (fdt_open_into(t,s,cap)) return ONELI_SPACE;
	enum oneli_fdt_status status=reservations(t,fw,s,w,p,ir,reason);
	if (status!=ONELI_SELECTED) return status;
	status=dynamic(fw,s,w,p);
	if (status!=ONELI_SELECTED) return status;
	for (unsigned i=0;i<w->nb;i++) {
		w->cells[2*i]=cpu_to_fdt64(w->banks[i].start);
		w->cells[2*i+1]=cpu_to_fdt64(w->banks[i].end-w->banks[i].start);
	}
	dst=absolute_path(s,MEM);
	if (dst<0 || fdt_setprop(s,dst,"reg",w->cells,w->nb*16))
		return ONELI_SPACE;
	/* Use the conventional memory name; unit address in linked
	 * placeholder is not a recovered firmware bank address. */
	if (fdt_set_name(s,dst,"memory"))
		return ONELI_SPACE;
	dst=absolute_path(s,CH);
	if (dst<0 || !copy_prop(s,dst,fw,n,"bootargs") ||
	    fdt_setprop_u64(s,dst,"linux,initrd-start",ir.start) ||
	    fdt_setprop_u64(s,dst,"linux,initrd-end",ir.end))
		return ONELI_SPACE;
	static const char keys[][48]={"linux,usable-memory-range","kaslr-seed","rng-seed"};
	for (unsigned i=0;i<sizeof(keys)/sizeof(*keys);i++) {
		/* Explicit nokaslr means discard, not duplicate or use seed. */
		if (i==1 && nokaslr) continue;
		if (has(fw,n,keys[i]) && !copy_prop(s,dst,fw,n,keys[i]))
			return ONELI_SPACE;
	}
	return ONELI_SELECTED;
}
/* Validate and stage without modifying source or output until all checks pass.
 * Original seed write ownership is granted by direct ARM64 boot contract
 * (same writable RAM the standard consumers modify); actual Motorola
 * ownership/backing remains an integration gate, not a result of this code.
 */
static struct result adapt(struct input t,struct input fw,struct buffer out,
			   struct buffer tmp,const struct placement *p)
{
	struct input spans[]={t,fw,{out.p,out.n},{tmp.p,tmp.n}};
	struct result r={.status=ONELI_BOUNDS};
	size_t bytes, tn;
	if (!p || !p->limit || !p->cma_align ||
	    (p->cma_align&(p->cma_align-1)) || sizeof(struct work)>META ||
	    tmp.n<=META || out.n<sizeof(struct fdt_header))
		return r;
	for (unsigned i=0;i<4;i++) {
		if (!bounded(spans[i])) return r;
		unsigned long a=(unsigned long)spans[i].p;
		for (unsigned j=0;j<i;j++) {
			unsigned long b=(unsigned long)spans[j].p;
			if (a<b+spans[j].n && b<a+spans[i].n) return r;
		}
	}
	r.status=ONELI_MALFORMED;
	if (!valid_tree(fw,&bytes)) return r;
	r.valid=true;
	r.status=ONELI_PLACEMENT;
	if (p->source.end<=p->source.start ||
	    p->source.end-p->source.start<bytes ||
	    p->source.end>p->limit || p->image.end>p->limit)
		return r;
	r.status=ONELI_TEMPLATE;
	if (!valid_tree(t,&tn) || tn!=t.n || bytes!=fw.n) return r;
	struct work *w=tmp.p;
	void *s=(u8 *)tmp.p+META;
	memset(w,0,META);
	r.status=stage(t.p,fw.p,s,tmp.n-META,w,p,&r.reason,&r.site);
	if (r.status==ONELI_SELECTED) {
		size_t n;
		if (fdt_pack(s) || !valid_tree((struct input){s,tmp.n-META},&n) ||
		    n>out.n)
			r.status=ONELI_SPACE;
		else {
			memcpy(out.p,s,n);
			r.bytes=n;
		}
	}
	volatile u8 *wipe=tmp.p;
	for (size_t i=0;i<tmp.n;i++) wipe[i]=0;
	return r;
}
static void retire_seeds(void *fw)
{
	int n=absolute_path(fw,CH);
	static const char keys[][48]={"kaslr-seed","rng-seed"};
	for (unsigned i=0;i<sizeof(keys)/sizeof(*keys);i++) {
		int len;
		volatile u8 *v=fdt_getprop_w(fw,n,keys[i],&len);
		if (v)
			for (int j=0;j<len;j++) v[j]=0;
	}
}
