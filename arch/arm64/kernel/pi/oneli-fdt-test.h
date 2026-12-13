// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Synthetic QEMU virt boot experiment (isolated Round 38 child). Only the exact Round 36 fixture schema
 * is accepted here. The board template is linked from the kernel build.
 * Transaction derived from Drzet/razr2022_nuc c2935c9b tests/boot-single.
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
// Adapted from boot-fit/probe.c and adapted.h (unaligned cells, exact strings,
// two-bank checks, closed schema and transactional staging).
#define RM "/reserved-memory"
#define FW_ADSP RM "/adsp_region@85700000"
#define ADSP RM "/memory@85700000"
#define DSP "/test-consumer"
#define MEM "/memory@40000000"
#define CH "/chosen"
#define LIMIT "linux,usable-memory-range"
#define START "linux,initrd-start"
#define END "linux,initrd-end"
#define REF "test,adsp-region"
#define SEED "kaslr-seed"
#define BOOT "bootargs"
#define WINDOW "alloc-ranges"
#define POOL RM "/test-pool"
#define SEC RM "/secure@a1200000"
#define FIX RM "/fixed@b0200000"
#define MIRROR RM "/header@b0600000"
#define MAX_DT (2u << 20)
#define PAGE 4096u
#define BLOCK 0x200000u
#define HEADER_ADDR 0xb0600000ULL
#define VIRT_BOOT_ONE "console=ttyAMA0 rdinit=/init test=one rodata=off"
#define VIRT_BOOT_TWO "console=ttyAMA0 rdinit=/init test=two"

struct region { u64 start, size; };
struct placement { struct region image, source; };
struct memory {
    struct region bank[2], usable[2], occupied[64], window;
    unsigned count;
};
struct input { const void *p; size_t n; };
struct buffer { void *p; size_t n; };
enum error { OK, BOUNDS, FORMAT, SCHEMA, REFERENCE, RANGE, EXCLUDED, SPACE, INVALID };
struct result { enum error error; void *tree; size_t bytes; };

static u64 be64(const void *p)
{
    fdt64_t x;
    memcpy(&x, p, sizeof(x));
    return fdt64_to_cpu(x);
}

static const void *get(const void *t, const char *path, const char *key, int size)
{
    int n = fdt_path_offset(t, path), len;
    if (n < 0) return NULL;
    const void *v = fdt_getprop(t, n, key, &len);
    return v && len == size ? v : NULL;
}

static bool exact(const void *t, const char *path, const char *key, const char *s)
{
    size_t n = strlen(s)+1;
    const void *v = get(t, path, key, n);
    return v && !memcmp(v, s, n);
}

static bool valid(struct region r)
{
    return r.size && !(r.start % PAGE) && !(r.size % PAGE) && r.start <= (~0ULL)-r.size;
}

static bool contains(struct region r, struct region x)
{
    return valid(x) && valid(r) && x.start >= r.start && x.start+x.size <= r.start+r.size;
}

static bool in_bank(const struct memory *m, struct region x)
{
    return contains(m->usable[0], x) || contains(m->usable[1], x);
}

static bool free_span(const struct memory *m, struct region x)
{
    if (!in_bank(m, x)) return false;
    for (unsigned i=0; i<m->count; i++) {
        struct region y = m->occupied[i];
        if (x.start < y.start+y.size && y.start < x.start+x.size) return false;
    }
    return true;
}

static bool protect(struct memory *m, struct region x)
{
    if (m->count >= 64 || !free_span(m, x)) return false;
    m->occupied[m->count++] = x;
    return true;
}

static struct region pair(const u8 *p)
{
    return (struct region){be64(p), be64(p+8)};
}

// Closed firmware grammar. Reject unknown nodes, duplicate properties,
// extra reservations, and vendor references outside the single test link.
static bool schema(const void *fw)
{
    static const struct {
        char path[64];
        char keys[8][32];
    } rules[] = {
        {"/", {"#address-cells", "#size-cells"}},
        {"/memory", {"device_type", "reg"}},
        {CH, {BOOT, START, END, LIMIT, SEED, REF}},
        {RM, {"#address-cells", "#size-cells", "ranges"}},
        {FW_ADSP, {"reg", "no-map", "phandle"}},
        {SEC, {"reg", "no-map"}}, {FIX, {"reg"}},
        {POOL, {"size", "alignment", WINDOW}},
        {"/vendor-only", {"compatible"}},
    };
    unsigned seen = 0;
    int n = -1;
    while ((n = fdt_next_node(fw, n, NULL)) >= 0) {
        char path[128];
        if (fdt_get_path(fw, n, path, sizeof(path))) return false;
        unsigned i=0;
        for (; i<sizeof(rules)/sizeof(*rules); i++)
            if (!strcmp(path, rules[i].path)) break;
        if (i == sizeof(rules)/sizeof(*rules) || (seen & (1u<<i))) return false;
        seen |= 1u<<i;
        int off;
        unsigned mask=0, expected=0;
        while (rules[i].keys[expected][0]) expected++;
        fdt_for_each_property_offset(off, fw, n) {
            const char *key;
            if (!fdt_getprop_by_offset(fw, off, &key, NULL)) return false;
            unsigned j=0;
            while (j<expected && strcmp(key, rules[i].keys[j])) j++;
            if (j==expected || (mask & (1u<<j))) return false;
            mask |= 1u<<j;
        }
        if (mask != (1u<<expected)-1) return false;
    }
    if (n != -FDT_ERR_NOTFOUND || seen != (1u<<(sizeof(rules)/sizeof(*rules)))-1) return false;
    int rm = fdt_path_offset(fw, RM);
    return fdt_address_cells(fw, 0)==2 && fdt_size_cells(fw, 0)==2 &&
           fdt_address_cells(fw, rm)==2 && fdt_size_cells(fw, rm)==2 &&
           get(fw, RM, "ranges", 0) && get(fw, SEC, "no-map", 0) &&
           exact(fw, "/memory", "device_type", "memory") &&
           exact(fw, "/vendor-only", "compatible", "test,discard") &&
           fdt_num_mem_rsv(fw)==1;
}

static bool target(const void *t, const char *path, const char *src, const char *key)
{
    const fdt32_t *id = get(t, src, key, 4);
    const u8 *r = get(t, path, "reg", 16);
    return id && r && be64(r)==0x85700000 && be64(r+8)==0x2800000 &&
           get(t, path, "no-map", 0) &&
           fdt_node_offset_by_phandle(t, fdt32_ld(id)) == fdt_path_offset(t, path);
}

// Validate all static spans before testing the dynamic request. The bounded
// top-down search predicts feasibility only. It never allocates physical RAM.
static enum error ranges(const void *t, const void *fw, struct memory *m,
                         const struct placement *placement)
{
    const u8 *banks=get(fw,"/memory","reg",32), *limits=get(fw,CH,LIMIT,32);
    const u8 *start=get(fw,CH,START,8), *end=get(fw,CH,END,8);
    if (!banks || !limits || !start || !end || be64(end)<=be64(start)) return RANGE;
    for (unsigned i=0;i<2;i++) {
        m->bank[i]=pair(banks+16*i);
        m->usable[i]=pair(limits+16*i);
        if (!contains(m->bank[i],m->usable[i])) return RANGE;
    }
    if (m->bank[0].start!=0x40000000 || m->bank[0].start+m->bank[0].size >= m->bank[1].start ||
        !protect(m,(struct region){be64(start),be64(end)-be64(start)})) return RANGE;
    int n, len, rm=fdt_path_offset(t,RM);
    if (rm<0 || fdt_num_mem_rsv(t)!=0) return SCHEMA;
    fdt_for_each_subnode(n,t,rm) {
        const u8 *reg=fdt_getprop(t,n,"reg",&len);
        if (!reg || len!=16 || !protect(m,pair(reg))) return RANGE;
    }
    struct region hdr;
    if (fdt_get_mem_rsv(fw,0,&hdr.start,&hdr.size) || hdr.start!=HEADER_ADDR ||
        !protect(m,hdr)) return RANGE;
    const u8 *sec=get(fw,SEC,"reg",16), *fix=get(fw,FIX,"reg",16);
    if (!sec || !fix || !protect(m,pair(sec)) || !protect(m,pair(fix)) ||
        be64(sec)!=0xa1200000 || be64(fix)!=0xb0200000) return RANGE;
    const u8 *window=get(fw,POOL,WINDOW,16), *sz=get(fw,POOL,"size",8);
    const u8 *align=get(fw,POOL,"alignment",8);
    if (!window || !sz || !align || be64(sz)!=BLOCK || be64(align)!=BLOCK) return SCHEMA;
    m->window=pair(window);
    if (!in_bank(m,m->window) || m->window.start%BLOCK || m->window.size%BLOCK ||
        m->window.size>16*BLOCK) return RANGE;
    if (placement) {
        if (!protect(m, placement->image) || !protect(m, placement->source))
            return RANGE;
        /* The kernel scan no longer owns the original input. The request
         * must be independent of that input's lifetime. */
        const struct region protected[] = {placement->image, placement->source};
        for (unsigned i = 0; i < 2; i++)
            if (protected[i].start < m->window.start + m->window.size &&
                m->window.start < protected[i].start + protected[i].size)
                return RANGE;
    }
    for (u64 left=m->window.size; left; left-=BLOCK)
        if (free_span(m,(struct region){m->window.start+left-BLOCK,BLOCK})) return OK;
    return EXCLUDED;
}

static int copy_prop(void *dst, const char *path, const void *src, const char *from,
                     const char *key)
{
    int len, n=fdt_path_offset(dst,path);
    const void *p=fdt_getprop(src,fdt_path_offset(src,from),key,&len);
    return !p || n<0 || fdt_setprop(dst,n,key,p,len);
}

static bool packed_tree(const void *fdt, size_t bytes)
{
    if (fdt_check_header(fdt) || fdt_version(fdt) != 17 ||
        fdt_totalsize(fdt) != bytes ||
        fdt_off_mem_rsvmap(fdt) != sizeof(struct fdt_header))
        return false;

    unsigned int offset = fdt_off_dt_struct(fdt);
    int nr = fdt_num_mem_rsv(fdt);
    if (nr < 0 || offset != sizeof(struct fdt_header) + (nr + 1) * 16 ||
        fdt_off_dt_strings(fdt) != offset + fdt_size_dt_struct(fdt) ||
        fdt_off_dt_strings(fdt) + fdt_size_dt_strings(fdt) != bytes)
        return false;

    int depth = 0, pos = 0;
    bool closed = false;
    for (;;) {
        int next;
        uint32_t tag = fdt_next_tag(fdt, pos, &next);
        if (next < 0)
            return false;
        switch (tag) {
        case FDT_BEGIN_NODE:
            if (closed || (!depth && (pos || !fdt_get_name(fdt, pos, NULL) ||
                                      *fdt_get_name(fdt, pos, NULL))))
                return false;
            depth++;
            break;
        case FDT_END_NODE:
            if (!depth)
                return false;
            closed = !--depth;
            break;
        case FDT_PROP:
            if (!depth || !fdt_getprop_by_offset(fdt, pos, NULL, NULL))
                return false;
            break;
        case FDT_NOP:
            break;
        case FDT_END:
            return closed && (unsigned int)next == fdt_size_dt_struct(fdt);
        default:
            return false;
        }
        pos = next;
    }
}

static bool matches(const void *out, const char *path, const void *fw, const char *from,
                    const char *key)
{
    int len;
    const void *v=fdt_getprop(fw,fdt_path_offset(fw,from),key,&len);
    const void *w=v ? get(out,path,key,len) : NULL;
    return w && !memcmp(v,w,len);
}

static bool runtime_ok(const void *s, const void *fw, struct region hdr)
{
    struct region check;
    const u8 *mirror=get(s,MIRROR,"reg",16);
    if (!mirror || be64(mirror)!=hdr.start || be64(mirror+8)!=hdr.size ||
        fdt_num_mem_rsv(s)!=1 || fdt_get_mem_rsv(s,0,&check.start,&check.size) ||
        check.start!=hdr.start || check.size!=hdr.size) return false;
    return matches(s,MEM,fw,"/memory","reg") &&
           matches(s,CH,fw,CH,BOOT) && matches(s,CH,fw,CH,SEED) &&
           matches(s,CH,fw,CH,LIMIT) && matches(s,CH,fw,CH,START) &&
           matches(s,CH,fw,CH,END) && matches(s,SEC,fw,SEC,"reg") &&
           get(s,SEC,"no-map",0) && matches(s,FIX,fw,FIX,"reg") &&
           matches(s,POOL,fw,POOL,"size") && matches(s,POOL,fw,POOL,"alignment") &&
           matches(s,POOL,fw,POOL,WINDOW);
}

static enum error stage(const void *t, const void *fw, void *s, size_t cap,
                        const struct placement *placement)
{
    if (!schema(fw)) return SCHEMA;
    if (!target(fw,FW_ADSP,CH,REF) || !target(t,ADSP,DSP,"memory-region")) return REFERENCE;
    int len;
    const char *args=fdt_getprop(fw,fdt_path_offset(fw,CH),BOOT,&len);
    const void *seed=get(fw,CH,SEED,8);
    // Test-only rodata override witnesses the early feature consumer; no mem= or nokaslr.
    if (!args || len<2 || len>128 || args[len-1] || memchr(args,0,len-1) ||
        !(exact(fw,CH,BOOT,VIRT_BOOT_ONE) || exact(fw,CH,BOOT,VIRT_BOOT_TWO)) ||
        !seed || !be64(seed)) return SCHEMA;
    struct memory m={0};
    enum error err=ranges(t,fw,&m,placement);
    if (err) return err;
    struct region hdr;
    if (fdt_get_mem_rsv(fw,0,&hdr.start,&hdr.size) || fdt_open_into(t,s,cap) ||
        fdt_add_mem_rsv(s,hdr.start,hdr.size) || copy_prop(s,MEM,fw,"/memory","reg")) return SPACE;
        const char keys[][32]={BOOT,LIMIT,START,END,SEED};
    for (unsigned i=0;i<5;i++)
        if (copy_prop(s,CH,fw,CH,keys[i])) return SPACE;
    uint32_t local=fdt_get_phandle(s,fdt_path_offset(s,ADSP));
    if (fdt_setprop_u32(s,fdt_path_offset(s,CH),REF,local)) return SPACE;
    const char children[][64]={SEC,FIX,POOL,MIRROR};
    for (unsigned i=0;i<4;i++)
        if (fdt_add_subnode(s,fdt_path_offset(s,RM),children[i]+sizeof(RM))<0) return SPACE;
    fdt64_t reg[]={cpu_to_fdt64(hdr.start),cpu_to_fdt64(hdr.size)};
    if (fdt_setprop(s,fdt_path_offset(s,MIRROR),"reg",reg,sizeof(reg)) ||
        copy_prop(s,SEC,fw,SEC,"reg") || copy_prop(s,SEC,fw,SEC,"no-map") ||
        copy_prop(s,FIX,fw,FIX,"reg") || copy_prop(s,POOL,fw,POOL,"size") ||
        copy_prop(s,POOL,fw,POOL,"alignment") || copy_prop(s,POOL,fw,POOL,WINDOW)) return SPACE;
    if (fdt_pack(s) || !packed_tree(s,fdt_totalsize(s)) || !target(s,ADSP,CH,REF) ||
        !target(s,ADSP,DSP,"memory-region") || !runtime_ok(s,fw,hdr)) return INVALID;
    return OK;
}

static bool bounded(struct input a)
{
    return a.p && !((unsigned long)a.p%8) && a.n>=sizeof(struct fdt_header) && a.n<=MAX_DT &&
           (unsigned long)a.p <= PTR_MAX-a.n;
}

static struct result adapt(struct input t, struct input fw, struct buffer out,
                           struct buffer tmp, const struct placement *placement)
{
    struct input spans[]={t,fw,{out.p,out.n},{tmp.p,tmp.n}};
    for (unsigned i=0;i<4;i++) {
        if (!bounded(spans[i])) return (struct result){.error=BOUNDS};
        unsigned long a=(unsigned long)spans[i].p;
        for (unsigned j=0;j<i;j++) {
            unsigned long b=(unsigned long)spans[j].p;
            if (a<b+spans[j].n && b<a+spans[i].n) return (struct result){.error=BOUNDS};
        }
    }
    for (unsigned i=0;i<2;i++) {
        const void *p=spans[i].p;
        if (!packed_tree(p,spans[i].n))
            return (struct result){.error=FORMAT};
    }
    enum error err=stage(t.p,fw.p,tmp.p,tmp.n,placement);
    size_t size=0;
    if (!err) {
        size=fdt_totalsize(tmp.p);
        if (size>out.n) err=SPACE;
        else memcpy(out.p,tmp.p,size);
    }
    volatile u8 *wipe=tmp.p;
    for (size_t i=0;i<tmp.n;i++) wipe[i]=0;
    if (err) return (struct result){.error=err};
    return (struct result){OK,out.p,size};
}


#include "oneli-fdt-virt-size.h"

static unsigned long select_fdt(struct input template, struct input mapped,
                                struct buffer output, struct buffer scratch,
                                const struct placement *placement)
{
    unsigned long original = (unsigned long)mapped.p;

    if (mapped.n < FDT_TEST_BYTES)
        return original;
    mapped.n = FDT_TEST_BYTES;
    struct result result = adapt(template, mapped, output, scratch, placement);
    return result.error ? original : (unsigned long)result.tree;
}
