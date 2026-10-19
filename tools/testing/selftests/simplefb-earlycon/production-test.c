// SPDX-License-Identifier: GPL-2.0
/*
 * Execute production simplefb DT scanner, console renderer and mapping
 * lifecycle on host. Actual libfdt-backed FDT blobs, not preselected nodes.
 * MOCKS: Linux of_flat_dt_translate_address (ranges subset), font provider,
 * console registration, and physical early/WC mapping to guarded host RAM.
 * No real WC properties, physical memory access or hardware display evidence.
 */
#define SIMPLEFB_EARLYCON_HOST_TEST
#include "../../../../drivers/tty/serial/earlycon-simplefb.c"
#include <stdio.h>
#include <stdlib.h>

#define FDT_CAP 8192
#define GUARD 32
#define FB_CAP 256
#define BASE 0x100000ULL
#define BLACK 0xff000000U
#define WHITE 0xffffffffU

static unsigned checks;
#define CHECK(e) do { checks++; if (!(e)) { \
	fprintf(stderr, "FAIL line %d: %s\\n", __LINE__, #e); exit(1); \
} } while (0)
#define OK(e) CHECK((e) >= 0)
static unsigned char blob[FDT_CAP];
static unsigned char storage[GUARD + FB_CAP + GUARD];
static unsigned char font_data[128 * 2];
static const struct font_desc test_font = {
	.width = 2, .height = 2, .charcount = 128, .data = font_data,
};
static struct console test_console;
static struct earlycon_device device = { .con = &test_console };
const void *initial_boot_params;
static int early_calls, early_unmaps, permanent_calls, permanent_unmaps;
static int fail_early_at, fail_permanent;
static bool registered, font_available;

static int path(const char *p) { return fdt_path_offset(blob, p); }
static void cell(int node, const char *name, u32 v)
{
	OK(fdt_setprop_u32(blob, node, name, v));
}
static void prop(int node, const char *name, const void *v, int len)
{
	OK(fdt_setprop(blob, node, name, v, len));
}
static int chosen(void) { return path("/chosen"); }
static int fbnode(void) { return path("/chosen/fb0"); }

static void make_root(bool with_chosen)
{
	int root, c;
	OK(fdt_create_empty_tree(blob, FDT_CAP));
	initial_boot_params = blob;
	root = path("/");
	CHECK(root >= 0);
	cell(root, "#address-cells", 2);
	cell(root, "#size-cells", 1);
	if (!with_chosen)
		return;
	c = fdt_add_subnode(blob, root, "chosen");
	CHECK(c >= 0);
	/* An empty ranges property means identity to the root. */
	prop(chosen(), "ranges", NULL, 0);
}

static void add_fb(const char *name, const char *status)
{
	int c = chosen(), n;
	fdt32_t reg[] = { cpu_to_fdt32(0), cpu_to_fdt32(BASE),
			  cpu_to_fdt32(96) };
	CHECK(c >= 0);
	n = fdt_add_subnode(blob, c, name);
	CHECK(n >= 0);
	OK(fdt_setprop_string(blob, n, "compatible", "simple-framebuffer"));
	if (status)
		OK(fdt_setprop_string(blob, n, "status", status));
	cell(n, "width", 4);
	cell(n, "height", 4);
	cell(n, "stride", 24);
	OK(fdt_setprop_string(blob, n, "format", "a8r8g8b8"));
	prop(n, "reg", reg, sizeof(reg));
}

static void fixture(void)
{
	make_root(true);
	add_fb("fb0", "okay");
}

static void reset_io(void)
{
	memset(storage, 0x5a, sizeof(storage));
	memset(font_data, 0, sizeof(font_data));
	/* Two-pixel test font, nontrivial diagonals and opaque background. */
	font_data['A' * 2] = 0x80;
	font_data['A' * 2 + 1] = 0x40;
	font_data['B' * 2] = 0xc0;
	font_data['B' * 2 + 1] = 0xc0;
	font_data['C' * 2] = 0x40;
	font_data['C' * 2 + 1] = 0x80;
	font_data['?' * 2] = 0x80;
	font_data['?' * 2 + 1] = 0x40;
	early_calls = early_unmaps = permanent_calls = permanent_unmaps = 0;
	fail_early_at = fail_permanent = 0;
	registered = font_available = true;
	fb_base = fb_size = 0;
	fb_width = fb_height = fb_stride = cur_x = cur_y = 0;
	fb_mapped = NULL;
	fb_dead = false;
	simplefb_con = NULL;
	memset(&test_console, 0, sizeof(test_console));
}

static void ready(void)
{
	CHECK(simplefb_earlycon_setup(&device, NULL) == 0);
	CHECK(test_console.write == simplefb_earlycon_write);
	CHECK(fb_base == BASE);
}
static void write_str(const char *s)
{
	test_console.write(&test_console, s, strlen(s));
}
static u32 pixel(int x, int y)
{
	u32 p;
	CHECK(x >= 0 && x < (int)fb_width && y >= 0 && y < (int)fb_height);
	memcpy(&p, storage + GUARD + y * fb_stride + x * 4, sizeof(p));
	return p;
}
static void guards(void)
{
	unsigned i;
	for (i = 0; i < GUARD; i++) {
		CHECK(storage[i] == 0x5a);
		CHECK(storage[GUARD + FB_CAP + i] == 0x5a);
	}
}

/* Real libfdt traversal. These thin OF lookups call libfdt directly. */
int of_get_flat_dt_root(void) { return path("/"); }
int of_get_flat_dt_subnode_by_name(int node, const char *name)
{
	return fdt_subnode_offset(initial_boot_params, node, name);
}
int of_flat_dt_is_compatible(int node, const char *compatible)
{
	return fdt_node_check_compatible(initial_boot_params, node, compatible) == 0;
}
const void *of_get_flat_dt_prop(int node, const char *name, int *len)
{
	return fdt_getprop(initial_boot_params, node, name, len);
}
static int cells(int node, const char *key)
{
	int len;
	const fdt32_t *p = fdt_getprop(initial_boot_params, node, key, &len);
	if (!p || len != 4)
		return -1;
	return fdt32_to_cpu(*p);
}
static u64 words(const fdt32_t *p, int n)
{
	u64 v = 0;
	int i;
	for (i = 0; i < n; i++)
		v = (v << 32) | fdt32_to_cpu(p[i]);
	return v;
}
/*
 * MOCK of_flat_dt_translate_address: accepts identity ranges (zero length)
 * or one explicit chosen->root ranges entry; rejects other layouts. This
 * uses real libfdt properties but NOT the production OF address translator.
 */
u64 of_flat_dt_translate_address(int node)
{
	int c = fdt_parent_offset(initial_boot_params, node);
	int root = fdt_parent_offset(initial_boot_params, c);
	int ac, sc, pac, len, rlen;
	const fdt32_t *reg, *ranges;
	u64 addr, from, to, size;
	if (c < 0 || root < 0)
		return OF_BAD_ADDR;
	ac = cells(c, "#address-cells");
	sc = cells(c, "#size-cells");
	pac = cells(root, "#address-cells");
	if (ac < 0) ac = pac;
	if (sc < 0) sc = cells(root, "#size-cells");
	if (ac < 1 || ac > 2 || sc < 1 || sc > 2 ||
	    pac < 1 || pac > 2)
		return OF_BAD_ADDR;
	reg = fdt_getprop(initial_boot_params, node, "reg", &len);
	if (!reg || len < ac * 4)
		return OF_BAD_ADDR;
	addr = words(reg, ac);
	ranges = fdt_getprop(initial_boot_params, c, "ranges", &rlen);
	if (!ranges || rlen < 0)
		return OF_BAD_ADDR;
	if (!rlen)
		return addr;
	if (rlen != (ac + pac + sc) * 4)
		return OF_BAD_ADDR;
	from = words(ranges, ac);
	to = words(ranges + ac, pac);
	size = words(ranges + ac + pac, sc);
	if (addr < from || addr - from >= size ||
	    to > UINT64_MAX - (addr - from))
		return OF_BAD_ADDR;
	return to + addr - from;
}

const struct font_desc *find_font(const char *name)
{
	(void)name;
	return font_available ? &test_font : NULL;
}
const struct font_desc *get_default_font(int x, int y, unsigned int *a,
					 unsigned int *b)
{
	(void)x; (void)y; (void)a; (void)b;
	return font_available ? &test_font : NULL;
}
bool console_is_registered(const struct console *con)
{
	return registered && con == &test_console;
}
static void *map_host(u64 address, size_t length)
{
	if (address < BASE || address - BASE > FB_CAP ||
	    length > FB_CAP - (size_t)(address - BASE))
		return NULL;
	return storage + GUARD + (size_t)(address - BASE);
}
void *early_memremap_prot(u64 address, unsigned long length,
			  unsigned long prot)
{
	(void)prot;
	early_calls++;
	if (early_calls == fail_early_at)
		return NULL;
	return map_host(address, length);
}
void early_memunmap(void *address, unsigned long length)
{
	(void)address; (void)length;
	early_unmaps++;
}
void *memremap(u64 address, size_t length, int flags)
{
	(void)flags;
	permanent_calls++;
	return fail_permanent ? NULL : map_host(address, length);
}
void memunmap(void *address)
{
	CHECK(address == storage + GUARD);
	permanent_unmaps++;
}

static void parser_cases(void)
{
	fdt32_t reg3[] = { cpu_to_fdt32(0), cpu_to_fdt32(BASE),
			 cpu_to_fdt32(96) };
	const char badformat[9] = { 'a','8','r','8','g','8','b','8','X' };
	const char truncated[4] = { 'o','k','a','y' };
	int root;
	u64 bytes;

	reset_io(); make_root(false);
	CHECK(simplefb_earlycon_scan_dt() == -ENODEV);
	reset_io(); make_root(true);
	CHECK(simplefb_earlycon_scan_dt() == -ENODEV);
	reset_io(); make_root(true); add_fb("fb0", "disabled");
	CHECK(simplefb_earlycon_scan_dt() == -ENODEV);
	reset_io(); fixture();
	CHECK(simplefb_earlycon_scan_dt() == 0 && fb_size == 96);
	reset_io(); make_root(true); add_fb("fb0", NULL);
	CHECK(simplefb_earlycon_scan_dt() == 0);
	reset_io(); fixture(); add_fb("fb1", "disabled");
	CHECK(simplefb_earlycon_scan_dt() == 0);
	reset_io(); fixture(); add_fb("fb1", "okay");
	CHECK(simplefb_earlycon_scan_dt() == -EEXIST);
	reset_io(); fixture();
	prop(fbnode(), "status", truncated, sizeof(truncated));
	CHECK(simplefb_earlycon_scan_dt() == -ENODEV);
	reset_io(); fixture();
	prop(fbnode(), "format", badformat, sizeof(badformat));
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture();
	prop(fbnode(), "width", reg3, 3);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture();
	prop(fbnode(), "reg", reg3, 8);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture();
	OK(fdt_delprop(blob, path("/"), "#address-cells"));
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture();
	cell(fbnode(), "width", 7);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL); /* stride 24 */
	reset_io(); fixture();
	cell(fbnode(), "stride", 28);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL); /* reg 96 */
	reset_io(); fixture();
	prop(chosen(), "ranges", reg3, 2);
	CHECK(simplefb_earlycon_scan_dt() == -ENXIO);

	/* Supported child address/size cell layout with explicit translation. */
	reset_io(); fixture();
	cell(chosen(), "#address-cells", 1);
	cell(chosen(), "#size-cells", 1);
	{
		fdt32_t reg[] = { cpu_to_fdt32(0x80), cpu_to_fdt32(96) };
		fdt32_t ranges[] = { cpu_to_fdt32(0x80), cpu_to_fdt32(0),
				    cpu_to_fdt32(BASE), cpu_to_fdt32(256) };
		prop(fbnode(), "reg", reg, sizeof(reg));
		prop(chosen(), "ranges", ranges, sizeof(ranges));
	}
	CHECK(simplefb_earlycon_scan_dt() == 0 && fb_base == BASE);

	/* Two-cell size and inherited two-cell address. */
	reset_io(); fixture();
	cell(chosen(), "#size-cells", 2);
	{
		fdt32_t reg[] = { cpu_to_fdt32(0), cpu_to_fdt32(BASE),
				cpu_to_fdt32(0), cpu_to_fdt32(96) };
		prop(fbnode(), "reg", reg, sizeof(reg));
	}
	CHECK(simplefb_earlycon_scan_dt() == 0);
	reset_io(); fixture(); cell(chosen(), "#address-cells", 3);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture(); cell(fbnode(), "height", 0);
	CHECK(simplefb_earlycon_scan_dt() == -EINVAL);
	reset_io(); fixture();
	CHECK(simplefb_earlycon_scan_dt() == 0);
	CHECK(simplefb_early_layout_valid(&(struct simplefb_early_layout) {
		.base = fb_base, .span = 96, .width = fb_width,
		.height = fb_height, .stride = fb_stride }, &bytes));
	root = of_get_flat_dt_root();
	CHECK(root >= 0);
}

static void rendering_cases(void)
{
	reset_io(); fixture(); ready();
	write_str("A");
	CHECK(pixel(0, 0) == WHITE && pixel(1, 0) == BLACK);
	CHECK(pixel(0, 1) == BLACK && pixel(1, 1) == WHITE);
	CHECK(pixel(2, 0) == BLACK);
	CHECK(pixel(0, 2) == 0x5a5a5a5aU);
	CHECK(pixel(5 - 2, 1) == BLACK);
	CHECK(storage[GUARD + 4 * 4] == 0); /* padded stride cleared */
	CHECK(cur_x == 2 && cur_y == 0);
	write_str("BC");
	CHECK(pixel(2, 0) == WHITE && pixel(3, 1) == WHITE);
	CHECK(pixel(0, 2) == BLACK && pixel(1, 2) == WHITE);
	CHECK(pixel(0, 3) == WHITE && pixel(1, 3) == BLACK);
	CHECK(cur_x == 2 && cur_y == 2);
	CHECK(early_calls == early_unmaps);
	guards();

	reset_io(); fixture(); ready();
	write_str("A\nC");
	CHECK(pixel(0, 0) == WHITE);
	CHECK(pixel(1, 2) == WHITE && pixel(0, 3) == WHITE);
	CHECK(cur_y == 2);
	write_str("\nB");
	CHECK(cur_y == 0);
	CHECK(pixel(0, 0) == WHITE && pixel(1, 0) == WHITE);
	guards();

	reset_io(); fixture(); ready();
	{
		const char unsupported[] = { (char)0xff, 0 };
		write_str(unsupported);
	}
	CHECK(pixel(0, 0) == WHITE && pixel(1, 0) == BLACK);
	guards();

	/* Smallest font-fitting geometry; one reused line, padded stride. */
	reset_io(); fixture();
	cell(fbnode(), "width", 2);
	cell(fbnode(), "height", 2);
	cell(fbnode(), "stride", 12);
	{
		fdt32_t reg[] = { cpu_to_fdt32(0), cpu_to_fdt32(BASE),
				cpu_to_fdt32(24) };
		prop(fbnode(), "reg", reg, sizeof(reg));
	}
	ready();
	write_str("AB");
	CHECK(cur_x == 0 && cur_y == 0);
	CHECK(pixel(0, 0) == WHITE && pixel(1, 0) == WHITE);
	CHECK(pixel(0, 1) == WHITE && pixel(1, 1) == WHITE);
	write_str("C");
	CHECK(pixel(0, 0) == BLACK && pixel(1, 0) == WHITE);
	CHECK(pixel(0, 1) == WHITE && pixel(1, 1) == BLACK);
	guards();

	reset_io(); fixture(); ready(); fail_early_at = 1;
	write_str("A");
	CHECK(early_calls == 1 && early_unmaps == 0);
	CHECK(pixel(0, 0) == 0x5a5a5a5aU);
	guards();
	reset_io(); fixture(); ready(); fail_early_at = 2;
	write_str("A");
	CHECK(early_calls == 2 && early_unmaps == 1);
	CHECK(pixel(0, 0) == BLACK);
	CHECK(pixel(0, 1) == 0x5a5a5a5aU);
	guards();
	reset_io(); fixture(); font_available = false;
	CHECK(simplefb_earlycon_setup(&device, NULL) == -ENODEV);
}

static void lifecycle_cases(void)
{
	reset_io(); fixture(); ready();
	registered = false;
	CHECK(simplefb_earlycon_remap() == 0 && permanent_calls == 0);
	registered = true;
	CHECK(simplefb_earlycon_remap() == 0 && permanent_calls == 1);
	{
		int old = early_calls;
		write_str("A");
		CHECK(early_calls == old);
	}
	CHECK(simplefb_earlycon_unmap() == 0);
	CHECK(permanent_unmaps == 0 && fb_mapped != NULL);
	registered = false;
	CHECK(simplefb_earlycon_unmap() == 0);
	CHECK(permanent_unmaps == 1 && fb_mapped == NULL && fb_dead);
	{
		int old = permanent_calls;
		write_str("A");
		CHECK(permanent_calls == old);
	}
	guards();

	reset_io(); fixture(); ready(); fail_permanent = 1;
	CHECK(simplefb_earlycon_remap() == -ENOMEM);
	CHECK(fb_dead && !fb_mapped && permanent_calls == 1);
	write_str("A");
	CHECK(early_calls == 0); /* no .init mapping fallback after failure */
	guards();
}

int main(void)
{
	parser_cases();
	rendering_cases();
	lifecycle_cases();
	printf("PASS: %u checks; production FDT scan/render/remap executed; OF translation and mappings mocked\n", checks);
	return 0;
}
