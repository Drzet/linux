// SPDX-License-Identifier: GPL-2.0-only
/*
 * A watchdog on one processor core that Linux gives up while it runs.
 *
 * The core leaves Linux by CPU hotplug and is started again by PSCI CPU_ON
 * in a small loop of its own, without MMU, interrupts and stack. It watches
 * a number that Linux has to change. If that stays the same for the timeout,
 * it restarts the phone by PSCI SYSTEM_RESET. After a stop the core switches
 * itself off and goes back to Linux.
 *
 * The Gunyah watchdog of this phone counts, but does not reset (issue 58).
 * Idea: the countdown core in the loader of fotlim/xiaomi-thor-mainline, same
 * chip. No code taken from there.
 *
 * Not covered: whatever stops this core as well, a stuck bus or a stuck
 * hypervisor.
 */

#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/reboot.h>
#include <linux/smp.h>
#include <linux/suspend.h>
#include <linux/vmalloc.h>
#include <linux/watchdog.h>
#include <asm/arch_timer.h>
#include <asm/barrier.h>
#include <asm/cputype.h>
#include <uapi/linux/psci.h>

/* Offsets are used in the loop below */
struct shared {
	u64 beat;	/*  0, Linux: any change counts */
	u64 echo;	/*  8, core: the last beat it has seen */
	u64 alive;	/* 16, core: goes up in every round */
	u64 limit;	/* 24, Linux: timeout in ticks of the counter */
	u64 order;	/* 32, Linux: not 0 means stop */
	u64 state;	/* 40, core: 1 watches, 2 goes off, 3 could not go off */
};

/*
 * x0 holds the physical address of the shared page. The loop only uses
 * registers, that page and the counter. It compares the counter with itself,
 * so an offset between cores does not matter. WFE wakes by the event stream
 * of the timer, every few milliseconds.
 */
#define CORE_LOOP(name, call)						\
asm(	".pushsection .rodata, \"a\"\n"					\
	".balign 8\n"							\
	#name "_start:\n"						\
	"	msr	daifset, #0xf\n"				\
	"	mov	x19, x0\n"					\
	"	mrs	x1, cntkctl_el1\n"				\
	"	bic	x1, x1, #0xf8\n"				\
	"	mov	x2, #0xf4\n"	/* bit 15, rising, enabled */	\
	"	orr	x1, x1, x2\n"					\
	"	msr	cntkctl_el1, x1\n"				\
	"	isb\n"							\
	"	mov	x23, #0\n"					\
	"	ldr	x21, [x19]\n"					\
	"	str	x21, [x19, #8]\n"				\
	"	mrs	x22, cntvct_el0\n"				\
	"	mov	x5, #1\n"					\
	"	str	x5, [x19, #40]\n"				\
	"1:	wfe\n"							\
	"	isb\n"							\
	"	mrs	x2, cntvct_el0\n"				\
	"	add	x23, x23, #1\n"					\
	"	str	x23, [x19, #16]\n"				\
	"	ldr	x3, [x19]\n"					\
	"	cmp	x3, x21\n"					\
	"	b.eq	2f\n"						\
	"	mov	x21, x3\n"					\
	"	mov	x22, x2\n"					\
	"	str	x3, [x19, #8]\n"				\
	"2:	ldr	x4, [x19, #32]\n"				\
	"	cbnz	x4, 4f\n"					\
	"	ldr	x20, [x19, #24]\n"				\
	"	sub	x5, x2, x22\n"					\
	"	cmp	x5, x20\n"					\
	"	b.lo	1b\n"						\
	"3:	mov	w0, #0x0009\n"	/* SYSTEM_RESET */		\
	"	movk	w0, #0x8400, lsl #16\n"				\
	"	mov	x1, #0\n"					\
	"	mov	x2, #0\n"					\
	"	mov	x3, #0\n"					\
	"	" call "	#0\n"					\
	"	mov	w0, #0x0012\n"	/* SYSTEM_RESET2, warm */	\
	"	movk	w0, #0xc400, lsl #16\n"				\
	"	mov	x1, #0\n"					\
	"	mov	x2, #0\n"					\
	"	mov	x3, #0\n"					\
	"	" call "	#0\n"					\
	"	b	3b\n"						\
	"4:	mov	x5, #2\n"					\
	"	str	x5, [x19, #40]\n"				\
	"	dsb	sy\n"						\
	"	mov	w0, #0x0002\n"	/* CPU_OFF */			\
	"	movk	w0, #0x8400, lsl #16\n"				\
	"	mov	x1, #0\n"					\
	"	mov	x2, #0\n"					\
	"	mov	x3, #0\n"					\
	"	" call "	#0\n"					\
	"	mov	x5, #3\n"					\
	"	str	x5, [x19, #40]\n"				\
	"5:	wfe\n"							\
	"	b	5b\n"						\
	#name "_end:\n"							\
	".popsection\n");						\
extern const char name##_start[], name##_end[]

CORE_LOOP(core_smc, "smc");
CORE_LOOP(core_hvc, "hvc");

static_assert(offsetof(struct shared, echo) == 8 && offsetof(struct shared, alive) == 16 &&
	      offsetof(struct shared, limit) == 24 && offsetof(struct shared, order) == 32 &&
	      offsetof(struct shared, state) == 40);

static unsigned int cpu = 1;

static bool use_hvc, watching, lost;
static struct page *code_page, *data_page;
static struct shared *sh;	/* mapped uncached, the core has no caches on */
static u64 mpidr, last_alive;
static ktime_t last_look;
static struct watchdog_device wdd;

static long psci(u32 fn, u64 a, u64 b, u64 c)
{
	struct arm_smccc_res res;

	if (use_hvc)
		arm_smccc_hvc(fn, a, b, c, 0, 0, 0, 0, &res);
	else
		arm_smccc_smc(fn, a, b, c, 0, 0, 0, 0, &res);
	/* CPU_ON and AFFINITY_INFO return 32 bits with a sign */
	return (s32)res.a0;
}

static void put(u64 *p, u64 v)
{
	WRITE_ONCE(*p, v);
	dsb(sy);
}

static void to_memory(void *p, size_t n)
{
	unsigned long a = (unsigned long)p, line = 4 << cpuid_feature_extract_unsigned_field(read_sysreg(ctr_el0), CTR_EL0_DminLine_SHIFT);

	dsb(sy);
	for (; a < (unsigned long)p + n; a += line)
		asm volatile("dc civac, %0" : : "r" (a) : "memory");
	dsb(sy);
	asm volatile("ic ialluis" : : : "memory");
	dsb(sy);
	isb();
}

static bool is_off(void)
{
	return psci(PSCI_0_2_FN64_AFFINITY_INFO, mpidr, 0, 0) == PSCI_0_2_AFFINITY_LEVEL_OFF;
}

static bool wait_off(void)
{
	int i;

	for (i = 0; i < 200; i++) {
		if (is_off())
			return true;
		usleep_range(5000, 6000);
	}
	return is_off();
}

/* The core has seen this very beat and goes on running: both directions work */
static bool sees_beat(void)
{
	u64 b = READ_ONCE(sh->beat) + 1, a = READ_ONCE(sh->alive);
	int i;

	put(&sh->beat, b);
	for (i = 0; i < 100; i++) {
		if (READ_ONCE(sh->state) == 1 && READ_ONCE(sh->echo) == b && READ_ONCE(sh->alive) > a + 2)
			return true;
		usleep_range(5000, 6000);
	}
	return false;
}

/* Three in a row: the first can be the one that it reads at its start anyway */
static bool answers(void)
{
	return sees_beat() && sees_beat() && sees_beat();
}

static void set_limit(unsigned int s)
{
	put(&sh->limit, (u64)s * arch_timer_get_cntfrq());
}

static void read_mpidr(void *p)
{
	*(u64 *)p = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;
}

/* Never give back memory that a core may still run from */
static int give_up(const char *why)
{
	if (!lost)
		__module_get(THIS_MODULE);
	lost = true;
	pr_crit("%s, CPU%u is lost until the next restart\n", why, cpu);
	return -EIO;
}

/* Out of its loop and back to Linux */
static int bring_back(void)
{
	int ret;

	put(&sh->order, 1);
	if (!wait_off())
		return give_up(READ_ONCE(sh->state) == 3 ? "the core cannot switch itself off" : "the core does not answer");
	watching = false;
	ret = add_cpu(cpu);
	if (ret)
		pr_err("CPU%u is off, but does not come back to Linux: %d\n", cpu, ret);
	return ret;
}

static int core_start(struct watchdog_device *w)
{
	long ret;

	if (lost)
		return -EIO;
	if (watching)
		return 0;
	if (!cpu || cpu >= nr_cpu_ids || !cpu_online(cpu) || num_online_cpus() < 3)
		return -EINVAL;
	ret = smp_call_function_single(cpu, read_mpidr, &mpidr, 1);
	if (ret)
		return ret;
	ret = remove_cpu(cpu);
	if (ret)
		return ret < 0 ? ret : -EBUSY;
	if (!wait_off()) {
		pr_err("CPU%u did not go off\n", cpu);
		add_cpu(cpu);
		return -EIO;
	}

	put(&sh->order, 0);
	put(&sh->state, 0);
	put(&sh->alive, 0);
	put(&sh->echo, ~READ_ONCE(sh->beat));
	/* Generous until it has answered, so a slow start is no restart */
	set_limit(w->timeout + 10);
	ret = psci(PSCI_0_2_FN64_CPU_ON, mpidr, page_to_phys(code_page), page_to_phys(data_page));
	if (ret) {
		pr_err("CPU%u was not started: %ld\n", cpu, ret);
		add_cpu(cpu);
		return -EIO;
	}
	watching = true;
	if (!answers()) {
		pr_err("the core does not run its loop, state %llu, rounds %llu\n",
		       READ_ONCE(sh->state), READ_ONCE(sh->alive));
		bring_back();
		return -EIO;
	}
	set_limit(w->timeout);
	last_alive = READ_ONCE(sh->alive);
	WRITE_ONCE(last_look, ktime_get());
	pr_info("CPU%u watches, %u s\n", cpu, w->timeout);
	return 0;
}

static int core_stop(struct watchdog_device *w)
{
	int ret;

	if (!watching)
		return 0;
	if (lost)
		return -EIO;
	ret = bring_back();
	if (!ret)
		pr_info("stopped, CPU%u is back\n", cpu);
	return watching ? ret : 0;
}

static int core_ping(struct watchdog_device *w)
{
	u64 a = READ_ONCE(sh->alive);

	put(&sh->beat, READ_ONCE(sh->beat) + 1);
	if (a == last_alive && ktime_ms_delta(ktime_get(), last_look) < 1000)
		return 0;
	/* Who watches the watchdog: a second without a single round */
	if (a == last_alive) {
		pr_crit_ratelimited("the core on CPU%u stands still, NOBODY WATCHES\n", cpu);
		return -EIO;
	}
	last_alive = a;
	WRITE_ONCE(last_look, ktime_get());
	return 0;
}

static int __init core_init(void)
{
	const char *from, *to, *method = NULL;
	struct device_node *np;
	int ret = -ENOMEM;

	/* The second name is the emulator's board, for the tests */
	if (!of_machine_is_compatible("motorola,oneli") && !of_machine_is_compatible("linux,dummy-virt"))
		return -ENODEV;
	np = of_find_node_by_path("/psci");
	if (!np)
		return -ENODEV;
	if (!of_property_read_string(np, "method", &method))
		use_hvc = !strcmp(method, "hvc");
	if (!method || (!use_hvc && strcmp(method, "smc"))) {
		of_node_put(np);
		return -ENODEV;
	}
	of_node_put(np);
	from = use_hvc ? core_hvc_start : core_smc_start;
	to = use_hvc ? core_hvc_end : core_smc_end;

	code_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	data_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!code_page || !data_page)
		goto free;
	memcpy(page_address(code_page), from, to - from);
	to_memory(page_address(code_page), PAGE_SIZE);
	to_memory(page_address(data_page), PAGE_SIZE);
	sh = vmap(&data_page, 1, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	if (!sh)
		goto free;

	wdd.timeout = 10;
	return 0;
free:
	if (code_page)
		__free_page(code_page);
	if (data_page)
		__free_page(data_page);
	return ret;
}

static void core_exit(void)
{
	if (watching) {
		pr_crit("unloaded with a running core, its memory stays\n");
		return;
	}
	vunmap(sh);
	__free_page(code_page);
	__free_page(data_page);
}

static s64 oneli_watchcat_age_ms(void)
{
	if (!READ_ONCE(watching) || READ_ONCE(sh->state) != 1 ||
	    READ_ONCE(wdd.timeout) != 10)
		return -1;
	return ktime_ms_delta(ktime_get(), READ_ONCE(last_look));
}
