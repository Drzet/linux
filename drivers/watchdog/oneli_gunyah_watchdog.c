// SPDX-License-Identifier: GPL-2.0-only
/*
 * Oneli: one Gunyah timer for the running Linux system and flip charger.
 * ABI adapted from Qualcomm's Gunyah watchdog (Hrishabh Rajput) and
 * the reviewed flip split/stop-machine experiments (#58, #226).
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/kobject.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/oneli_watchdog.h>
#include <linux/panic_notifier.h>
#include <linux/pm_qos.h>
#include <linux/reboot.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <linux/smp.h>
#include <linux/percpu.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/wait.h>

#define WDT_CALL(n) ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32, \
				       ARM_SMCCC_OWNER_VENDOR_HYP, (n))
#define WDT_CONTROL WDT_CALL(5)
#define WDT_STATUS  WDT_CALL(6)
#define WDT_PET     WDT_CALL(7)
#define WDT_TIME    WDT_CALL(8)
#define BARK_MS 16000U
#define BITE_MS 19000U
#define PET_MS 9360U
#define ACK_MS 500U
#define RETRY_MS 200U
#define HEALTH_MS 12000U
#define FLIP_MS 2500U
#define ONELI_CORES 8U

enum phase { CLIENT_NONE, CLIENT_STARTING, CLIENT_ACTIVE, CLIENT_LEAVING };
enum operation { OP_ARM, OP_FEED, OP_JOIN };

struct oneli_wdt_reply { u32 a0, a1, a2; };
struct oneli_cpu_ack {
	call_single_data_t csd;
	u64 seq, done;
	bool verify_idle, valid;
};

/* Built in: CSDs and their contexts have permanent lifetime, even if an IPI
 * arrives after a failed round, disable, suspend or resume.
 */
static DEFINE_PER_CPU(struct oneli_cpu_ack, acks);
static DEFINE_MUTEX(transition_lock);
static DEFINE_MUTEX(round_lock);
static DEFINE_MUTEX(state_lock);
static DECLARE_WAIT_QUEUE_HEAD(changed);
static atomic_t change_seq = ATOMIC_INIT(0);
static struct pm_qos_request idle_request;
static struct task_struct *feeder;
static struct kobject *watch_kobj;
static u64 round_seq, epoch, lease_number, lease;
static enum phase client;
static bool ready, wanted, owned, healthy, fatal, sleeping, shutting_down;
static bool client_bad, guards, panicking, round_broken, unowned_unclear;
static ktime_t last_pet, last_flip;
static struct oneli_wdt_reply arm_reply;
static const char *arm_stage;

static void wake_feeder(void)
{
	atomic_inc(&change_seq);
	wake_up(&changed);
}

static int wdt_call(unsigned long fn, u32 a, u32 b, u32 expected,
		    struct oneli_wdt_reply *r)
{
	struct arm_smccc_res res = {};

	arm_smccc_smc(fn, a, b, 0, 0, 0, 0, 0, &res);
	r->a0 = (u32)res.a0;
	r->a1 = (u32)res.a1;
	r->a2 = (u32)res.a2;
	if ((s32)r->a0 == -1)
		return -EOPNOTSUPP;
	if (r->a0)
		return -EINVAL;
	if (fn == WDT_STATUS && r->a1 != expected)
		return -EBUSY;
	return 0;
}

static void report_error(const char *stage, int error, const struct oneli_wdt_reply *r)
{
	pr_err_ratelimited("oneli-wdt: %s %d a0=%08x a1=%08x a2=%08x\n",
			   stage, error, r->a0, r->a1, r->a2);
}

static bool all_eight(void)
{
	return num_possible_cpus() == ONELI_CORES &&
	       num_present_cpus() == ONELI_CORES &&
	       num_online_cpus() == ONELI_CORES &&
	       cpumask_equal(cpu_online_mask, cpu_possible_mask) &&
	       cpumask_equal(cpu_online_mask, cpu_present_mask);
}

static bool idle_config_ok(void)
{
	return IS_ENABLED(CONFIG_CPU_IDLE_GOV_MENU) &&
	       !IS_ENABLED(CONFIG_CPU_IDLE_GOV_TEO) &&
	       !IS_ENABLED(CONFIG_CPU_IDLE_GOV_LADDER) &&
	       !IS_ENABLED(CONFIG_CPU_IDLE_GOV_HALTPOLL) &&
	       !IS_ENABLED(CONFIG_IDLE_INJECT) &&
	       IS_ENABLED(CONFIG_ARM_PSCI_CPUIDLE) &&
	       IS_ENABLED(CONFIG_HOTPLUG_CPU);
}

static bool idle_driver_ok(void)
{
	struct cpuidle_driver *d = cpuidle_get_driver();
	int i;

	if (!d || strcmp(d->name, "psci_idle") || !d->state_count ||
	    strcmp(d->states[0].name, "WFI"))
		return false;
	for (i = 1; i < d->state_count; i++)
		if (!d->states[i].exit_latency_ns)
			return false;
	return true;
}

static void ack_cpu(void *arg)
{
	struct oneli_cpu_ack *a = arg;
	u64 seq = READ_ONCE(a->seq);

	WRITE_ONCE(a->valid, a == this_cpu_ptr(&acks) &&
		   (!READ_ONCE(a->verify_idle) || idle_driver_ok()));
	/* Last access to this context in this callback. CSD unlock alone
	 * is not completion; the reader requires this fresh generation.
	 */
	smp_store_release(&a->done, seq);
}

/* round_lock and CPUs read lock held; no state_lock while waiting for IPIs.
 * Never overwrite a pending callback, even after timeout. The next round
 * must solicit new acknowledgments, not reuse late ones.
 */
static int collect_acks(bool verify)
{
	ktime_t until = ktime_add_ms(ktime_get(), ACK_MS);
	u64 seq;
	int cpu, ret = 0;
	bool complete;

	if (round_broken)
		return -EIO;
	for_each_online_cpu(cpu) {
		struct oneli_cpu_ack *a = per_cpu_ptr(&acks, cpu);

		if (smp_load_acquire(&a->done) != READ_ONCE(a->seq))
			return -EAGAIN;
	}
	if (round_seq == U64_MAX)
		return -EOVERFLOW;
	seq = ++round_seq;
	for_each_online_cpu(cpu) {
		struct oneli_cpu_ack *a = per_cpu_ptr(&acks, cpu);
		int err;

		WRITE_ONCE(a->valid, false);
		WRITE_ONCE(a->verify_idle, verify);
		WRITE_ONCE(a->seq, seq);
		err = smp_call_function_single_async(cpu, &a->csd);
		if (err) {
			/* No callback queued by this failed invocation. Never
			 * count this as success even if other CPUs answered.
			 */
			if (err == -EBUSY) {
				round_broken = true;
				return err; /* unexpected occupied CSD; never reuse */
			}
			smp_store_release(&a->done, seq);
			ret = err;
		}
	}
	do {
		if (ktime_compare(ktime_get(), until) >= 0)
			return -ETIMEDOUT;
		complete = true;
		for_each_online_cpu(cpu) {
			struct oneli_cpu_ack *a = per_cpu_ptr(&acks, cpu);

			if (smp_load_acquire(&a->done) != seq) {
				complete = false;
				continue;
			}
			if (!READ_ONCE(a->valid) && !ret)
				ret = -EIO;
		}
		if (complete)
			return ret;
		usleep_range(1000, 2000);
	} while (true);
}

static bool recent_locked(void)
{
	return ready && wanted && owned && healthy && !fatal && !sleeping &&
	       !shutting_down && !READ_ONCE(panicking) &&
	       ktime_ms_delta(ktime_get(), last_pet) < HEALTH_MS;
}

static bool flip_fresh_locked(void)
{
	if (client != CLIENT_ACTIVE)
		return true; /* CLIENT_STARTING/CLIENT_LEAVING have confirmed isolated outputs. */
	if (client_bad || !guards ||
	    ktime_ms_delta(ktime_get(), last_flip) >= FLIP_MS) {
		client_bad = true;
		return false;
	}
	return true;
}

/* state_lock held. Only our own possible timer may be disabled. */
static int disable_locked(void)
{
	struct oneli_wdt_reply d = {}, s = {};
	int ret, off;

	healthy = false;
	if (!owned)
		return 0;
	epoch++;
	ret = wdt_call(WDT_CONTROL, 2, 0, 0, &d);
	off = wdt_call(WDT_STATUS, 0, 0, 0, &s);
	if (ret || off) {
		fatal = true;
		if (ret)
			report_error("disable", ret, &d);
		if (off)
			report_error("off", off, &s);
		return ret ?: off;
	}
	owned = false;
	fatal = false;
	return 0;
}

static int arm_locked(ktime_t ack_start)
{
	ktime_t now;
	int ret;

	if (!ready || !wanted || owned || fatal || sleeping ||
	    shutting_down || READ_ONCE(panicking) || client != CLIENT_NONE)
		return -EBUSY;
	arm_stage = "pre-start";
	ret = wdt_call(WDT_STATUS, 0, 0, 0, &arm_reply);
	if (ret) {
		unowned_unclear = true;
		return ret; /* Foreign or unknown ownership: no writes. */
	}
	unowned_unclear = false;
	arm_stage = "deadlines";
	ret = wdt_call(WDT_TIME, BARK_MS, BITE_MS, 0, &arm_reply);
	if (ret)
		return ret;
	if (ktime_ms_delta(ktime_get(), ack_start) >= ACK_MS)
		return -ETIMEDOUT;
	owned = true; /* Even failed enable may have taken effect. */
	epoch++;
	arm_stage = "enable";
	ret = wdt_call(WDT_CONTROL, 3, 0, 0, &arm_reply);
	if (ret)
		goto failed;
	arm_stage = "first-pet";
	now = ktime_get();
	if (READ_ONCE(panicking) ||
	    ktime_ms_delta(now, ack_start) >= ACK_MS) {
		ret = READ_ONCE(panicking) ? -ESHUTDOWN : -ETIMEDOUT;
		goto failed;
	}
	ret = wdt_call(WDT_PET, 0, 0, 0, &arm_reply);
	if (ret)
		goto failed;
	arm_stage = "post-pet";
	ret = wdt_call(WDT_STATUS, 0, 0, 1, &arm_reply);
	if (ret)
		goto failed;
	last_pet = now;
	healthy = true;
	return 0;
failed:
	/* No client can register before successful arm. Try checked off to
	 * leave the phone usable; in panic leave the possible timer alone.
	 */
	if (!READ_ONCE(panicking))
		disable_locked();
	return ret;
}

static int feed_locked(ktime_t ack_start)
{
	struct oneli_wdt_reply r = {};
	const char *stage = "pre-pet";
	ktime_t now;
	int ret;

	if (!wanted || !owned || fatal || sleeping || shutting_down ||
	    READ_ONCE(panicking))
		return -ESHUTDOWN;
	if (!flip_fresh_locked() || (client == CLIENT_ACTIVE && !all_eight())) {
		client_bad = true;
		healthy = false;
		return -ESTALE;
	}
	ret = wdt_call(WDT_STATUS, 0, 0, 1, &r);
	if (ret)
		goto failed;
	/* Recheck the lease after the SMC, not only before collecting IPIs. */
	if (!flip_fresh_locked() || READ_ONCE(panicking) ||
	    ktime_ms_delta(ktime_get(), ack_start) >= ACK_MS) {
		healthy = false;
		return -ESTALE;
	}
	stage = "pet";
	now = ktime_get();
	ret = wdt_call(WDT_PET, 0, 0, 0, &r);
	if (ret)
		goto failed;
	stage = "post-pet";
	ret = wdt_call(WDT_STATUS, 0, 0, 1, &r);
	if (ret)
		goto failed;
	last_pet = now;
	healthy = true;
	return 0;
failed:
	healthy = false;
	fatal = true; /* No blind repeat of an unresolved SMC. */
	if (client == CLIENT_ACTIVE)
		client_bad = true;
	report_error(stage, ret, &r);
	return ret;
}

static int join_locked(ktime_t ack_start)
{
	struct oneli_wdt_reply r = {};
	int ret;

	if (client != CLIENT_STARTING || !guards || !all_eight() ||
	    !recent_locked())
		return -EAGAIN;
	ret = wdt_call(WDT_STATUS, 0, 0, 1, &r);
	if (ret) {
		healthy = false;
		fatal = true;
		report_error("flip-join", ret, &r);
		return ret;
	}
	if (!recent_locked() ||
	    ktime_ms_delta(ktime_get(), ack_start) >= ACK_MS)
		return -EAGAIN;
	if (lease_number == U64_MAX)
		return -EOVERFLOW;
	lease = ++lease_number;
	last_flip = ktime_get(); /* confirmed isolation, not a charge sample */
	client_bad = false;
	client = CLIENT_ACTIVE;
	return 0;
}

/* Lock order: round -> CPUs read -> state. transition_lock serializes
 * join/leave/manual/PM/reboot, but never holds state across hotplug or IPI.
 * The feeder never takes the flip device's lock.
 */
static int run_round(enum operation op)
{
	u64 before;
	ktime_t started;
	int ret;

	if (!mutex_trylock(&round_lock))
		return -EAGAIN;
	if (!cpus_read_trylock()) {
		mutex_unlock(&round_lock);
		return -EAGAIN;
	}
	mutex_lock(&state_lock);
	before = epoch;
	mutex_unlock(&state_lock);
	started = ktime_get();
	ret = collect_acks(op == OP_JOIN);
	mutex_lock(&state_lock);
	if (!ret && (before != epoch ||
	    ktime_ms_delta(ktime_get(), started) >= ACK_MS))
		ret = -EAGAIN;
	if (!ret) {
		switch (op) {
		case OP_ARM: ret = arm_locked(started); break;
		case OP_FEED: ret = feed_locked(started); break;
		case OP_JOIN: ret = join_locked(started); break;
		}
	} else if (op == OP_FEED && before == epoch) {
		healthy = false;
		pr_warn_ratelimited("oneli-wdt: CPU round incomplete (%d), no pet\n", ret);
	}
	mutex_unlock(&state_lock);
	cpus_read_unlock();
	mutex_unlock(&round_lock);
	return ret;
}

/* transition_lock held; no state_lock while acquiring CPU map/round lock. */
static int arm_once(void)
{
	int ret, i;

	arm_stage = "CPU round";
	memset(&arm_reply, 0, sizeof(arm_reply));
	for (i = 0; i < 3; i++) {
		ret = run_round(OP_ARM);
		/* Only retry a pre-SMC liveness/lock miss, never an SMC. */
		if (!ret || strcmp(arm_stage, "CPU round") ||
		    (ret != -EAGAIN && ret != -ETIMEDOUT) || i == 2)
			break;
		msleep(100);
	}
	if (ret) {
		mutex_lock(&state_lock);
		wanted = false;
		healthy = false;
		pr_err("oneli-wdt: arm failed at %s (%d) a0=%08x a1=%08x a2=%08x possible_owned=%d; no charging\n",
		       arm_stage, ret, arm_reply.a0, arm_reply.a1,
		       arm_reply.a2, owned);
		mutex_unlock(&state_lock);
	} else {
		pr_info("oneli-wdt: armed 16s bark/19s bite, pet 9360ms\n");
	}
	wake_feeder();
	return ret;
}

static void release_guards(void)
{
	if (!guards)
		return;
	cpu_latency_qos_remove_request(&idle_request);
	cpu_hotplug_enable();
	guards = false;
}

/* Only called by flip after its own confirmed pre-inhibit. The transition
 * reservation keeps manual disable/suspend from crossing the join.
 */
int oneli_watchdog_flip_join(u64 *token)
{
	int ret = -EAGAIN;

	if (!token)
		return -EINVAL;
	mutex_lock(&transition_lock);
	mutex_lock(&state_lock);
	if (client != CLIENT_NONE || !recent_locked() || !idle_config_ok())
		goto out_state;
	client = CLIENT_STARTING;
	mutex_unlock(&state_lock);

	cpu_hotplug_disable();
	if (!all_eight()) {
		cpu_hotplug_enable();
		ret = -EBUSY;
		goto rollback;
	}
	cpu_latency_qos_add_request(&idle_request, 0);
	if (!cpu_latency_qos_request_active(&idle_request)) {
		cpu_hotplug_enable();
		ret = -EIO;
		goto rollback;
	}
	guards = true;
	/* New IPIs after the QoS request are a rendezvous with every CPU,
	 * including CPUs that had selected a deeper state before the request.
	 * IRQ-disabled PSCI idle selection cannot accept an IPI until exit.
	 */
	ret = run_round(OP_JOIN);
	if (!ret) {
		mutex_lock(&state_lock);
		*token = lease;
		mutex_unlock(&state_lock);
		pr_info("oneli-wdt: flip joined, latency QoS 0, eight CPUs\n");
		mutex_unlock(&transition_lock);
		wake_feeder();
		return 0;
	}
	release_guards();
rollback:
	mutex_lock(&state_lock);
	client = CLIENT_NONE;
out_state:
	mutex_unlock(&state_lock);
	mutex_unlock(&transition_lock);
	wake_feeder();
	return ret;
}
EXPORT_SYMBOL_GPL(oneli_watchdog_flip_join);

s64 oneli_watchdog_flip_age(u64 token)
{
	s64 age = -1;

	if (!mutex_trylock(&state_lock))
		return -1;
	if (client == CLIENT_ACTIVE && token && token == lease &&
	    recent_locked() && flip_fresh_locked())
		age = ktime_ms_delta(ktime_get(), last_flip);
	mutex_unlock(&state_lock);
	return age;
}
EXPORT_SYMBOL_GPL(oneli_watchdog_flip_age);

int oneli_watchdog_flip_heartbeat(u64 token)
{
	struct oneli_wdt_reply r = {};
	int ret = -ESTALE;

	if (!mutex_trylock(&state_lock))
		return -EBUSY;
	if (client != CLIENT_ACTIVE || !token || token != lease)
		goto out;
	if (!recent_locked() || !flip_fresh_locked() || !all_eight()) {
		client_bad = true;
		goto out;
	}
	ret = wdt_call(WDT_STATUS, 0, 0, 1, &r);
	if (ret) {
		client_bad = true;
		healthy = false;
		fatal = true;
		report_error("flip-heartbeat", ret, &r);
	} else if (!recent_locked() || !flip_fresh_locked()) {
		client_bad = true;
		ret = -ESTALE;
	} else {
		last_flip = ktime_get();
	}
out:
	mutex_unlock(&state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(oneli_watchdog_flip_heartbeat);

/* Caller has confirmed CE, both paths and charge state off. Never pets or
 * disarms the system watchdog on ordinary leave. Unresolved removal leaves
 * the lease and its guards in this built-in static state, not a device ptr.
 */
int oneli_watchdog_flip_leave(u64 token)
{
	int ret = -ESTALE;

	mutex_lock(&transition_lock);
	mutex_lock(&state_lock);
	if (client != CLIENT_ACTIVE || !token || token != lease)
		goto out;
	client = CLIENT_LEAVING;
	mutex_unlock(&state_lock);
	release_guards();
	mutex_lock(&state_lock);
	client = CLIENT_NONE;
	lease = 0;
	client_bad = false;
	if (shutting_down)
		disable_locked();
	pr_info("oneli-wdt: flip left after confirmed off, guards released\n");
	ret = 0;
out:
	mutex_unlock(&state_lock);
	mutex_unlock(&transition_lock);
	wake_feeder();
	return ret;
}
EXPORT_SYMBOL_GPL(oneli_watchdog_flip_leave);

static int feeder_thread(void *unused)
{
	while (!kthread_should_stop()) {
		long delay = MAX_SCHEDULE_TIMEOUT;
		int seq, ret;
		bool arm, feed;
		s64 remaining;

		mutex_lock(&state_lock);
		seq = atomic_read(&change_seq);
		arm = ready && wanted && !owned && !fatal && !sleeping &&
		      !shutting_down && !READ_ONCE(panicking);
		remaining = PET_MS - ktime_ms_delta(ktime_get(), last_pet);
		feed = ready && wanted && owned && !fatal && !sleeping &&
		       !shutting_down && !READ_ONCE(panicking);
		if (feed && remaining > 0) {
			delay = max_t(long, 1, msecs_to_jiffies(remaining));
			feed = false;
		}
		mutex_unlock(&state_lock);
		if (arm) {
			if (mutex_trylock(&transition_lock)) {
				/* Manual/PM may have changed intent while unlocked. */
				mutex_lock(&state_lock);
				arm = wanted && !owned && !fatal && !sleeping &&
				      !shutting_down && !READ_ONCE(panicking);
				mutex_unlock(&state_lock);
				if (arm)
					arm_once();
				mutex_unlock(&transition_lock);
			}
			delay = msecs_to_jiffies(RETRY_MS);
		} else if (feed) {
			ret = run_round(OP_FEED);
			if (ret) {
				delay = msecs_to_jiffies(RETRY_MS);
			} else {
				mutex_lock(&state_lock);
				remaining = PET_MS - ktime_ms_delta(ktime_get(), last_pet);
				mutex_unlock(&state_lock);
				delay = remaining > 0 ? max_t(long, 1, msecs_to_jiffies(remaining)) : 1;
			}
		}
		wait_event_interruptible_timeout(changed,
			kthread_should_stop() || atomic_read(&change_seq) != seq,
			delay);
	}
	return 0;
}

/* Existing flip device PM notifier at priority 1 inhibits and leaves first.
 * No bark IRQ or proven sleep-freeze semantics: disarm checked before
 * system sleep; rearm via an all-core round after resume.
 */
static int watch_pm_event(struct notifier_block *nb, unsigned long event,
			  void *unused)
{
	int ret = 0;

	mutex_lock(&transition_lock);
	mutex_lock(&state_lock);
	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		if (client != CLIENT_NONE) {
			ret = -EBUSY;
			break;
		}
		sleeping = true;
		ret = disable_locked();
		if (ret)
			sleeping = false;
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		sleeping = false;
		break;
	}
	mutex_unlock(&state_lock);
	mutex_unlock(&transition_lock);
	wake_feeder();
	return ret ? NOTIFY_BAD : NOTIFY_OK;
}

static int watch_reboot(struct notifier_block *nb, unsigned long event,
			void *unused)
{
	mutex_lock(&transition_lock);
	mutex_lock(&state_lock);
	shutting_down = true;
	healthy = false;
	/* Device shutdown callbacks run later. Never disarm with an active
	 * or unresolved lease; the flip's confirmed leave may disarm then.
	 */
	if (client == CLIENT_NONE)
		disable_locked();
	mutex_unlock(&state_lock);
	mutex_unlock(&transition_lock);
	wake_feeder();
	return NOTIFY_DONE;
}

static int watch_panic(struct notifier_block *nb, unsigned long event,
		       void *unused)
{
	/* No locks, no sleepable I2C, no new SMC in atomic panic context.
	 * Stop future pets; an already in-flight call may finish.
	 */
	WRITE_ONCE(panicking, true);
	return NOTIFY_DONE;
}

static struct notifier_block pm_nb = { .notifier_call = watch_pm_event };
static struct notifier_block reboot_nb = { .notifier_call = watch_reboot };
static struct notifier_block panic_nb = {
	.notifier_call = watch_panic, .priority = INT_MAX - 1,
};

static ssize_t enabled_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	ssize_t ret;

	mutex_lock(&state_lock);
	ret = sysfs_emit(buf, "%s\n", owned ?
			 (healthy && !fatal ? "1" : "unknown") :
			 (unowned_unclear ? "unknown" : "0"));
	mutex_unlock(&state_lock);
	return ret;
}

static ssize_t enabled_store(struct kobject *k, struct kobj_attribute *a,
			     const char *buf, size_t count)
{
	struct oneli_wdt_reply r = {};
	bool on, arm = false;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	mutex_lock(&transition_lock);
	mutex_lock(&state_lock);
	if (!ready || client != CLIENT_NONE || sleeping || shutting_down ||
	    READ_ONCE(panicking)) {
		ret = -EBUSY;
	} else if (!on) {
		wanted = false;
		if (owned) {
			ret = disable_locked();
		} else {
			ret = wdt_call(WDT_STATUS, 0, 0, 0, &r);
			unowned_unclear = ret != 0;
		}
	} else if (owned) {
		ret = recent_locked() ? 0 : -EBUSY;
	} else {
		fatal = false;
		wanted = true;
		arm = true;
	}
	mutex_unlock(&state_lock);
	if (arm)
		ret = arm_once();
	mutex_unlock(&transition_lock);
	wake_feeder();
	return ret ? ret : (ssize_t)count;
}
static struct kobj_attribute enabled_attr = __ATTR_RW(enabled);

static ssize_t since_pet_ms_show(struct kobject *k, struct kobj_attribute *a,
				 char *buf)
{
	struct oneli_wdt_reply r = {};
	int ret;

	mutex_lock(&state_lock);
	ret = owned ? wdt_call(WDT_STATUS, 0, 0, 1, &r) : -ENODEV;
	mutex_unlock(&state_lock);
	return ret ? ret : sysfs_emit(buf, "%u\n", r.a2);
}
static struct kobj_attribute since_pet_ms_attr = __ATTR_RO(since_pet_ms);

static struct attribute *watch_attrs[] = {
	&enabled_attr.attr,
	&since_pet_ms_attr.attr,
	NULL,
};
static const struct attribute_group watch_group = { .attrs = watch_attrs };

static int __init oneli_watchdog_init(void)
{
	int cpu, ret;

	if (!of_machine_is_compatible("motorola,oneli"))
		return 0;
	for_each_possible_cpu(cpu) {
		struct oneli_cpu_ack *a = per_cpu_ptr(&acks, cpu);

		INIT_CSD(&a->csd, ack_cpu, a);
	}
	ret = register_pm_notifier(&pm_nb);
	if (ret)
		goto fail;
	ret = register_reboot_notifier(&reboot_nb);
	if (ret)
		goto unreg_pm;
	ret = atomic_notifier_chain_register(&panic_notifier_list, &panic_nb);
	if (ret)
		goto unreg_reboot;
	watch_kobj = kobject_create_and_add("oneli_watchdog", kernel_kobj);
	if (!watch_kobj) {
		ret = -ENOMEM;
		goto unreg_panic;
	}
	ret = sysfs_create_group(watch_kobj, &watch_group);
	if (ret)
		goto put_kobj;
	feeder = kthread_create(feeder_thread, NULL, "oneli-wdt");
	if (IS_ERR(feeder)) {
		ret = PTR_ERR(feeder);
		goto remove_file;
	}
	/* Deliberately low FIFO priority; waiter sleeps, no spin on a dead CPU. */
	sched_set_fifo_low(feeder);
	if (READ_ONCE(feeder->policy) != SCHED_FIFO) {
		kthread_stop(feeder);
		ret = -EIO;
		goto remove_file;
	}
	mutex_lock(&state_lock);
	ready = wanted = true;
	mutex_unlock(&state_lock);
	wake_up_process(feeder);
	return 0;
remove_file:
	sysfs_remove_group(watch_kobj, &watch_group);
put_kobj:
	kobject_put(watch_kobj);
unreg_panic:
	atomic_notifier_chain_unregister(&panic_notifier_list, &panic_nb);
unreg_reboot:
	unregister_reboot_notifier(&reboot_nb);
unreg_pm:
	unregister_pm_notifier(&pm_nb);
fail:
	pr_err("oneli-wdt: initialization failed (%d), no watchdog or flip charging\n", ret);
	return 0;
}
late_initcall(oneli_watchdog_init);
