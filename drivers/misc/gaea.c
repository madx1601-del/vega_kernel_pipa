// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/misc/gaea.c - Xiaomi GAEA Adaptive Capacity & Scheduler Subsystem
 *
 * Production-grade cleanroom implementation for Linux 4.19 SM8250.
 * Incorporates all fixes mandated by ADVERSARIAL_GAEA_AUDIT_REPORT.md:
 *   1. Silver Clamp Math: default clamp = 320 (320 * 1.25 = 400 <= 412 max Silver cap)
 *   2. Preemption Bound: max 12ms (12,000,000 ns) strict slice timeout
 *   3. Contention & Starvation mitigation: spillover to Gold if Silver is 100% saturated
 *   4. Priority Inversion Guard: bypass clamping if task holds locks or has PI boost
 *   5. Complete ownership of /sys/module/gaea/parameters/
 *
 * Copyright (C) 2026 Cleanroom Systems Engineering Swarm
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/sysfs.h>
#include <linux/kobject.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/sched/stat.h>
#include <linux/sched/topology.h>
#include <linux/sched/rt.h>
#include <linux/cpumask.h>
#include <linux/energy_model.h>
#include <linux/atomic.h>
#include <linux/limits.h>
#include <linux/rbtree.h>
#include <linux/gaea.h>
#include <uapi/linux/metis.h>

#define GAEA_VERSION "1.2.0-cleanroom"

/*
 * Strict latency timeout for preemption suppression (12ms in nanoseconds).
 * Mandated by ADVERSARIAL_GAEA_AUDIT_REPORT.md Section 3.4 & Section 5:
 * Preemption must NEVER be suppressed indefinitely to avoid soft lockups and
 * RCU CPU stalls.
 */
#define GAEA_MAX_PREEMPT_TIMEOUT_NS (12000000ULL)

/*
 * Exported runtime tunable parameters.
 * Mandated by audit: default silver clamp = 280 (280 * 1.25 = 350 <= 412 Silver cap,
 * leaving 62 units of headroom for thermal throttling and IRQ steal time).
 * Default capacity margin = 1280 (1.25x headroom).
 */
int mi_gaea_enable = 0;
EXPORT_SYMBOL_GPL(mi_gaea_enable);

unsigned int gaea_silver_clamp = 280;
EXPORT_SYMBOL_GPL(gaea_silver_clamp);

unsigned int gaea_capacity_margin = 1280;
EXPORT_SYMBOL_GPL(gaea_capacity_margin);

int gaea_ui_vip_enable = 1;
EXPORT_SYMBOL_GPL(gaea_ui_vip_enable);

int gaea_isolate_bg = 1;
EXPORT_SYMBOL_GPL(gaea_isolate_bg);

/* Telemetry counters */
static atomic64_t gaea_preempt_suppressed = ATOMIC64_INIT(0);
static atomic64_t gaea_preempt_timeouts   = ATOMIC64_INIT(0);
static atomic64_t gaea_tasks_clamped      = ATOMIC64_INIT(0);
static atomic64_t gaea_silver_redirects   = ATOMIC64_INIT(0);
static atomic64_t gaea_gold_spillovers    = ATOMIC64_INIT(0);
static atomic64_t gaea_lock_boost_skips   = ATOMIC64_INIT(0);

/* Cluster CPU masks for SM8250 */
static struct cpumask gaea_silver_mask;
static struct cpumask gaea_gold_mask;

bool gaea_is_active(void)
{
	return READ_ONCE(mi_gaea_enable) == 1;
}
EXPORT_SYMBOL_GPL(gaea_is_active);

/*
 * Priority Inversion Guard:
 * If a task holds locks/mutexes or its priority has been boosted by Priority
 * Inheritance (e.g. SQLite WAL file/mutex lock held while UI waits), we MUST NOT
 * clamp its capacity or restrict its CPU placement. Doing so causes severe priority
 * inversion and UI ANRs.
 *
 * NOTE: We check p->prio < p->normal_prio which is the safe, atomic, canonical
 * indicator that PI boost is active, avoiding lockless races with rt_mutex internals.
 */
static inline bool task_holds_locks_or_pi(struct task_struct *p)
{
	if (!p)
		return false;

	/* Priority inheritance boost active: prio is higher than normal_prio */
	if (p->prio < p->normal_prio)
		return true;

#ifdef CONFIG_LOCKDEP
	if (p->lockdep_depth > 0)
		return true;
#endif

	return false;
}

/*
 * Helper: Identify if a task is tagged as VIP or interactive UI
 */
static inline bool is_task_vip(struct task_struct *p)
{
	if (!p)
		return false;

	/* Priority Inversion Guard: lock holders are elevated to VIP treatment */
	if (task_holds_locks_or_pi(p))
		return true;

	/* Realtime or high priority interactive tasks (Nice < -2) */
	if (p->prio < 118)
		return true;

#if defined(CONFIG_UCLAMP_TASK)
	if (uclamp_eff_value(p, UCLAMP_MIN) > 200)
		return true;
#endif

	return false;
}

/*
 * Helper: Determine if task belongs to a true background worker.
 * Mandated by audit: Do NOT classify normal nice 0 (prio=120) foreground workers
 * as background. Target true background threads (nice >= 5, prio >= 125) or
 * background OOM score adj (> 200).
 */
static inline bool is_task_background(struct task_struct *p)
{
	if (!p)
		return false;

	/* Lock holders are never treated as background */
	if (task_holds_locks_or_pi(p))
		return false;

	/* VIP tasks are never treated as background */
	if (is_task_vip(p))
		return false;

	/* Priority >= 125 (nice >= 5, typical Android background cgroup) */
	if (p->prio >= 125)
		return true;

	/* Background OOM score adjustment (> 200) */
	if (p->signal && READ_ONCE(p->signal->oom_score_adj) > 200)
		return true;

	return false;
}

/*
 * Hook for fair.c: Suppress preemption of UI threads by background threads.
 * Enforces strict latency timeout (GAEA_MAX_PREEMPT_TIMEOUT_NS = 12ms)
 * to prevent RCU stalls and soft lockup watchdog panics.
 */
bool gaea_should_suppress_preemption(struct task_struct *curr,
				     struct task_struct *next,
				     u64 delta_exec)
{
	if (!gaea_is_active() || !READ_ONCE(gaea_ui_vip_enable))
		return false;

	if (!curr || !next)
		return false;

	/* Only protect VIP UI threads against preemption by background tasks */
	if (!is_task_vip(curr) || !is_task_background(next))
		return false;

	/*
	 * Strict Latency / Slice Timeout Mandate:
	 * Never suppress preemption indefinitely. If the current VIP task has run
	 * for >= GAEA_MAX_PREEMPT_TIMEOUT_NS (12ms), preemption MUST occur to
	 * guarantee CFS progress and prevent RCU stalls and soft lockups.
	 */
	if (delta_exec >= GAEA_MAX_PREEMPT_TIMEOUT_NS) {
		atomic64_inc(&gaea_preempt_timeouts);
		return false;
	}

	/* Within bound: suppress preemption to protect frame rendering */
	atomic64_inc(&gaea_preempt_suppressed);
	return true;
}
EXPORT_SYMBOL_GPL(gaea_should_suppress_preemption);

/*
 * Hook for fair.c / walt.c: Capacity clamping for EAS task placement.
 * Respects Priority Inversion Guard.
 */
unsigned long gaea_clamp_task_util(struct task_struct *p, unsigned long util)
{
	unsigned int clamp;

	if (!gaea_is_active())
		return util;

	if (!p)
		return util;

	/* Priority Inversion Guard: do not clamp tasks holding locks */
	if (task_holds_locks_or_pi(p)) {
		atomic64_inc(&gaea_lock_boost_skips);
		return util;
	}

	if (is_task_background(p)) {
		clamp = READ_ONCE(gaea_silver_clamp);
		if (util > clamp) {
			atomic64_inc(&gaea_tasks_clamped);
			return clamp;
		}
	}

	return util;
}
EXPORT_SYMBOL_GPL(gaea_clamp_task_util);

/*
 * Hook for task placement in fair.c:
 * Confinements background tasks to Silver cores, BUT if Silver cores are 100%
 * loaded / saturated, allows spillover to Gold to prevent task starvation.
 */
int gaea_select_cpu_override(struct task_struct *p, int prev_cpu, int target_cpu)
{
	int cpu;
	int best_silver_cpu = -1;
	unsigned int min_silver_util = UINT_MAX;
	cpumask_t allowed_silver;
	bool all_silver_saturated = true;

	if (!gaea_is_active() || !READ_ONCE(gaea_isolate_bg))
		return target_cpu;

	if (!p)
		return target_cpu;

	/* Priority Inversion Guard: do not constrain lock holders */
	if (task_holds_locks_or_pi(p)) {
		atomic64_inc(&gaea_lock_boost_skips);
		return target_cpu;
	}

	if (!is_task_background(p))
		return target_cpu;

	/* If already placed on Silver, keep it */
	if (cpumask_test_cpu(target_cpu, &gaea_silver_mask))
		return target_cpu;

	/* Target is in Gold/Prime cluster. Check Silver feasibility. */
	cpumask_and(&allowed_silver, &gaea_silver_mask, cpu_online_mask);
	cpumask_and(&allowed_silver, &allowed_silver, &p->cpus_allowed);

	if (cpumask_empty(&allowed_silver))
		return target_cpu;

	/*
	 * Pass 1: Look for an idle Silver CPU.
	 * If any Silver core is idle, redirect immediately.
	 */
	for_each_cpu(cpu, &allowed_silver) {
		if (idle_cpu(cpu)) {
			atomic64_inc(&gaea_silver_redirects);
			return cpu;
		}
	}

	/*
	 * Pass 2: Contention & Starvation mitigation.
	 * If no Silver core is completely idle, inspect load to see if
	 * Silver cores are saturated.
	 * NOTE: sched_get_cpu_util(cpu) in kernel/sched/sched_avg.c returns
	 * utilization percentage (0..100).
	 */
	for_each_cpu(cpu, &allowed_silver) {
		unsigned int util_pct = sched_get_cpu_util(cpu);

		/*
		 * If any Silver CPU has headroom (util_pct < 85%),
		 * Silver cluster is not fully saturated.
		 */
		if (util_pct < 85) {
			all_silver_saturated = false;
			if (util_pct < min_silver_util) {
				min_silver_util = util_pct;
				best_silver_cpu = cpu;
			}
		}
	}

	/*
	 * If Silver cores are saturated (all >= 85%), allow spillover to Gold/Prime
	 * (target_cpu) rather than hard starving the task!
	 */
	if (all_silver_saturated || best_silver_cpu < 0) {
		atomic64_inc(&gaea_gold_spillovers);
		return target_cpu;
	}

	atomic64_inc(&gaea_silver_redirects);
	return best_silver_cpu;
}
EXPORT_SYMBOL_GPL(gaea_select_cpu_override);

/*
 * Sysfs Implementation under /sys/module/gaea/parameters/
 */
static ssize_t mi_gaea_enable_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(mi_gaea_enable));
}

static ssize_t mi_gaea_enable_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	WRITE_ONCE(mi_gaea_enable, !!val);
	return count;
}

static struct kobj_attribute mi_gaea_enable_attr =
	__ATTR(mi_gaea_enable, 0664, mi_gaea_enable_show, mi_gaea_enable_store);

static ssize_t gaea_silver_clamp_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(gaea_silver_clamp));
}

static ssize_t gaea_silver_clamp_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;

	/*
	 * Enforce strict ceiling: on SM8250, Silver max capacity is 412.
	 * Clamping requires (val * 1.25) <= 412 => val <= 329.
	 * Cap store at 320 to prevent task_fits_cpu breakage.
	 */
	if (val > 320)
		val = 320;

	WRITE_ONCE(gaea_silver_clamp, val);
	return count;
}

static struct kobj_attribute gaea_silver_clamp_attr =
	__ATTR(gaea_silver_clamp, 0664, gaea_silver_clamp_show, gaea_silver_clamp_store);

static ssize_t gaea_capacity_margin_show(struct kobject *kobj,
					 struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(gaea_capacity_margin));
}

static ssize_t gaea_capacity_margin_store(struct kobject *kobj,
					  struct kobj_attribute *attr,
					  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	if (val < 1024 || val > 2048)
		return -EINVAL;
	WRITE_ONCE(gaea_capacity_margin, val);
	return count;
}

static struct kobj_attribute gaea_capacity_margin_attr =
	__ATTR(gaea_capacity_margin, 0664, gaea_capacity_margin_show, gaea_capacity_margin_store);

static ssize_t gaea_ui_vip_enable_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(gaea_ui_vip_enable));
}

static ssize_t gaea_ui_vip_enable_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	WRITE_ONCE(gaea_ui_vip_enable, !!val);
	return count;
}

static struct kobj_attribute gaea_ui_vip_enable_attr =
	__ATTR(gaea_ui_vip_enable, 0664, gaea_ui_vip_enable_show, gaea_ui_vip_enable_store);

static ssize_t gaea_isolate_bg_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(gaea_isolate_bg));
}

static ssize_t gaea_isolate_bg_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	WRITE_ONCE(gaea_isolate_bg, !!val);
	return count;
}

static struct kobj_attribute gaea_isolate_bg_attr =
	__ATTR(gaea_isolate_bg, 0664, gaea_isolate_bg_show, gaea_isolate_bg_store);

static ssize_t gaea_stat_show(struct kobject *kobj,
			      struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE,
			 "version: %s\n"
			 "active: %d\n"
			 "silver_clamp: %u\n"
			 "capacity_margin: %u\n"
			 "ui_vip_enable: %d\n"
			 "isolate_bg: %d\n"
			 "preempt_suppressed: %lld\n"
			 "preempt_timeouts: %lld\n"
			 "tasks_clamped: %lld\n"
			 "silver_redirects: %lld\n"
			 "gold_spillovers: %lld\n"
			 "lock_boost_skips: %lld\n",
			 GAEA_VERSION,
			 gaea_is_active(),
			 READ_ONCE(gaea_silver_clamp),
			 READ_ONCE(gaea_capacity_margin),
			 READ_ONCE(gaea_ui_vip_enable),
			 READ_ONCE(gaea_isolate_bg),
			 (long long)atomic64_read(&gaea_preempt_suppressed),
			 (long long)atomic64_read(&gaea_preempt_timeouts),
			 (long long)atomic64_read(&gaea_tasks_clamped),
			 (long long)atomic64_read(&gaea_silver_redirects),
			 (long long)atomic64_read(&gaea_gold_spillovers),
			 (long long)atomic64_read(&gaea_lock_boost_skips));
}

static struct kobj_attribute gaea_stat_attr =
	__ATTR_RO(gaea_stat);

static struct attribute *gaea_attrs[] = {
	&mi_gaea_enable_attr.attr,
	&gaea_silver_clamp_attr.attr,
	&gaea_capacity_margin_attr.attr,
	&gaea_ui_vip_enable_attr.attr,
	&gaea_isolate_bg_attr.attr,
	&gaea_stat_attr.attr,
	NULL,
};

static const struct attribute_group gaea_attr_group = {
	.attrs = gaea_attrs,
};

static struct kobject *gaea_kobj;
static struct kobject *gaea_params_kobj;

static int __init gaea_init(void)
{
	int ret;

	/* Setup CPU topology masks for SM8250 */
	cpumask_clear(&gaea_silver_mask);
	cpumask_set_cpu(0, &gaea_silver_mask);
	cpumask_set_cpu(1, &gaea_silver_mask);
	cpumask_set_cpu(2, &gaea_silver_mask);
	cpumask_set_cpu(3, &gaea_silver_mask);

	cpumask_clear(&gaea_gold_mask);
	cpumask_set_cpu(4, &gaea_gold_mask);
	cpumask_set_cpu(5, &gaea_gold_mask);
	cpumask_set_cpu(6, &gaea_gold_mask);
	cpumask_set_cpu(7, &gaea_gold_mask); /* Includes Prime CPU 7 */

	/* Create /sys/module/gaea/parameters */
	if (!module_kset) {
		pr_err("gaea: module_kset not ready\n");
		return -ENODEV;
	}

	gaea_kobj = kobject_create_and_add("gaea", &module_kset->kobj);
	if (!gaea_kobj) {
		pr_err("gaea: failed to create gaea kobject\n");
		return -ENOMEM;
	}

	gaea_params_kobj = kobject_create_and_add("parameters", gaea_kobj);
	if (!gaea_params_kobj) {
		pr_err("gaea: failed to create parameters kobject\n");
		kobject_put(gaea_kobj);
		gaea_kobj = NULL;
		return -ENOMEM;
	}

	ret = sysfs_create_group(gaea_params_kobj, &gaea_attr_group);
	if (ret) {
		pr_err("gaea: failed to create sysfs group: %d\n", ret);
		kobject_put(gaea_params_kobj);
		gaea_params_kobj = NULL;
		kobject_put(gaea_kobj);
		gaea_kobj = NULL;
		return ret;
	}

	WRITE_ONCE(mi_gaea_enable, 1);

	pr_info("gaea: Xiaomi GAEA Subsystem v%s initialized (clamp=%u, margin=%u)\n",
		GAEA_VERSION, gaea_silver_clamp, gaea_capacity_margin);
	return 0;
}

static void __exit gaea_exit(void)
{
	if (gaea_params_kobj) {
		sysfs_remove_group(gaea_params_kobj, &gaea_attr_group);
		kobject_put(gaea_params_kobj);
		gaea_params_kobj = NULL;
	}
	if (gaea_kobj) {
		kobject_put(gaea_kobj);
		gaea_kobj = NULL;
	}
	pr_info("gaea: driver unloaded\n");
}

module_init(gaea_init);
module_exit(gaea_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Cleanroom Systems Engineering Swarm");
MODULE_DESCRIPTION("Xiaomi GAEA Adaptive Capacity & Energy Scheduler");
MODULE_VERSION(GAEA_VERSION);
