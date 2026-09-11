// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cleanroom Linux 4.19 Kernel Driver for /dev/metis
 * Target Platform: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 *
 * Implements the userspace-to-kernel ABI compatibility layer for:
 *   - /dev/metis character miscdevice (0660 system:system)
 *   - Task priority and utilization clamping (uclamp.min)
 *   - CPU cluster frequency-floor boosting (Gold: 2.42 GHz, Prime: 2.84 GHz)
 *   - Latency group management (MIGROUP)
 *   - SurfaceFlinger / Frame boost tokens
 *   - Sysfs diagnostic interface and module parameters
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <uapi/linux/sched/types.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/cpufreq.h>
#include <linux/energy_model.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/atomic.h>
#include <linux/kref.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/rcupdate.h>
#include <linux/sysfs.h>
#include <linux/cred.h>

#include <uapi/linux/metis.h>

#define DRIVER_NAME "metis"
#define DRIVER_VERSION "1.0.0-sm8250-pipa"

#define AID_ROOT   0
#define AID_SYSTEM 1000

#define MAX_BOOST_DURATION_MS 10000
#define METIS_MAX_LATENCY_GROUPS 128

/* Frequency floor targets in kHz */
#define METIS_FREQ_GOLD_FLOOR_KHZ  2420000U /* 2.42 GHz */
#define METIS_FREQ_PRIME_FLOOR_KHZ 2840000U /* 2.84 GHz */

/* Diagnostic event counters and active task tracking */
static atomic_t metis_task_boost_events = ATOMIC_INIT(0);
static atomic_t metis_cluster_boost_events = ATOMIC_INIT(0);
static atomic_t metis_frame_boost_events = ATOMIC_INIT(0);
static atomic_t metis_migroup_events = ATOMIC_INIT(0);
static atomic_t metis_vsync_touch_events = ATOMIC_INIT(0);
static atomic_t metis_sf_tokens = ATOMIC_INIT(0);
static atomic_t metis_ui_tokens = ATOMIC_INIT(0);
static atomic_t metis_active_boosted_tasks = ATOMIC_INIT(0);

static int metis_current_fps = 60;
static DEFINE_SPINLOCK(metis_fps_lock);

/* Dedicated topology CPU masks for SM8250 (pipa) */
static cpumask_t metis_silver_mask;
static cpumask_t metis_gold_mask;
static cpumask_t metis_prime_mask;
static bool metis_silver_mask_initialised;

/*
 * Cluster boost configuration and state tracking
 */
struct metis_cluster_state {
	atomic_t refcount;
	unsigned int boost_floor_khz;
	const struct cpumask *mask;
	const char *name;
};

static struct metis_cluster_state metis_clusters[METIS_CLUSTER_MAX] = {
	[METIS_CLUSTER_SILVER] = {
		.refcount = ATOMIC_INIT(0),
		.boost_floor_khz = 0, /* baseline behavior */
		.mask = &metis_silver_mask,
		.name = "silver",
	},
	[METIS_CLUSTER_GOLD] = {
		.refcount = ATOMIC_INIT(0),
		.boost_floor_khz = METIS_FREQ_GOLD_FLOOR_KHZ,
		.mask = &metis_gold_mask,
		.name = "gold",
	},
	[METIS_CLUSTER_PRIME] = {
		.refcount = ATOMIC_INIT(0),
		.boost_floor_khz = METIS_FREQ_PRIME_FLOOR_KHZ,
		.mask = &metis_prime_mask,
		.name = "prime",
	},
};

static bool metis_link_registered;

/*
 * Permission verification
 */
static bool metis_is_authorized(void)
{
	kuid_t uid = current_euid();

	if (uid_eq(uid, GLOBAL_ROOT_UID) ||
	    uid_eq(uid, KUIDT_INIT(AID_SYSTEM)) ||
	    capable(CAP_SYS_NICE))
		return true;

	return false;
}

static bool metis_task_authorized(struct task_struct *task)
{
	kuid_t uid = current_euid();

	if (metis_is_authorized())
		return true;

	/*
	 * Allow unprivileged processes (e.g. com.miui.home, untrusted_app)
	 * to boost threads within their own thread group or matching UID.
	 */
	if (task && (same_thread_group(task, current) ||
		     uid_eq(task_uid(task), uid)))
		return true;

	return false;
}

/*
 * Set task CPU affinity using kernel-native set_cpus_allowed_ptr().
 * Resolves task_struct by TID with proper RCU locking and reference counting.
 */
static int metis_set_task_affinity(pid_t tid, const struct cpumask *mask)
{
	struct task_struct *task;
	int ret;

	if (tid < 0 || !mask)
		return -EINVAL;

	if (tid == 0) {
		task = current;
		get_task_struct(task);
	} else {
		rcu_read_lock();
		task = find_task_by_vpid(tid);
		if (!task) {
			rcu_read_unlock();
			return -ESRCH;
		}
		get_task_struct(task);
		rcu_read_unlock();
	}

	if (!metis_task_authorized(task)) {
		put_task_struct(task);
		return -EPERM;
	}

	if (task->flags & PF_EXITING) {
		put_task_struct(task);
		return -ESRCH;
	}

	ret = set_cpus_allowed_ptr(task, mask);
	put_task_struct(task);
	return ret;
}

static int metis_task_boost(pid_t tid, int duration_ms);

/*
 * String TID list parsing helper for sysfs interfaces
 * Handles formats: "tid1[:tid2:...][-duration]"
 */
static int metis_parse_and_boost_tids(const char *buf, size_t count,
				      int default_duration_ms, bool is_unboost)
{
	char *str, *p, *token, *hyphen;
	int duration_ms = default_duration_ms;
	int tid;

	if (!buf || count == 0)
		return -EINVAL;

	str = kstrndup(buf, count, GFP_KERNEL);
	if (!str)
		return -ENOMEM;

	p = strstrip(str);

	/* Check for optional trailing duration "-<ms>" */
	hyphen = strrchr(p, '-');
	if (hyphen && hyphen != p) {
		int dur;

		if (kstrtoint(hyphen + 1, 10, &dur) == 0 && dur >= 0) {
			duration_ms = dur;
			*hyphen = '\0';
		}
	}

	while ((token = strsep(&p, ":, \t\n")) != NULL) {
		if (!*token)
			continue;
		if (kstrtoint(token, 10, &tid))
			continue;

		if (is_unboost)
			metis_task_boost(tid, 0);
		else
			metis_task_boost(tid, duration_ms);
	}

	kfree(str);
	return 0;
}

/*
 * Module parameters exposing /sys/module/metis/parameters/
 * All nodes are registered with mode 0664 (rw-rw-r--)
 */
static int is_break_enable = 1;
module_param_named(is_break_enable, is_break_enable, int, 0664);
MODULE_PARM_DESC(is_break_enable, "Control break enable state for metis");

/* mi_viptask parameter */
static int metis_param_viptask_set(const char *val, const struct kernel_param *kp)
{
	return metis_parse_and_boost_tids(val, strlen(val), 2000, false);
}

static int metis_param_viptask_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static const struct kernel_param_ops metis_param_viptask_ops = {
	.set = metis_param_viptask_set,
	.get = metis_param_viptask_get,
};
module_param_cb(mi_viptask, &metis_param_viptask_ops, NULL, 0664);
MODULE_PARM_DESC(mi_viptask, "Manage VIP tasks via tid[:tid...][-duration]");

/* Priority scheduling policy parameters */
static int metis_param_add_sched_priority_set(const char *val, const struct kernel_param *kp)
{
	return metis_parse_and_boost_tids(val, strlen(val), 2000, false);
}

static int metis_param_del_sched_priority_set(const char *val, const struct kernel_param *kp)
{
	return metis_parse_and_boost_tids(val, strlen(val), 0, true);
}

static int metis_param_sched_priority_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static const struct kernel_param_ops metis_param_add_priority_ops = {
	.set = metis_param_add_sched_priority_set,
	.get = metis_param_sched_priority_get,
};
module_param_cb(add_mi_viptask_sched_priority, &metis_param_add_priority_ops, NULL, 0664);
MODULE_PARM_DESC(add_mi_viptask_sched_priority, "Add VIP tasks for priority scheduling");

static const struct kernel_param_ops metis_param_del_priority_ops = {
	.set = metis_param_del_sched_priority_set,
	.get = metis_param_sched_priority_get,
};
module_param_cb(del_mi_viptask_sched_priority, &metis_param_del_priority_ops, NULL, 0664);
MODULE_PARM_DESC(del_mi_viptask_sched_priority, "Delete VIP tasks from priority scheduling");

/* Enqueue boost frequency policy parameters */
static int metis_param_add_enqueue_boost_set(const char *val, const struct kernel_param *kp)
{
	return metis_parse_and_boost_tids(val, strlen(val), 2000, false);
}

static int metis_param_del_enqueue_boost_set(const char *val, const struct kernel_param *kp)
{
	return metis_parse_and_boost_tids(val, strlen(val), 0, true);
}

static int metis_param_enqueue_boost_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static const struct kernel_param_ops metis_param_add_enqueue_ops = {
	.set = metis_param_add_enqueue_boost_set,
	.get = metis_param_enqueue_boost_get,
};
module_param_cb(add_mi_viptask_enqueue_boost, &metis_param_add_enqueue_ops, NULL, 0664);
MODULE_PARM_DESC(add_mi_viptask_enqueue_boost, "Add VIP tasks for enqueue frequency boost");

static const struct kernel_param_ops metis_param_del_enqueue_ops = {
	.set = metis_param_del_enqueue_boost_set,
	.get = metis_param_enqueue_boost_get,
};
module_param_cb(del_mi_viptask_enqueue_boost, &metis_param_del_enqueue_ops, NULL, 0664);
MODULE_PARM_DESC(del_mi_viptask_enqueue_boost, "Delete VIP tasks from enqueue frequency boost");

/* Little core policy parameters */
static int metis_param_add_lit_core_set(const char *val, const struct kernel_param *kp)
{
	char *str, *p, *token;
	int tid;
	int ret = 0;

	if (!metis_silver_mask_initialised)
		return -EAGAIN;

	if (!val)
		return -EINVAL;
	str = kstrndup(val, strlen(val), GFP_KERNEL);
	if (!str)
		return -ENOMEM;
	p = strstrip(str);
	while ((token = strsep(&p, ":, \t\n")) != NULL) {
		if (!*token)
			continue;
		if (kstrtoint(token, 10, &tid) == 0 && tid > 0) {
			int err = metis_set_task_affinity(tid, &metis_silver_mask);
			if (err && !ret)
				ret = err;
		}
	}
	kfree(str);
	return ret;
}

static int metis_param_del_lit_core_set(const char *val, const struct kernel_param *kp)
{
	char *str, *p, *token;
	int tid;
	int ret = 0;

	if (!metis_silver_mask_initialised)
		return -EAGAIN;

	if (!val)
		return -EINVAL;
	str = kstrndup(val, strlen(val), GFP_KERNEL);
	if (!str)
		return -ENOMEM;
	p = strstrip(str);
	while ((token = strsep(&p, ":, \t\n")) != NULL) {
		if (!*token)
			continue;
		if (kstrtoint(token, 10, &tid) == 0 && tid > 0) {
			int err = metis_set_task_affinity(tid, cpu_possible_mask);
			if (err && !ret)
				ret = err;
		}
	}
	kfree(str);
	return ret;
}

static int metis_param_lit_core_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "0\n");
}

static const struct kernel_param_ops metis_param_add_lit_core_ops = {
	.set = metis_param_add_lit_core_set,
	.get = metis_param_lit_core_get,
};
module_param_cb(add_mi_viptask_sched_lit_core, &metis_param_add_lit_core_ops, NULL, 0664);
MODULE_PARM_DESC(add_mi_viptask_sched_lit_core, "Bind tasks to LITTLE core cluster");

static const struct kernel_param_ops metis_param_del_lit_core_ops = {
	.set = metis_param_del_lit_core_set,
	.get = metis_param_lit_core_get,
};
module_param_cb(del_mi_viptask_sched_lit_core, &metis_param_del_lit_core_ops, NULL, 0664);
MODULE_PARM_DESC(del_mi_viptask_sched_lit_core, "Unbind tasks from LITTLE core cluster");

/* Link scheduling parameters */
static int vip_link_enable = 1;
module_param_named(vip_link_enable, vip_link_enable, int, 0664);
MODULE_PARM_DESC(vip_link_enable, "Control VIP link scheduling");

static int vip_link_async_binder = 0;
module_param_named(vip_link_async_binder, vip_link_async_binder, int, 0664);
MODULE_PARM_DESC(vip_link_async_binder, "Control VIP link async binder scheduling");

/* Driver version node for onServiceStart probe */
static int metis_param_version_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "1.0\n");
}

static const struct kernel_param_ops metis_param_version_ops = {
	.get = metis_param_version_get,
};
module_param_cb(version, &metis_param_version_ops, NULL, 0444);
MODULE_PARM_DESC(version, "Metis driver version");

/* System Server TGID and boost configuration */
static int sserver_tgid = 0;
module_param_named(sserver_tgid, sserver_tgid, int, 0664);
MODULE_PARM_DESC(sserver_tgid, "System server TGID");

static int mi_boost_duration = 2000;
module_param_named(mi_boost_duration, mi_boost_duration, int, 0664);
MODULE_PARM_DESC(mi_boost_duration, "Default task boost duration in ms");

static int metis_param_boost_task_set(const char *val, const struct kernel_param *kp)
{
	int tid;

	if (kstrtoint(val, 10, &tid))
		return -EINVAL;
	return metis_task_boost(tid, mi_boost_duration);
}

static int metis_param_boost_task_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static const struct kernel_param_ops metis_param_boost_task_ops = {
	.set = metis_param_boost_task_set,
	.get = metis_param_boost_task_get,
};
module_param_cb(boost_task, &metis_param_boost_task_ops, NULL, 0664);
MODULE_PARM_DESC(boost_task, "Trigger task boost for TID");

/* Auxiliary module parameters referenced by init scripts & services */
static int minor_window_app;
module_param_named(minor_window_app, minor_window_app, int, 0664);

static int mi_fboost_enable = 1;
module_param_named(mi_fboost_enable, mi_fboost_enable, int, 0664);

static int binder_from_pid;
module_param_named(binder_from_pid, binder_from_pid, int, 0664);

static int buffer_tx_count;
module_param_named(buffer_tx_count, buffer_tx_count, int, 0664);

static int cold_start_app_tgid;
module_param_named(cold_start_app_tgid, cold_start_app_tgid, int, 0664);

static int force_cluster_sched_enable;
module_param_named(force_cluster_sched_enable, force_cluster_sched_enable, int, 0664);

static int force_forbidden_walt_lb;
module_param_named(force_forbidden_walt_lb, force_forbidden_walt_lb, int, 0664);

static int force_viptask_select_rq;
module_param_named(force_viptask_select_rq, force_viptask_select_rq, int, 0664);

static int ip_prefer_cluster;
module_param_named(ip_prefer_cluster, ip_prefer_cluster, int, 0664);

static int metis_schlat_enable;
module_param_named(metis_schlat_enable, metis_schlat_enable, int, 0664);

static int metis_schlat_monitor;
module_param_named(metis_schlat_monitor, metis_schlat_monitor, int, 0664);

static int metis_wakeup_enable;
module_param_named(metis_wakeup_enable, metis_wakeup_enable, int, 0664);

static int metis_wakeup_task;
module_param_named(metis_wakeup_task, metis_wakeup_task, int, 0664);

static int mi_lock_blocked_pid;
module_param_named(mi_lock_blocked_pid, mi_lock_blocked_pid, int, 0664);

static int mi_viptask_balance;
module_param_named(mi_viptask_balance, mi_viptask_balance, int, 0664);

static int protect_cs;
module_param_named(protect_cs, protect_cs, int, 0664);

static int render_prefer_cluster;
module_param_named(render_prefer_cluster, render_prefer_cluster, int, 0664);

static int rt_binder_client;
module_param_named(rt_binder_client, rt_binder_client, int, 0664);

static int speed_touch_enable = 1;
module_param_named(speed_touch_enable, speed_touch_enable, int, 0664);

static int stask_prefer_cluster;
module_param_named(stask_prefer_cluster, stask_prefer_cluster, int, 0664);

static int vip_prefer_freq;
module_param_named(vip_prefer_freq, vip_prefer_freq, int, 0664);

/*
 * Cluster affinity and task rebind parameters configured by init.target.rc
 */
static char add_rebind_task_lit[64];
module_param_string(add_rebind_task_lit, add_rebind_task_lit, sizeof(add_rebind_task_lit), 0664);

static char add_rebind_task_mid[64];
module_param_string(add_rebind_task_mid, add_rebind_task_mid, sizeof(add_rebind_task_mid), 0664);

static char add_rebind_task_big[64];
module_param_string(add_rebind_task_big, add_rebind_task_big, sizeof(add_rebind_task_big), 0664);

static char del_rebind_task_lit[64];
module_param_string(del_rebind_task_lit, del_rebind_task_lit, sizeof(del_rebind_task_lit), 0664);

static char del_rebind_task_mid[64];
module_param_string(del_rebind_task_mid, del_rebind_task_mid, sizeof(del_rebind_task_mid), 0664);

static char del_rebind_task_big[64];
module_param_string(del_rebind_task_big, del_rebind_task_big, sizeof(del_rebind_task_big), 0664);

static char add_lclus_affinity_uidlist[64];
module_param_string(add_lclus_affinity_uidlist, add_lclus_affinity_uidlist, sizeof(add_lclus_affinity_uidlist), 0664);

static char del_lclus_affinity_uidlist[64];
module_param_string(del_lclus_affinity_uidlist, del_lclus_affinity_uidlist, sizeof(del_lclus_affinity_uidlist), 0664);

static char add_mclus_affinity_uidlist[64];
module_param_string(add_mclus_affinity_uidlist, add_mclus_affinity_uidlist, sizeof(add_mclus_affinity_uidlist), 0664);

static char del_mclus_affinity_uidlist[64];
module_param_string(del_mclus_affinity_uidlist, del_mclus_affinity_uidlist, sizeof(del_mclus_affinity_uidlist), 0664);

static char add_bclus_affinity_uidlist[64];
module_param_string(add_bclus_affinity_uidlist, add_bclus_affinity_uidlist, sizeof(add_bclus_affinity_uidlist), 0664);

static char del_bclus_affinity_uidlist[64];
module_param_string(del_bclus_affinity_uidlist, del_bclus_affinity_uidlist, sizeof(del_bclus_affinity_uidlist), 0664);

static char reset_clus_affinity_uidlist[64];
module_param_string(reset_clus_affinity_uidlist, reset_clus_affinity_uidlist, sizeof(reset_clus_affinity_uidlist), 0664);



/*
 * Task boost tracking structure
 */
struct metis_task_boost_entry {
	pid_t pid;
	struct task_struct *task;
	struct hrtimer timer;
	struct work_struct work;
	struct list_head node;
	struct kref kref;
	ktime_t expiry;
	bool active;
};

static LIST_HEAD(metis_task_boost_list);
static DEFINE_MUTEX(metis_task_boost_mutex);

/*
 * Latency group tracking structure (MIGROUP)
 */
struct metis_latency_group {
	int op_type;
	int uid_or_tid;
	int latency_level;
	int fps;
	int flags;
	struct list_head node;
};

static LIST_HEAD(metis_latency_groups);
static DEFINE_MUTEX(metis_migroup_mutex);

/*
 * Per-client file context
 */
struct metis_client_ctx {
	pid_t pid;
	kuid_t uid;
	atomic_t cluster_boosts[METIS_CLUSTER_MAX];
	pid_t async_binder_tid;
};

/*
 * Global async binder tracking
 */
static pid_t metis_async_binder_tid;
static DEFINE_MUTEX(metis_async_binder_mutex);


/*
 * CPUFREQ Integration: Policy Notifier Callback
 *
 * Enforces requested frequency floor for Gold (2.42 GHz) and Prime (2.84 GHz)
 * during active cluster boost via cpufreq_verify_within_limits().
 */
static int metis_cpufreq_adjust_cb(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct cpufreq_policy *policy = data;
	unsigned int target_floor = 0;
	int c;

	if (action != CPUFREQ_ADJUST)
		return NOTIFY_OK;

	for (c = 0; c < METIS_CLUSTER_MAX; c++) {
		if (atomic_read(&metis_clusters[c].refcount) > 0) {
			const struct cpumask *mask = metis_clusters[c].mask;

			if (mask &&
			    cpumask_intersects(policy->related_cpus, mask)) {
				unsigned int floor =
					metis_clusters[c].boost_floor_khz;

				if (floor > target_floor)
					target_floor = floor;
			}
		}
	}

	if (target_floor > 0) {
		/*
		 * Validate requested floor against policy hardware limits.
		 * Never exceed policy hardware ceiling (cpuinfo.max_freq).
		 */
		cpufreq_verify_within_limits(policy, target_floor,
					     policy->cpuinfo.max_freq);
	}

	return NOTIFY_OK;
}

static struct notifier_block metis_cpufreq_nb = {
	.notifier_call = metis_cpufreq_adjust_cb,
};

/* Trigger policy re-evaluation on the first online CPU in cluster */
static void metis_cluster_update_policy(int cluster_id)
{
	const struct cpumask *mask = metis_clusters[cluster_id].mask;
	int cpu;

	if (!mask)
		return;

	cpus_read_lock();
	cpu = cpumask_first_and(mask, cpu_online_mask);
	if (cpu < nr_cpu_ids)
		cpufreq_update_policy(cpu);
	cpus_read_unlock();
}

/*
 * Cluster Boost Start / End
 */
static int metis_cluster_boost_start(
	struct metis_client_ctx *ctx,
	const struct metis_cluster_boost_args *args)
{
	int cluster_id = args->cluster_id;
	int ret = 0;

	if (cluster_id < 0 || cluster_id >= METIS_CLUSTER_MAX)
		return -EINVAL;

	if (!metis_is_authorized())
		return -EPERM;

	/* If TID specified, validate task exists and bind affinity */
	if (args->tid > 0) {
		const struct cpumask *mask = metis_clusters[cluster_id].mask;

		if (mask) {
			ret = metis_set_task_affinity(args->tid, mask);
			if (ret)
				return ret;
		}
	}

	atomic_inc(&metis_cluster_boost_events);

	/* Increment global refcount and client refcount */
	if (atomic_inc_return(&metis_clusters[cluster_id].refcount) == 1) {
		/* First client enabling boost on this cluster */
		metis_cluster_update_policy(cluster_id);
	}

	if (ctx)
		atomic_inc(&ctx->cluster_boosts[cluster_id]);

	return 0;
}

static int metis_cluster_boost_end(
	struct metis_client_ctx *ctx,
	const struct metis_cluster_boost_args *args)
{
	int cluster_id = args->cluster_id;

	if (cluster_id < 0 || cluster_id >= METIS_CLUSTER_MAX)
		return -EINVAL;

	if (!metis_is_authorized())
		return -EPERM;

	/*
	 * Ownership & Reference Counting Model:
	 * Only allow a client to decrement the global cluster boost refcount
	 * if that client actually holds an active boost reference on this
	 * cluster. This prevents one client from prematurely terminating
	 * another client's boost.
	 */
	if (ctx) {
		if (atomic_dec_if_positive(
				&ctx->cluster_boosts[cluster_id]) < 0)
			return -EINVAL;
	}

	if (atomic_dec_if_positive(&metis_clusters[cluster_id].refcount) == 0) {
		/* Last client removed boost; restore baseline frequency */
		metis_cluster_update_policy(cluster_id);
	}

	/* If TID specified, restore affinity to all CPUs */
	if (args->tid > 0)
		metis_set_task_affinity(args->tid, cpu_possible_mask);

	return 0;
}

/*
 * Scheduler uclamp task boost application
 */
static int metis_apply_task_uclamp(struct task_struct *p, int boost_level)
{
#ifdef CONFIG_UCLAMP_TASK
	struct sched_attr attr;

	memset(&attr, 0, sizeof(attr));
	attr.size = sizeof(struct sched_attr);
	attr.sched_policy = -1; /* Preserve current scheduling policy */
	attr.sched_flags = SCHED_FLAG_KEEP_ALL | SCHED_FLAG_UTIL_CLAMP_MIN;

	if (boost_level > 0)
		attr.sched_util_min = SCHED_CAPACITY_SCALE; /* 1024 max */
	else
		attr.sched_util_min = -1; /* Reset clamp to default */

	return sched_setattr_nocheck(p, &attr);
#else
	return -EOPNOTSUPP;
#endif
}

static void metis_task_boost_entry_free(struct kref *kref)
{
	struct metis_task_boost_entry *entry =
		container_of(kref, struct metis_task_boost_entry, kref);

	if (entry->task)
		put_task_struct(entry->task);
	kfree(entry);
}

/*
 * Workqueue callback for expired task boost
 */
static void metis_task_unboost_work_fn(struct work_struct *work)
{
	struct metis_task_boost_entry *entry =
		container_of(work, struct metis_task_boost_entry, work);
	struct task_struct *task = NULL;

	mutex_lock(&metis_task_boost_mutex);
	if (!entry->active) {
		mutex_unlock(&metis_task_boost_mutex);
		return;
	}

	/* If boost was re-armed with a later expiry time, do not unboost */
	if (ktime_before(ktime_get(), entry->expiry)) {
		mutex_unlock(&metis_task_boost_mutex);
		return;
	}

	/* Genuinely expired */
	entry->active = false;
	list_del_init(&entry->node);
	atomic_dec(&metis_active_boosted_tasks);
	task = entry->task;
	if (task)
		get_task_struct(task);
	mutex_unlock(&metis_task_boost_mutex);

	if (task) {
		if (!(task->flags & PF_EXITING))
			metis_apply_task_uclamp(task, 0);
		put_task_struct(task);
	}

	kref_put(&entry->kref, metis_task_boost_entry_free);
}

/*
 * High-resolution timer callback (runs in softirq context, non-blocking)
 */
static enum hrtimer_restart metis_task_boost_timer_fn(struct hrtimer *timer)
{
	struct metis_task_boost_entry *entry =
		container_of(timer, struct metis_task_boost_entry, timer);

	if (READ_ONCE(entry->active) &&
	    !ktime_before(ktime_get(), entry->expiry))
		schedule_work(&entry->work);

	return HRTIMER_NORESTART;
}

/*
 * Task boost handler: METIS_IOC_TASK_BOOST and METIS_CMD_SET_DYNAMIC_VIP
 */
static int metis_task_boost(pid_t tid, int duration_ms)
{
	struct metis_task_boost_entry *entry = NULL, *pos;
	struct task_struct *task;
	int ret = 0;

	if (tid < 0)
		return -EINVAL;

	if (duration_ms < 0)
		return -EINVAL;

	if (duration_ms > MAX_BOOST_DURATION_MS)
		duration_ms = MAX_BOOST_DURATION_MS;

	if (tid == 0) {
		task = current;
		get_task_struct(task);
		tid = task->pid;
	} else {
		rcu_read_lock();
		task = find_task_by_vpid(tid);
		if (!task) {
			rcu_read_unlock();
			return -ESRCH;
		}
		get_task_struct(task);
		rcu_read_unlock();
	}

	if (!metis_task_authorized(task)) {
		put_task_struct(task);
		return -EPERM;
	}

	if (task->flags & PF_EXITING) {
		put_task_struct(task);
		return -ESRCH;
	}

	atomic_inc(&metis_task_boost_events);

	if (duration_ms == 0) {
		/* Cancel / unboost request */
		struct metis_task_boost_entry *to_free = NULL;

		mutex_lock(&metis_task_boost_mutex);
		list_for_each_entry(pos, &metis_task_boost_list, node) {
			if (pos->pid == tid) {
				entry = pos;
				break;
			}
		}

		if (entry) {
			entry->active = false;
			list_del_init(&entry->node);
			atomic_dec(&metis_active_boosted_tasks);
			kref_get(&entry->kref);
			to_free = entry;
		}
		mutex_unlock(&metis_task_boost_mutex);

		if (to_free) {
			hrtimer_cancel(&to_free->timer);
			cancel_work_sync(&to_free->work);
			metis_apply_task_uclamp(task, 0);
			kref_put(&to_free->kref, metis_task_boost_entry_free);
			kref_put(&to_free->kref, metis_task_boost_entry_free);
		} else {
			metis_apply_task_uclamp(task, 0);
		}

		put_task_struct(task);
		return 0;
	}

	/* Apply uclamp boost */
	ret = metis_apply_task_uclamp(task, 1);
	if (ret) {
		put_task_struct(task);
		return ret;
	}

	mutex_lock(&metis_task_boost_mutex);
	list_for_each_entry(pos, &metis_task_boost_list, node) {
		if (pos->pid == tid) {
			entry = pos;
			break;
		}
	}

	if (entry) {
		/* Task already tracked; re-arm timer with new duration */
		entry->expiry = ktime_add_ms(ktime_get(), duration_ms);
		entry->active = true;
		hrtimer_start(&entry->timer, ms_to_ktime(duration_ms),
			      HRTIMER_MODE_REL);
		mutex_unlock(&metis_task_boost_mutex);
		put_task_struct(task);
		return 0;
	}

	/* Allocate new tracking entry (GFP_ATOMIC on frame critical path) */
	entry = kzalloc(sizeof(*entry), GFP_ATOMIC);
	if (!entry) {
		metis_apply_task_uclamp(task, 0);
		mutex_unlock(&metis_task_boost_mutex);
		put_task_struct(task);
		return -ENOMEM;
	}

	entry->pid = tid;
	entry->task = task; /* ownership of task reference transferred */
	entry->active = true;
	entry->expiry = ktime_add_ms(ktime_get(), duration_ms);
	kref_init(&entry->kref);
	INIT_LIST_HEAD(&entry->node);
	hrtimer_init(&entry->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	entry->timer.function = metis_task_boost_timer_fn;
	INIT_WORK(&entry->work, metis_task_unboost_work_fn);

	list_add_tail(&entry->node, &metis_task_boost_list);
	atomic_inc(&metis_active_boosted_tasks);

	hrtimer_start(&entry->timer, ms_to_ktime(duration_ms),
		      HRTIMER_MODE_REL);

	mutex_unlock(&metis_task_boost_mutex);
	return 0;
}

/*
 * MIGROUP latency group management
 */
static int metis_handle_migroup(unsigned int cmd,
				const struct metis_migroup_args *args)
{
	struct metis_latency_group *grp, *tmp;
	int count = 0;
	int ret = 0;

	if (args->op_type < 0 || args->op_type >= METIS_MIGROUP_APP_MAX)
		return -EINVAL;

	if (!metis_is_authorized())
		return -EPERM;

	atomic_inc(&metis_migroup_events);

	mutex_lock(&metis_migroup_mutex);

	switch (cmd) {
	case METIS_IOC_MIGROUP_CREATE_LATENCY_GRP:
		/* If group exists for this UID/TID, update in-place */
		list_for_each_entry(grp, &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				grp->op_type = args->op_type;
				grp->latency_level = args->arg2;
				grp->flags = args->arg3;
				goto migroup_unlock;
			}
			count++;
		}
		if (count >= METIS_MAX_LATENCY_GROUPS) {
			ret = -ENOSPC;
			break;
		}
		grp = kzalloc(sizeof(*grp), GFP_ATOMIC);
		if (!grp) {
			ret = -ENOMEM;
			break;
		}
		grp->op_type = args->op_type;
		grp->uid_or_tid = args->arg1;
		grp->latency_level = args->arg2;
		grp->flags = args->arg3;
		list_add_tail(&grp->node, &metis_latency_groups);
		break;

	case METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP:
		/* Destroy group matching target UID / TID */
		list_for_each_entry_safe(grp, tmp,
					 &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				list_del(&grp->node);
				kfree(grp);
				break;
			}
		}
		break;

	case METIS_IOC_MIGROUP_CHANGE_LATENCY_GRP:
	case METIS_IOC_MIGROUP_APP_STATUS_CHANGE:
		/* Update existing group or record state transition */
		list_for_each_entry(grp, &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				grp->op_type = args->op_type;
				grp->latency_level = args->arg2;
				grp->flags = args->arg3;
				goto migroup_unlock;
			}
			count++;
		}
		if (count < METIS_MAX_LATENCY_GROUPS) {
			grp = kzalloc(sizeof(*grp), GFP_ATOMIC);
			if (grp) {
				grp->op_type = args->op_type;
				grp->uid_or_tid = args->arg1;
				grp->latency_level = args->arg2;
				grp->flags = args->arg3;
				list_add_tail(&grp->node,
					      &metis_latency_groups);
			}
		}
		break;

	case METIS_IOC_MIGROUP_FG_APP_FPS_CHANGE:
	case METIS_IOC_MIGROUP_TASK_FPS_CHANGE:
		list_for_each_entry(grp, &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				grp->fps = args->arg2;
				goto migroup_unlock;
			}
			count++;
		}
		if (count < METIS_MAX_LATENCY_GROUPS) {
			grp = kzalloc(sizeof(*grp), GFP_ATOMIC);
			if (grp) {
				grp->op_type = args->op_type;
				grp->uid_or_tid = args->arg1;
				grp->fps = args->arg2;
				grp->flags = args->arg3;
				list_add_tail(&grp->node,
					      &metis_latency_groups);
			}
		}
		break;

	default:
		ret = -EINVAL;
		break;
	}

migroup_unlock:
	mutex_unlock(&metis_migroup_mutex);
	return ret;
}

/*
 * Device File Operations
 */
static int metis_open(struct inode *inode, struct file *filp)
{
	struct metis_client_ctx *ctx;
	int i;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->pid = current->pid;
	ctx->uid = current_euid();
	ctx->async_binder_tid = 0;

	for (i = 0; i < METIS_CLUSTER_MAX; i++)
		atomic_set(&ctx->cluster_boosts[i], 0);

	filp->private_data = ctx;
	return 0;
}

static int metis_release(struct inode *inode, struct file *filp)
{
	struct metis_client_ctx *ctx = filp->private_data;
	int i;

	if (ctx) {
		/* Clean up any async binder transaction boost */
		if (ctx->async_binder_tid > 0) {
			metis_task_boost(ctx->async_binder_tid, 0);
			ctx->async_binder_tid = 0;
		}

		/* Clean up any cluster boosts left unreleased by this client */
		for (i = 0; i < METIS_CLUSTER_MAX; i++) {
			int count = atomic_read(&ctx->cluster_boosts[i]);

			while (count-- > 0) {
				struct metis_cluster_boost_args args = {
					.tid = 0,
					.cluster_id = i,
				};
				metis_cluster_boost_end(ctx, &args);
			}
		}
		kfree(ctx);
		filp->private_data = NULL;
	}

	return 0;
}

static long metis_unlocked_ioctl(struct file *filp, unsigned int cmd,
				 unsigned long arg)
{
	struct metis_client_ctx *ctx = filp->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	/*
	 * Direct integer commands (passed from Android framework)
	 */
	case METIS_CMD_GET_UI_TOKEN:
	case METIS_CMD_UI_TOKEN_ALT:
		atomic_inc(&metis_ui_tokens);
		return 0;

	case METIS_CMD_RELEASE_UI_TOKEN:
		atomic_dec_if_positive(&metis_ui_tokens);
		return 0;

	case METIS_CMD_RENDER_BOOST_4:
	case METIS_CMD_FRAME_BOOST_TOKEN:
	case METIS_IOC_FRAME_BOOST_TOKEN:
	case METIS_CMD_RENDER_BOOST_19:
		atomic_inc(&metis_frame_boost_events);
		return 0;

	case METIS_CMD_NOTIFY_ON_SCROLL:
	case METIS_CMD_NOTIFY_STOP_SCROLL:
		return 0;

	case METIS_CMD_SET_DYNAMIC_VIP: {
		struct metis_dynamic_vip_args vip;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&vip, argp, sizeof(vip)))
			return -EFAULT;
		return metis_task_boost(vip.tid, vip.duration_ms);
	}

	case METIS_CMD_RELEASE_DYNAMIC_VIP: {
		struct metis_dynamic_vip_args vip;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&vip, argp, sizeof(vip)))
			return -EFAULT;
		return metis_task_boost(vip.tid, 0);
	}

	case METIS_CMD_REQ_ASYNC_BINDER_LINK: {
		struct metis_dynamic_vip_args vip;
		int ret;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&vip, argp, sizeof(vip)))
			return -EFAULT;
		ret = metis_task_boost(vip.tid, vip.duration_ms);
		if (!ret) {
			mutex_lock(&metis_async_binder_mutex);
			metis_async_binder_tid = (vip.tid == 0) ? current->pid : vip.tid;
			mutex_unlock(&metis_async_binder_mutex);
		}
		return ret;
	}

	case METIS_CMD_RELEASE_ASYNC_BINDER_LINK: {
		pid_t ab_tid = 0;

		mutex_lock(&metis_async_binder_mutex);
		ab_tid = metis_async_binder_tid;
		metis_async_binder_tid = 0;
		mutex_unlock(&metis_async_binder_mutex);

		if (ab_tid > 0)
			return metis_task_boost(ab_tid, 0);
		return 0;
	}

	/*
	 * Confirmed _IOC encoded commands
	 */
	case METIS_IOC_TASK_BOOST: {
		struct metis_task_boost_args tb;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&tb, argp, sizeof(tb)))
			return -EFAULT;
		return metis_task_boost(tb.tid, tb.boost_duration);
	}

	case METIS_IOC_CLUSTER_BOOST_START: {
		struct metis_cluster_boost_args cb;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&cb, argp, sizeof(cb)))
			return -EFAULT;
		return metis_cluster_boost_start(ctx, &cb);
	}

	case METIS_IOC_CLUSTER_BOOST_END: {
		struct metis_cluster_boost_args cb;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&cb, argp, sizeof(cb)))
			return -EFAULT;
		return metis_cluster_boost_end(ctx, &cb);
	}

	case METIS_IOC_SF_GET_TOKEN:
		atomic_inc(&metis_sf_tokens);
		return 0;

	case METIS_IOC_SF_RELEASE_TOKEN:
		atomic_dec_if_positive(&metis_sf_tokens);
		return 0;

	case METIS_IOC_MI_FRAME_VSYNC_TOUCH:
		/*
		 * Userspace passes NULL pointer (mov w2, wzr) despite 8-byte
		 * _IOW encoding. Must tolerate arg == NULL without faulting.
		 */
		atomic_inc(&metis_vsync_touch_events);
		return 0;

	case METIS_IOC_MI_FRAME_FPS_CHANGE: {
		struct metis_frame_fps_args fps_args;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&fps_args, argp, sizeof(fps_args)))
			return -EFAULT;

		if (fps_args.fps > 0 && fps_args.fps <= 240) {
			spin_lock(&metis_fps_lock);
			metis_current_fps = fps_args.fps;
			spin_unlock(&metis_fps_lock);
		}
		return 0;
	}

	case METIS_IOC_MIGROUP_APP_STATUS_CHANGE:
	case METIS_IOC_MIGROUP_CREATE_LATENCY_GRP:
	case METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP:
	case METIS_IOC_MIGROUP_CHANGE_LATENCY_GRP:
	case METIS_IOC_MIGROUP_FG_APP_FPS_CHANGE:
	case METIS_IOC_MIGROUP_TASK_FPS_CHANGE: {
		struct metis_migroup_args mg;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&mg, argp, sizeof(mg)))
			return -EFAULT;
		return metis_handle_migroup(cmd, &mg);
	}

	default:
		pr_debug("metis: unhandled ioctl command 0x%08x\n", cmd);
		return -EINVAL;
	}
}

#ifdef CONFIG_COMPAT
static long metis_compat_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	/*
	 * Structure layouts are identical on 32-bit and 64-bit LP64 ABI.
	 * Convert 32-bit user pointer to 64-bit pointer and dispatch.
	 */
	return metis_unlocked_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations metis_fops = {
	.owner          = THIS_MODULE,
	.open           = metis_open,
	.release        = metis_release,
	.unlocked_ioctl = metis_unlocked_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = metis_compat_ioctl,
#endif
};

/*
 * Secondary Device File Operations for /dev/metis_link
 */
static long metis_link_unlocked_ioctl(struct file *filp, unsigned int cmd,
				      unsigned long arg)
{
	switch (cmd) {
	case METIS_LINK_IOCTL_SET_BOOST:
		atomic_inc(&metis_ui_tokens);
		return 0;

	case METIS_LINK_IOCTL_CLEAN_BOOST:
		atomic_dec_if_positive(&metis_ui_tokens);
		return 0;

	default:
		return -EINVAL;
	}
}

#ifdef CONFIG_COMPAT
static long metis_link_compat_ioctl(struct file *filp, unsigned int cmd,
				    unsigned long arg)
{
	return metis_link_unlocked_ioctl(filp, cmd, arg);
}
#endif

static const struct file_operations metis_link_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = metis_link_unlocked_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = metis_link_compat_ioctl,
#endif
	.llseek         = noop_llseek,
};

/*
 * Sysfs Attributes under /sys/class/misc/metis/
 */
static ssize_t version_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%s\n", DRIVER_VERSION);
}
static DEVICE_ATTR_RO(version);

static ssize_t is_break_enable_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", is_break_enable);
}

static ssize_t is_break_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	is_break_enable = !!val;
	return count;
}
static DEVICE_ATTR_RW(is_break_enable);

static ssize_t task_boost_count_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_task_boost_events));
}
static DEVICE_ATTR_RO(task_boost_count);

static ssize_t cluster_boost_count_show(
	struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_cluster_boost_events));
}
static DEVICE_ATTR_RO(cluster_boost_count);

static ssize_t frame_boost_count_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_frame_boost_events));
}
static DEVICE_ATTR_RO(frame_boost_count);

static ssize_t migroup_count_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_migroup_events));
}
static DEVICE_ATTR_RO(migroup_count);

static ssize_t active_boosted_tasks_show(
	struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}
static DEVICE_ATTR_RO(active_boosted_tasks);

static ssize_t cluster_boost_status_show(
	struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int s_ref = atomic_read(&metis_clusters[METIS_CLUSTER_SILVER].refcount);
	int g_ref = atomic_read(&metis_clusters[METIS_CLUSTER_GOLD].refcount);
	int p_ref = atomic_read(&metis_clusters[METIS_CLUSTER_PRIME].refcount);

	return scnprintf(buf, PAGE_SIZE,
			 "silver: ref=%d floor=%u kHz\n"
			 "gold:   ref=%d floor=%u kHz\n"
			 "prime:  ref=%d floor=%u kHz\n",
			 s_ref,
			 metis_clusters[METIS_CLUSTER_SILVER].boost_floor_khz,
			 g_ref,
			 metis_clusters[METIS_CLUSTER_GOLD].boost_floor_khz,
			 p_ref,
			 metis_clusters[METIS_CLUSTER_PRIME].boost_floor_khz);
}
static DEVICE_ATTR_RO(cluster_boost_status);

static ssize_t mi_viptask_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t mi_viptask_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 2000, false);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(mi_viptask);

static ssize_t add_mi_viptask_sched_priority_show(struct device *dev,
						  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t add_mi_viptask_sched_priority_store(struct device *dev,
						   struct device_attribute *attr,
						   const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 2000, false);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(add_mi_viptask_sched_priority);

static ssize_t del_mi_viptask_sched_priority_show(struct device *dev,
						  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t del_mi_viptask_sched_priority_store(struct device *dev,
						   struct device_attribute *attr,
						   const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 0, true);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(del_mi_viptask_sched_priority);

static ssize_t add_mi_viptask_enqueue_boost_show(struct device *dev,
						 struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t add_mi_viptask_enqueue_boost_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 2000, false);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(add_mi_viptask_enqueue_boost);

static ssize_t del_mi_viptask_enqueue_boost_show(struct device *dev,
						 struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t del_mi_viptask_enqueue_boost_store(struct device *dev,
						  struct device_attribute *attr,
						  const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 0, true);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(del_mi_viptask_enqueue_boost);

static ssize_t add_mi_viptask_sched_lit_core_show(struct device *dev,
						  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "0\n");
}

static ssize_t add_mi_viptask_sched_lit_core_store(struct device *dev,
						   struct device_attribute *attr,
						   const char *buf, size_t count)
{
	int ret = metis_param_add_lit_core_set(buf, NULL);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(add_mi_viptask_sched_lit_core);

static ssize_t del_mi_viptask_sched_lit_core_show(struct device *dev,
						  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "0\n");
}

static ssize_t del_mi_viptask_sched_lit_core_store(struct device *dev,
						   struct device_attribute *attr,
						   const char *buf, size_t count)
{
	int ret = metis_param_del_lit_core_set(buf, NULL);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(del_mi_viptask_sched_lit_core);

static ssize_t vip_link_enable_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", vip_link_enable);
}

static ssize_t vip_link_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	vip_link_enable = !!val;
	return count;
}
static DEVICE_ATTR_RW(vip_link_enable);

static ssize_t vip_link_async_binder_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", vip_link_async_binder);
}

static ssize_t vip_link_async_binder_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	vip_link_async_binder = !!val;
	return count;
}
static DEVICE_ATTR_RW(vip_link_async_binder);

static ssize_t sserver_tgid_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", sserver_tgid);
}

static ssize_t sserver_tgid_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	sserver_tgid = val;
	return count;
}
static DEVICE_ATTR_RW(sserver_tgid);

static ssize_t mi_boost_duration_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", mi_boost_duration);
}

static ssize_t mi_boost_duration_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	if (val > 0)
		mi_boost_duration = val;
	return count;
}
static DEVICE_ATTR_RW(mi_boost_duration);

static ssize_t boost_task_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t boost_task_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	int tid;

	if (kstrtoint(buf, 10, &tid))
		return -EINVAL;
	metis_task_boost(tid, mi_boost_duration);
	return count;
}
static DEVICE_ATTR_RW(boost_task);

/*
 * Dynamic sysfs compatibility kobjects for gaea and migt
 */
static struct kobject *gaea_kobj;
static struct kobject *gaea_params_kobj;
static struct kobject *migt_kobj;
static struct kobject *migt_params_kobj;

static int mi_gaea_enable = 1;

static ssize_t gaea_enable_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", mi_gaea_enable);
}

static ssize_t gaea_enable_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	mi_gaea_enable = !!val;
	return count;
}

static struct kobj_attribute gaea_enable_attr =
	__ATTR(mi_gaea_enable, 0664, gaea_enable_show, gaea_enable_store);

static struct attribute *gaea_attrs[] = {
	&gaea_enable_attr.attr,
	NULL,
};

static const struct attribute_group gaea_attr_group = {
	.attrs = gaea_attrs,
};

static ssize_t migt_viptask_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_active_boosted_tasks));
}

static ssize_t migt_viptask_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	int ret = metis_parse_and_boost_tids(buf, count, 2000, false);

	return ret ? ret : count;
}

static struct kobj_attribute migt_viptask_attr =
	__ATTR(mi_viptask, 0664, migt_viptask_show, migt_viptask_store);

static struct attribute *migt_attrs[] = {
	&migt_viptask_attr.attr,
	NULL,
};

static const struct attribute_group migt_attr_group = {
	.attrs = migt_attrs,
};

static struct attribute *metis_attrs[] = {
	&dev_attr_version.attr,
	&dev_attr_is_break_enable.attr,
	&dev_attr_task_boost_count.attr,
	&dev_attr_cluster_boost_count.attr,
	&dev_attr_frame_boost_count.attr,
	&dev_attr_migroup_count.attr,
	&dev_attr_active_boosted_tasks.attr,
	&dev_attr_cluster_boost_status.attr,
	&dev_attr_mi_viptask.attr,
	&dev_attr_add_mi_viptask_sched_priority.attr,
	&dev_attr_del_mi_viptask_sched_priority.attr,
	&dev_attr_add_mi_viptask_enqueue_boost.attr,
	&dev_attr_del_mi_viptask_enqueue_boost.attr,
	&dev_attr_add_mi_viptask_sched_lit_core.attr,
	&dev_attr_del_mi_viptask_sched_lit_core.attr,
	&dev_attr_vip_link_enable.attr,
	&dev_attr_vip_link_async_binder.attr,
	&dev_attr_sserver_tgid.attr,
	&dev_attr_mi_boost_duration.attr,
	&dev_attr_boost_task.attr,
	NULL,
};

static const struct attribute_group metis_attr_group = {
	.attrs = metis_attrs,
};

static const struct attribute_group *metis_attr_groups[] = {
	&metis_attr_group,
	NULL,
};

static struct miscdevice metis_misc_dev = {
	.minor  = MISC_DYNAMIC_MINOR,
	.name   = DRIVER_NAME,
	.fops   = &metis_fops,
	.groups = metis_attr_groups,
	.mode   = 0666,
};

static struct miscdevice metis_link_misc_dev = {
	.minor  = MISC_DYNAMIC_MINOR,
	.name   = "metis_link",
	.fops   = &metis_link_fops,
	.mode   = 0666,
};

/*
 * Compile-time ABI integrity assertions
 */
static void metis_check_abi_assertions(void)
{
	BUILD_BUG_ON_MSG(sizeof(struct metis_task_boost_args) != 8,
			 "struct metis_task_boost_args size mismatch");
	BUILD_BUG_ON_MSG(sizeof(struct metis_cluster_boost_args) != 8,
			 "struct metis_cluster_boost_args size mismatch");
	BUILD_BUG_ON_MSG(sizeof(struct metis_dynamic_vip_args) != 8,
			 "struct metis_dynamic_vip_args size mismatch");
	BUILD_BUG_ON_MSG(sizeof(struct metis_frame_fps_args) != 8,
			 "struct metis_frame_fps_args size mismatch");
	BUILD_BUG_ON_MSG(sizeof(struct metis_migroup_args) != 16,
			 "struct metis_migroup_args size mismatch");

	BUILD_BUG_ON_MSG(offsetof(struct metis_task_boost_args, tid) != 0,
			 "task_boost_args offset tid mismatch");
	BUILD_BUG_ON_MSG(
		offsetof(struct metis_task_boost_args, boost_duration) != 4,
		"task_boost_args offset boost_duration mismatch");

	BUILD_BUG_ON_MSG(offsetof(struct metis_cluster_boost_args, tid) != 0,
			 "cluster_boost_args offset tid mismatch");
	BUILD_BUG_ON_MSG(
		offsetof(struct metis_cluster_boost_args, cluster_id) != 4,
		"cluster_boost_args offset cluster_id mismatch");

	BUILD_BUG_ON_MSG(offsetof(struct metis_migroup_args, op_type) != 0,
			 "migroup_args offset op_type mismatch");
	BUILD_BUG_ON_MSG(offsetof(struct metis_migroup_args, arg1) != 4,
			 "migroup_args offset arg1 mismatch");
	BUILD_BUG_ON_MSG(offsetof(struct metis_migroup_args, arg2) != 8,
			 "migroup_args offset arg2 mismatch");
	BUILD_BUG_ON_MSG(offsetof(struct metis_migroup_args, arg3) != 12,
			 "migroup_args offset arg3 mismatch");

	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_APP_STATUS_CHANGE != 0x40105500,
			 "METIS_IOC_MIGROUP_APP_STATUS_CHANGE encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_CREATE_LATENCY_GRP != 0x40105501,
			 "METIS_IOC_MIGROUP_CREATE_LATENCY_GRP encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP != 0x40105502,
			 "METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_CHANGE_LATENCY_GRP != 0x40105503,
			 "METIS_IOC_MIGROUP_CHANGE_LATENCY_GRP encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_FG_APP_FPS_CHANGE != 0x40105504,
			 "METIS_IOC_MIGROUP_FG_APP_FPS_CHANGE encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MIGROUP_TASK_FPS_CHANGE != 0x40105505,
			 "METIS_IOC_MIGROUP_TASK_FPS_CHANGE encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_FRAME_BOOST_TOKEN != 0x00005506,
			 "METIS_IOC_FRAME_BOOST_TOKEN encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MI_FRAME_VSYNC_TOUCH != 0x40085502,
			 "METIS_IOC_MI_FRAME_VSYNC_TOUCH encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_MI_FRAME_FPS_CHANGE != 0x40085503,
			 "METIS_IOC_MI_FRAME_FPS_CHANGE encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_TASK_BOOST != 0x40085507,
			 "METIS_IOC_TASK_BOOST encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_CLUSTER_BOOST_START != 0x4008550c,
			 "METIS_IOC_CLUSTER_BOOST_START encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_CLUSTER_BOOST_END != 0x4008550d,
			 "METIS_IOC_CLUSTER_BOOST_END encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_SF_GET_TOKEN != 0x0000550f,
			 "METIS_IOC_SF_GET_TOKEN encoding mismatch");
	BUILD_BUG_ON_MSG(METIS_IOC_SF_RELEASE_TOKEN != 0x00005511,
			 "METIS_IOC_SF_RELEASE_TOKEN encoding mismatch");

	/* Direct integer commands for /dev/metis */
	BUILD_BUG_ON_MSG(METIS_CMD_GET_UI_TOKEN != 0,
			 "METIS_CMD_GET_UI_TOKEN mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_UI_TOKEN_ALT != 1,
			 "METIS_CMD_UI_TOKEN_ALT mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_RELEASE_UI_TOKEN != 3,
			 "METIS_CMD_RELEASE_UI_TOKEN mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_RENDER_BOOST_4 != 4,
			 "METIS_CMD_RENDER_BOOST_4 mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_FRAME_BOOST_TOKEN != 6,
			 "METIS_CMD_FRAME_BOOST_TOKEN mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_SET_DYNAMIC_VIP != 8,
			 "METIS_CMD_SET_DYNAMIC_VIP mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_RELEASE_DYNAMIC_VIP != 9,
			 "METIS_CMD_RELEASE_DYNAMIC_VIP mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_REQ_ASYNC_BINDER_LINK != 10,
			 "METIS_CMD_REQ_ASYNC_BINDER_LINK mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_RELEASE_ASYNC_BINDER_LINK != 11,
			 "METIS_CMD_RELEASE_ASYNC_BINDER_LINK mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_RENDER_BOOST_19 != 19,
			 "METIS_CMD_RENDER_BOOST_19 mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_NOTIFY_ON_SCROLL != 20,
			 "METIS_CMD_NOTIFY_ON_SCROLL mismatch");
	BUILD_BUG_ON_MSG(METIS_CMD_NOTIFY_STOP_SCROLL != 21,
			 "METIS_CMD_NOTIFY_STOP_SCROLL mismatch");

	/* Direct integer commands for /dev/metis_link */
	BUILD_BUG_ON_MSG(METIS_LINK_IOCTL_SET_BOOST != 3,
			 "METIS_LINK_IOCTL_SET_BOOST mismatch");
	BUILD_BUG_ON_MSG(METIS_LINK_IOCTL_CLEAN_BOOST != 4,
			 "METIS_LINK_IOCTL_CLEAN_BOOST mismatch");
}

/*
 * Driver Initialization and Teardown
 */
static int __init metis_init(void)
{
	int i, ret;

	metis_check_abi_assertions();

	/* Explicitly initialize SM8250 cluster topology masks */
	cpumask_clear(&metis_silver_mask);
	if (cpu_lp_mask && cpu_lp_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_lp_mask)) {
		cpumask_copy(&metis_silver_mask, cpu_lp_mask);
	} else {
		for (i = 0; i <= 3; i++)
			cpumask_set_cpu(i, &metis_silver_mask);
	}
	metis_silver_mask_initialised = true;

	cpumask_clear(&metis_gold_mask);
	if (cpu_perf_mask && cpu_perf_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_perf_mask)) {
		cpumask_copy(&metis_gold_mask, cpu_perf_mask);
	} else {
		for (i = 4; i <= 6; i++)
			cpumask_set_cpu(i, &metis_gold_mask);
	}

	cpumask_clear(&metis_prime_mask);
	if (cpu_prime_mask && cpu_prime_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_prime_mask)) {
		cpumask_copy(&metis_prime_mask, cpu_prime_mask);
	} else {
		cpumask_set_cpu(7, &metis_prime_mask);
	}

	metis_clusters[METIS_CLUSTER_SILVER].mask = &metis_silver_mask;
	metis_clusters[METIS_CLUSTER_GOLD].mask = &metis_gold_mask;
	metis_clusters[METIS_CLUSTER_PRIME].mask = &metis_prime_mask;

	/* Register cpufreq policy notifier */
	ret = cpufreq_register_notifier(&metis_cpufreq_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret) {
		pr_err("metis: failed to register cpufreq notifier: %d\n", ret);
		metis_silver_mask_initialised = false;
		return ret;
	}

	/* Register misc character device */
	ret = misc_register(&metis_misc_dev);
	if (ret) {
		pr_err("metis: failed to register misc device: %d\n", ret);
		cpufreq_unregister_notifier(&metis_cpufreq_nb,
					    CPUFREQ_POLICY_NOTIFIER);
		metis_silver_mask_initialised = false;
		return ret;
	}

	ret = misc_register(&metis_link_misc_dev);
	if (ret)
		pr_warn("metis: failed to register misc device metis_link: %d\n", ret);
	else
		metis_link_registered = true;

	/* Register dynamic sysfs compatibility groups for gaea and migt */
	if (module_kset) {
		gaea_kobj = kobject_create_and_add("gaea", &module_kset->kobj);
		if (gaea_kobj) {
			gaea_params_kobj = kobject_create_and_add("parameters", gaea_kobj);
			if (gaea_params_kobj) {
				ret = sysfs_create_group(gaea_params_kobj, &gaea_attr_group);
				if (ret) {
					pr_warn("metis: failed to create gaea sysfs group: %d\n", ret);
					kobject_put(gaea_params_kobj);
					gaea_params_kobj = NULL;
				}
			}
		}

		migt_kobj = kobject_create_and_add("migt", &module_kset->kobj);
		if (migt_kobj) {
			migt_params_kobj = kobject_create_and_add("parameters", migt_kobj);
			if (migt_params_kobj) {
				ret = sysfs_create_group(migt_params_kobj, &migt_attr_group);
				if (ret) {
					pr_warn("metis: failed to create migt sysfs group: %d\n", ret);
					kobject_put(migt_params_kobj);
					migt_params_kobj = NULL;
				}
			}
		}
	}

	pr_info("metis: driver initialized (v%s) on SM8250 / pipa\n",
		DRIVER_VERSION);
	return 0;
}

static void __exit metis_exit(void)
{
	LIST_HEAD(dispose_list);
	struct metis_task_boost_entry *t_entry, *t_tmp;
	struct metis_latency_group *g_entry, *g_tmp;
	int i;

	if (migt_params_kobj) {
		sysfs_remove_group(migt_params_kobj, &migt_attr_group);
		kobject_put(migt_params_kobj);
		migt_params_kobj = NULL;
	}
	if (migt_kobj) {
		kobject_put(migt_kobj);
		migt_kobj = NULL;
	}

	if (gaea_params_kobj) {
		sysfs_remove_group(gaea_params_kobj, &gaea_attr_group);
		kobject_put(gaea_params_kobj);
		gaea_params_kobj = NULL;
	}
	if (gaea_kobj) {
		kobject_put(gaea_kobj);
		gaea_kobj = NULL;
	}

	if (metis_link_registered) {
		misc_deregister(&metis_link_misc_dev);
		metis_link_registered = false;
	}
	misc_deregister(&metis_misc_dev);
	cpufreq_unregister_notifier(&metis_cpufreq_nb, CPUFREQ_POLICY_NOTIFIER);
	metis_silver_mask_initialised = false;

	/*
	 * Move task boost entries to private dispose list under mutex,
	 * then cancel timers/works outside the mutex to prevent ABBA deadlock.
	 */
	mutex_lock(&metis_task_boost_mutex);
	list_for_each_entry_safe(t_entry, t_tmp,
				 &metis_task_boost_list, node) {
		t_entry->active = false;
		list_del_init(&t_entry->node);
		list_add_tail(&t_entry->node, &dispose_list);
	}
	atomic_set(&metis_active_boosted_tasks, 0);
	mutex_unlock(&metis_task_boost_mutex);

	list_for_each_entry_safe(t_entry, t_tmp, &dispose_list, node) {
		list_del_init(&t_entry->node);
		hrtimer_cancel(&t_entry->timer);
		cancel_work_sync(&t_entry->work);

		if (t_entry->task) {
			if (!(t_entry->task->flags & PF_EXITING))
				metis_apply_task_uclamp(t_entry->task, 0);
		}
		kref_put(&t_entry->kref, metis_task_boost_entry_free);
	}

	/* Reset cluster boosts */
	for (i = 0; i < METIS_CLUSTER_MAX; i++) {
		if (atomic_read(&metis_clusters[i].refcount) > 0) {
			atomic_set(&metis_clusters[i].refcount, 0);
			metis_cluster_update_policy(i);
		}
	}

	/* Free latency groups */
	mutex_lock(&metis_migroup_mutex);
	list_for_each_entry_safe(g_entry, g_tmp,
				 &metis_latency_groups, node) {
		list_del(&g_entry->node);
		kfree(g_entry);
	}
	mutex_unlock(&metis_migroup_mutex);

	pr_info("metis: driver unloaded\n");
}

module_init(metis_init);
module_exit(metis_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Cleanroom SM8250 / PIPA Kernel Interoperability Project");
MODULE_DESCRIPTION("Qualcomm SM8250 /dev/metis Interoperability Driver");
MODULE_VERSION(DRIVER_VERSION);
