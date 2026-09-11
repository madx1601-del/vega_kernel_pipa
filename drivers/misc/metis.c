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

/*
 * Module parameter: is_break_enable
 * Exposes /sys/module/metis/parameters/is_break_enable
 * Note: SELinux context u:object_r:sysfs_migt:s0 is applied by Android
 * userspace file_contexts policy outside of the driver.
 */
static int is_break_enable = 1;
module_param_named(is_break_enable, is_break_enable, int, 0664);
MODULE_PARM_DESC(is_break_enable, "Control break enable state for metis");

/* Diagnostic event counters */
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
static struct cpumask metis_silver_mask;
static struct cpumask metis_gold_mask;
static struct cpumask metis_prime_mask;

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
		.mask = NULL,         /* initialized at probe */
		.name = "silver",
	},
	[METIS_CLUSTER_GOLD] = {
		.refcount = ATOMIC_INIT(0),
		.boost_floor_khz = METIS_FREQ_GOLD_FLOOR_KHZ,
		.mask = NULL,         /* initialized at probe */
		.name = "gold",
	},
	[METIS_CLUSTER_PRIME] = {
		.refcount = ATOMIC_INIT(0),
		.boost_floor_khz = METIS_FREQ_PRIME_FLOOR_KHZ,
		.mask = NULL,         /* initialized at probe */
		.name = "prime",
	},
};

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
		struct task_struct *task;
		const struct cpumask *mask = metis_clusters[cluster_id].mask;

		rcu_read_lock();
		task = find_task_by_vpid(args->tid);
		if (!task) {
			rcu_read_unlock();
			return -ESRCH;
		}
		get_task_struct(task);
		rcu_read_unlock();

		if (task->flags & PF_EXITING) {
			put_task_struct(task);
			return -ESRCH;
		}

		if (mask) {
			ret = sched_setaffinity(args->tid, mask);
			if (ret) {
				put_task_struct(task);
				return ret;
			}
		}
		put_task_struct(task);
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
	if (args->tid > 0) {
		struct task_struct *task;

		rcu_read_lock();
		task = find_task_by_vpid(args->tid);
		if (task)
			get_task_struct(task);
		rcu_read_unlock();

		if (task) {
			if (!(task->flags & PF_EXITING))
				sched_setaffinity(args->tid, cpu_possible_mask);
			put_task_struct(task);
		}
	}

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

	return sched_setattr(p, &attr);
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

	if (tid <= 0)
		return -EINVAL;

	if (duration_ms < 0)
		return -EINVAL;

	if (duration_ms > MAX_BOOST_DURATION_MS)
		duration_ms = MAX_BOOST_DURATION_MS;

	if (!metis_is_authorized())
		return -EPERM;

	rcu_read_lock();
	task = find_task_by_vpid(tid);
	if (!task) {
		rcu_read_unlock();
		return -ESRCH;
	}
	get_task_struct(task);
	rcu_read_unlock();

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
		atomic_inc(&metis_ui_tokens);
		return 0;

	case METIS_CMD_RELEASE_UI_TOKEN:
		atomic_dec_if_positive(&metis_ui_tokens);
		return 0;

	case METIS_CMD_FRAME_BOOST_TOKEN:
	case METIS_IOC_FRAME_BOOST_TOKEN:
		atomic_inc(&metis_frame_boost_events);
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
		if (!ret && ctx)
			ctx->async_binder_tid = vip.tid;
		return ret;
	}

	case METIS_CMD_RELEASE_ASYNC_BINDER_LINK:
		/* Release async binder transaction boost */
		if (ctx && ctx->async_binder_tid > 0) {
			int ret = metis_task_boost(ctx->async_binder_tid, 0);

			ctx->async_binder_tid = 0;
			return ret;
		}
		return 0;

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

static struct attribute *metis_attrs[] = {
	&dev_attr_version.attr,
	&dev_attr_is_break_enable.attr,
	&dev_attr_task_boost_count.attr,
	&dev_attr_cluster_boost_count.attr,
	&dev_attr_frame_boost_count.attr,
	&dev_attr_migroup_count.attr,
	&dev_attr_active_boosted_tasks.attr,
	&dev_attr_cluster_boost_status.attr,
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
	.mode   = 0660,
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
	for (i = 0; i <= 3; i++)
		cpumask_set_cpu(i, &metis_silver_mask);

	cpumask_clear(&metis_gold_mask);
	for (i = 4; i <= 6; i++)
		cpumask_set_cpu(i, &metis_gold_mask);

	cpumask_clear(&metis_prime_mask);
	cpumask_set_cpu(7, &metis_prime_mask);

	/* Check if kernel exports specialized masks (not cpu_possible_mask) */
	if (cpu_lp_mask && cpu_lp_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_lp_mask))
		metis_clusters[METIS_CLUSTER_SILVER].mask = cpu_lp_mask;
	else
		metis_clusters[METIS_CLUSTER_SILVER].mask = &metis_silver_mask;

	if (cpu_perf_mask && cpu_perf_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_perf_mask))
		metis_clusters[METIS_CLUSTER_GOLD].mask = cpu_perf_mask;
	else
		metis_clusters[METIS_CLUSTER_GOLD].mask = &metis_gold_mask;

	if (cpu_prime_mask && cpu_prime_mask != cpu_possible_mask &&
	    !cpumask_empty(cpu_prime_mask))
		metis_clusters[METIS_CLUSTER_PRIME].mask = cpu_prime_mask;
	else
		metis_clusters[METIS_CLUSTER_PRIME].mask = &metis_prime_mask;

	/* Register cpufreq policy notifier */
	ret = cpufreq_register_notifier(&metis_cpufreq_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret) {
		pr_err("metis: failed to register cpufreq notifier: %d\n", ret);
		return ret;
	}

	/* Register misc character device */
	ret = misc_register(&metis_misc_dev);
	if (ret) {
		pr_err("metis: failed to register misc device: %d\n", ret);
		cpufreq_unregister_notifier(&metis_cpufreq_nb,
					    CPUFREQ_POLICY_NOTIFIER);
		return ret;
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

	misc_deregister(&metis_misc_dev);
	cpufreq_unregister_notifier(&metis_cpufreq_nb, CPUFREQ_POLICY_NOTIFIER);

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
