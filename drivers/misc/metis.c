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
#include <linux/mm.h>
#include <linux/sched/mm.h>

#include <uapi/linux/metis.h>

#define DRIVER_NAME "metis"
#define DRIVER_VERSION "1.0.0-sm8250-pipa"

#define AID_ROOT   0
#define AID_SYSTEM 1000
#define AID_GRAPHICS 1003
#define AID_APP_START 10000
#define AID_APP_END   19999
#define AID_USER_OFFSET 100000

#define MAX_BOOST_DURATION_MS 10000
#define METIS_MAX_LATENCY_GROUPS 128

/* Frequency floor targets in kHz */
#define METIS_FREQ_GOLD_FLOOR_KHZ  2420000U /* 2.42 GHz */
#define METIS_FREQ_PRIME_FLOOR_KHZ 2840000U /* 2.84 GHz */

/* Forward declarations of parameters and state */
static int sserver_tgid;
static int binder_from_pid;
static pid_t metis_sf_tgid;
static int miui_home_uid = 10286;
static pid_t miui_home_tgid;

/* Diagnostic event counters and active task tracking */
static atomic_t metis_task_boost_events = ATOMIC_INIT(0);
static atomic_t metis_cluster_boost_events = ATOMIC_INIT(0);
static atomic_t metis_frame_boost_events = ATOMIC_INIT(0);
static atomic_t metis_migroup_events = ATOMIC_INIT(0);
static atomic_t metis_vsync_touch_events = ATOMIC_INIT(0);
static atomic_t metis_sf_tokens = ATOMIC_INIT(0);
static atomic_t metis_ui_tokens = ATOMIC_INIT(0);
static atomic_t metis_active_boosted_tasks = ATOMIC_INIT(0);
static atomic_t metis_async_binder_auth_success = ATOMIC_INIT(0);
static atomic_t metis_async_binder_auth_denied = ATOMIC_INIT(0);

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

static inline bool metis_is_app_uid(kuid_t k_uid)
{
	uid_t uid = from_kuid(&init_user_ns, k_uid);
	uid_t app_id = uid % AID_USER_OFFSET;

	return app_id >= AID_APP_START && app_id <= AID_APP_END;
}

static inline bool metis_uid_matches_home(kuid_t k_uid)
{
	uid_t uid = from_kuid(&init_user_ns, k_uid);
	uid_t app_id = uid % AID_USER_OFFSET;

	if (app_id < AID_APP_START || app_id > AID_APP_END)
		return false;

	if (miui_home_uid > 0 && app_id != (miui_home_uid % AID_USER_OFFSET))
		return false;

	return true;
}

static bool metis_task_cmdline_matches(struct task_struct *t, const char *expected)
{
	struct mm_struct *mm;
	char buf[32];
	unsigned long arg_start, arg_end;
	unsigned int len;
	int res;
	bool matches = false;

	if (!t)
		return false;

	mm = get_task_mm(t);
	if (!mm)
		return false;

	if (!mm->arg_end) {
		mmput(mm);
		return false;
	}

	down_read(&mm->mmap_sem);
	arg_start = mm->arg_start;
	arg_end = mm->arg_end;
	up_read(&mm->mmap_sem);

	len = (arg_end > arg_start) ? (arg_end - arg_start) : 0;
	if (len > sizeof(buf) - 1)
		len = sizeof(buf) - 1;

	if (len > 0) {
		res = access_process_vm(t, arg_start, buf, len, FOLL_FORCE);
		if (res > 0) {
			buf[res] = '\0';
			if (strncmp(buf, expected, strlen(expected)) == 0)
				matches = true;
		}
	}

	mmput(mm);
	return matches;
}

static bool metis_is_task_miui_home(struct task_struct *t)
{
	struct task_struct *leader;
	const struct cred *cred = NULL;
	bool uid_matches = false;

	if (!t)
		return false;

	leader = t->group_leader ? t->group_leader : t;

	/*
	 * Name check: either thread comm or thread group leader comm
	 * must match "com.miui.home".
	 */
	if (strncmp(t->comm, "com.miui.home", TASK_COMM_LEN) != 0 &&
	    strncmp(leader->comm, "com.miui.home", TASK_COMM_LEN) != 0)
		return false;

	/*
	 * Validate UID identity handling UID transitions (euid, uid, suid, fsuid).
	 */
	if (t == current) {
		cred = current_cred();
		if (metis_uid_matches_home(cred->euid) ||
		    metis_uid_matches_home(cred->uid) ||
		    metis_uid_matches_home(cred->suid) ||
		    metis_uid_matches_home(cred->fsuid))
			uid_matches = true;
	}
	if (!uid_matches && metis_uid_matches_home(task_uid(leader)))
		uid_matches = true;
	if (!uid_matches && metis_uid_matches_home(task_uid(t)))
		uid_matches = true;

	if (!uid_matches)
		return false;

	/*
	 * Prevent comm spoofing via unprivileged prctl(PR_SET_NAME)
	 * by verifying the immutable process cmdline.
	 */
	if (!metis_task_cmdline_matches(leader, "com.miui.home"))
		return false;

	return true;
}

static bool metis_caller_is_miui_home(void)
{
	/* Direct process or thread group match */
	if (metis_is_task_miui_home(current))
		return true;

	/* Evaluated across service/Binder boundary via binder_from_pid */
	if (binder_from_pid > 0) {
		struct task_struct *btask;
		bool is_home = false;

		rcu_read_lock();
		btask = find_task_by_vpid(binder_from_pid);
		if (btask)
			get_task_struct(btask);
		rcu_read_unlock();

		if (btask) {
			is_home = metis_is_task_miui_home(btask);
			put_task_struct(btask);
		}

		if (is_home)
			return true;
	}

	return false;
}

static bool metis_is_destination_service(struct task_struct *task)
{
	struct task_struct *leader;
	kuid_t tuid;
	pid_t tgid;

	if (!task)
		return false;

	tuid = task_uid(task);
	leader = task->group_leader ? task->group_leader : task;
	tgid = task_tgid_vnr(task);

	/* Check system_server: UID 1000 and comm "system_server" or sserver_tgid */
	if (uid_eq(tuid, KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_SYSTEM))) {
		if (strncmp(leader->comm, "system_server", TASK_COMM_LEN) == 0 ||
		    strncmp(task->comm, "system_server", TASK_COMM_LEN) == 0 ||
		    (sserver_tgid > 0 && tgid == sserver_tgid))
			return true;
	}

	/* Check SurfaceFlinger: comm "surfaceflinger" and UID 1000 or 1003 */
	if (uid_eq(tuid, KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(tuid, KUIDT_INIT(AID_GRAPHICS)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_GRAPHICS))) {
		if (strncmp(leader->comm, "surfaceflinger", TASK_COMM_LEN) == 0 ||
		    strncmp(task->comm, "surfaceflinger", TASK_COMM_LEN) == 0 ||
		    (metis_sf_tgid > 0 && tgid == metis_sf_tgid))
			return true;
	}

	return false;
}

static bool metis_is_async_binder_authorized(struct task_struct *task, unsigned int cmd)
{
	const struct cred *caller_cred = current_cred();
	const struct cred *dest_cred;
	kuid_t caller_euid = caller_cred->euid;
	kuid_t caller_uid = caller_cred->uid;
	kuid_t dest_euid;
	kuid_t dest_uid;
	kuid_t app_start_uid;
	bool caller_home;
	bool dest_service;
	bool dest_home;

	if (!task)
		return false;

	rcu_read_lock();
	dest_cred = __task_cred(task);
	if (!dest_cred) {
		rcu_read_unlock();
		return false;
	}

	/* Prevent namespace confusion: caller and destination must share the same user namespace */
	if (caller_cred->user_ns != dest_cred->user_ns) {
		rcu_read_unlock();
		return false;
	}

	dest_uid = dest_cred->uid;
	dest_euid = dest_cred->euid;
	rcu_read_unlock();

	if (!uid_valid(caller_uid) || !uid_valid(caller_euid) ||
	    !uid_valid(dest_uid) || !uid_valid(dest_euid))
		return false;

	app_start_uid = make_kuid(caller_cred->user_ns, AID_APP_START);
	if (!uid_valid(app_start_uid))
		return false;

	/*
	 * 1. Intra-UID linking for non-system applications (UID >= 10000):
	 * Permit intra-UID linking for non-system apps only when uid_eq(caller, dest)
	 * and the verified UID is >= AID_APP_START (10000).
	 * Both real and effective UIDs must match to prevent privilege escalations.
	 */
	if (uid_gte(caller_uid, app_start_uid) &&
	    uid_gte(caller_euid, app_start_uid) &&
	    uid_eq(caller_uid, dest_uid) &&
	    uid_eq(caller_euid, dest_euid)) {
		atomic_inc(&metis_async_binder_auth_success);
		pr_info_ratelimited("metis: authorized intra-app async binder link: caller='%s' (tgid=%d, uid=%u) -> dest='%s' (pid=%d, uid=%u) cmd=%u\n",
				    current->group_leader ? current->group_leader->comm : current->comm,
				    task_tgid_vnr(current),
				    from_kuid(caller_cred->user_ns, caller_uid),
				    task->group_leader ? task->group_leader->comm : task->comm,
				    task->pid,
				    from_kuid(caller_cred->user_ns, dest_uid),
				    cmd);
		return true;
	}

	/*
	 * 2. Whitelisted cross-boundary path for Xiaomi system launcher (com.miui.home):
	 * com.miui.home establishing links to system_server or SurfaceFlinger,
	 * or between system services and launcher.
	 */
	caller_home = metis_caller_is_miui_home();
	dest_service = metis_is_destination_service(task);
	dest_home = metis_is_task_miui_home(task);

	if (caller_home && (dest_service || dest_home)) {
		atomic_inc(&metis_async_binder_auth_success);
		pr_info_ratelimited("metis: authorized async binder link: caller='%s' (tgid=%d, uid=%u) -> dest='%s' (pid=%d, uid=%u) cmd=%u\n",
				    current->group_leader ? current->group_leader->comm : current->comm,
				    task_tgid_vnr(current),
				    from_kuid(caller_cred->user_ns, caller_uid),
				    task->group_leader ? task->group_leader->comm : task->comm,
				    task->pid,
				    from_kuid(caller_cred->user_ns, dest_uid),
				    cmd);
		return true;
	}

	if (metis_is_destination_service(current) && dest_home) {
		atomic_inc(&metis_async_binder_auth_success);
		pr_info_ratelimited("metis: authorized service-to-launcher link: caller='%s' (tgid=%d, uid=%u) -> dest='%s' (pid=%d, uid=%u) cmd=%u\n",
				    current->group_leader ? current->group_leader->comm : current->comm,
				    task_tgid_vnr(current),
				    from_kuid(caller_cred->user_ns, caller_uid),
				    task->group_leader ? task->group_leader->comm : task->comm,
				    task->pid,
				    from_kuid(caller_cred->user_ns, dest_uid),
				    cmd);
		return true;
	}

	atomic_inc(&metis_async_binder_auth_denied);
	pr_warn_ratelimited("metis: denied async binder link: caller='%s' (tgid=%d, uid=%u) -> dest='%s' (pid=%d, uid=%u) cmd=%u\n",
			    current->group_leader ? current->group_leader->comm : current->comm,
			    task_tgid_vnr(current),
			    from_kuid(caller_cred->user_ns, caller_uid),
			    task->group_leader ? task->group_leader->comm : task->comm,
			    task->pid,
			    from_kuid(caller_cred->user_ns, dest_uid),
			    cmd);
	return false;
}

static bool metis_task_authorized(struct task_struct *task, unsigned int cmd)
{
	kuid_t uid = current_euid();

	if (metis_is_authorized())
		return true;

	if (cmd == METIS_CMD_REQ_ASYNC_BINDER_LINK ||
	    cmd == METIS_CMD_RELEASE_ASYNC_BINDER_LINK)
		return metis_is_async_binder_authorized(task, cmd);

	/*
	 * Unrelated Metis commands:
	 * Allow unprivileged processes to boost threads only within their own
	 * thread group or matching UID.
	 */
	if (task && (same_thread_group(task, current) ||
		     uid_eq(task_uid(task), uid)))
		return true;

	return false;
}

static int metis_prioritize_launcher_thread(struct task_struct *task)
{
	if (!task || (task->flags & PF_EXITING))
		return -ESRCH;

	/* Steer launcher thread to Prime-core (CPU 7) via scheduler-native TASK_BOOST_ON_MAX */
	walt_boost_task_demand(task);
	return sched_set_task_boost(task, TASK_BOOST_ON_MAX, 2000);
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

	if (!metis_task_authorized(task, 0)) {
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

static int metis_task_boost_cmd(pid_t tid, int duration_ms, unsigned int cmd);
static int metis_apply_task_uclamp_values(struct task_struct *p, int clamp_min, int clamp_max);
static int metis_apply_task_uclamp(struct task_struct *p, int boost_level);

static inline int metis_task_boost(pid_t tid, int duration_ms)
{
	return metis_task_boost_cmd(tid, duration_ms, METIS_IOC_TASK_BOOST);
}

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
module_param_named(sserver_tgid, sserver_tgid, int, 0664);
MODULE_PARM_DESC(sserver_tgid, "System server TGID");

module_param_named(metis_sf_tgid, metis_sf_tgid, int, 0664);
MODULE_PARM_DESC(metis_sf_tgid, "SurfaceFlinger TGID");

module_param_named(miui_home_uid, miui_home_uid, int, 0664);
MODULE_PARM_DESC(miui_home_uid, "com.miui.home package UID");

static int metis_param_auth_success_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_async_binder_auth_success));
}
static const struct kernel_param_ops metis_param_auth_success_ops = {
	.get = metis_param_auth_success_get,
};
module_param_cb(async_binder_auth_success, &metis_param_auth_success_ops, NULL, 0444);
MODULE_PARM_DESC(async_binder_auth_success, "Authorized com.miui.home async binder links");

static int metis_param_auth_denied_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_async_binder_auth_denied));
}
static const struct kernel_param_ops metis_param_auth_denied_ops = {
	.get = metis_param_auth_denied_get,
};
module_param_cb(async_binder_auth_denied, &metis_param_auth_denied_ops, NULL, 0444);
MODULE_PARM_DESC(async_binder_auth_denied, "Denied async binder link requests");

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

static int metis_uclamp_query_tid;

static int metis_param_uclamp_task_set(const char *val,
				       const struct kernel_param *kp)
{
#ifdef CONFIG_UCLAMP_TASK
	int tid = 0, u_min = -2, u_max = -2;
	int num_args;
	struct task_struct *task;
	int ret = 0;

	num_args = sscanf(val, "%d %d %d", &tid, &u_min, &u_max);
	if (num_args < 1)
		return -EINVAL;

	if (tid <= 0)
		return -EINVAL;

	metis_uclamp_query_tid = tid;

	if (num_args > 1) {
		rcu_read_lock();
		task = find_task_by_vpid(tid);
		if (!task) {
			rcu_read_unlock();
			return -ESRCH;
		}
		get_task_struct(task);
		rcu_read_unlock();

		if (!metis_task_authorized(task, 0)) {
			put_task_struct(task);
			return -EPERM;
		}

		ret = metis_apply_task_uclamp_values(task, u_min, u_max);
		put_task_struct(task);
	}

	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

static int metis_param_uclamp_task_get(char *buffer,
				       const struct kernel_param *kp)
{
#ifdef CONFIG_UCLAMP_TASK
	struct task_struct *task;
	int tid = metis_uclamp_query_tid;
	unsigned int req_min = 0, req_max = 1024;
	unsigned int eff_min = 0, eff_max = 1024;

	if (tid <= 0)
		tid = current->pid;

	rcu_read_lock();
	task = find_task_by_vpid(tid);
	if (task) {
		get_task_struct(task);
		rcu_read_unlock();

		req_min = task->uclamp_req[UCLAMP_MIN].value;
		req_max = task->uclamp_req[UCLAMP_MAX].value;
		eff_min = uclamp_eff_value(task, UCLAMP_MIN);
		eff_max = uclamp_eff_value(task, UCLAMP_MAX);
		put_task_struct(task);

		return scnprintf(buffer, PAGE_SIZE,
				 "tid=%d req_min=%u req_max=%u eff_min=%u eff_max=%u\n",
				 tid, req_min, req_max, eff_min, eff_max);
	}
	rcu_read_unlock();

	return scnprintf(buffer, PAGE_SIZE, "tid=%d not found\n", tid);
#else
	return scnprintf(buffer, PAGE_SIZE, "CONFIG_UCLAMP_TASK disabled\n");
#endif
}

static const struct kernel_param_ops metis_param_uclamp_task_ops = {
	.set = metis_param_uclamp_task_set,
	.get = metis_param_uclamp_task_get,
};
module_param_cb(uclamp_task, &metis_param_uclamp_task_ops, NULL, 0664);
MODULE_PARM_DESC(uclamp_task, "Set or inspect task uclamp (TID [min] [max])");

/* Auxiliary module parameters referenced by init scripts & services */
static int minor_window_app;
module_param_named(minor_window_app, minor_window_app, int, 0664);

static int mi_fboost_enable = 1;
module_param_named(mi_fboost_enable, mi_fboost_enable, int, 0664);

module_param_named(binder_from_pid, binder_from_pid, int, 0664);

static int buffer_tx_count;
module_param_named(buffer_tx_count, buffer_tx_count, int, 0664);

static int cold_start_app_tgid;
module_param_named(cold_start_app_tgid, cold_start_app_tgid, int, 0664);

static int force_cluster_sched_enable;
module_param_named(force_cluster_sched_enable, force_cluster_sched_enable, int, 0664);

#ifdef CONFIG_SCHED_WALT
extern int force_forbidden_walt_lb;
#else
static int force_forbidden_walt_lb = 1;
#endif
module_param_named(force_forbidden_walt_lb, force_forbidden_walt_lb, int, 0664);

static int force_viptask_select_rq;
module_param_named(force_viptask_select_rq, force_viptask_select_rq, int, 0664);

static int ip_prefer_cluster;
module_param_named(ip_prefer_cluster, ip_prefer_cluster, int, 0664);

static int metis_schlat_enable = 1;
module_param_named(metis_schlat_enable, metis_schlat_enable, int, 0664);

static int metis_schlat_monitor = 1;
module_param_named(metis_schlat_monitor, metis_schlat_monitor, int, 0664);

static int metis_wakeup_enable;
module_param_named(metis_wakeup_enable, metis_wakeup_enable, int, 0664);

static int metis_wakeup_task;
module_param_named(metis_wakeup_task, metis_wakeup_task, int, 0664);

static int mi_lock_blocked_pid;
module_param_named(mi_lock_blocked_pid, mi_lock_blocked_pid, int, 0664);

static int mi_viptask_balance = 1;
module_param_named(mi_viptask_balance, mi_viptask_balance, int, 0664);

static int protect_cs;
module_param_named(protect_cs, protect_cs, int, 0664);

static int render_prefer_cluster = 1;
module_param_named(render_prefer_cluster, render_prefer_cluster, int, 0664);

static int rt_binder_client;
module_param_named(rt_binder_client, rt_binder_client, int, 0664);

static int speed_touch_enable = 1;
module_param_named(speed_touch_enable, speed_touch_enable, int, 0664);

static int stask_prefer_cluster;
module_param_named(stask_prefer_cluster, stask_prefer_cluster, int, 0664);

static int vip_prefer_freq = 1;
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
	struct task_struct *caller_task;
	struct hrtimer timer;
	struct work_struct work;
	struct list_head node;
	struct kref kref;
	ktime_t expiry;
	bool active;
	bool is_prime_boosted;
	bool is_gold_boosted;
	bool is_cluster_pinned;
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
static int metis_apply_task_uclamp_values(struct task_struct *p,
					  int clamp_min, int clamp_max)
{
#ifdef CONFIG_UCLAMP_TASK
	struct sched_attr attr;

	if (!p || (p->flags & PF_EXITING))
		return -ESRCH;

	/* Range validation: -2=unmodified, -1=reset, 0..1024=value */
	if ((clamp_min < -2 || clamp_min > (int)SCHED_CAPACITY_SCALE))
		return -ERANGE;
	if ((clamp_max < -2 || clamp_max > (int)SCHED_CAPACITY_SCALE))
		return -ERANGE;
	if (clamp_min >= 0 && clamp_max >= 0 && clamp_min > clamp_max)
		return -EINVAL;
	if (clamp_min >= 0 && clamp_max == -2 &&
	    clamp_min > p->uclamp_req[UCLAMP_MAX].value)
		return -EINVAL;
	if (clamp_max >= 0 && clamp_min == -2 &&
	    clamp_max < p->uclamp_req[UCLAMP_MIN].value)
		return -EINVAL;

	if (clamp_min == -2 && clamp_max == -2)
		return 0;

	memset(&attr, 0, sizeof(attr));
	attr.size = sizeof(struct sched_attr);
	attr.sched_policy = -1; /* Preserve current scheduling policy */
	attr.sched_flags = SCHED_FLAG_KEEP_ALL;
	attr.sched_priority = p->rt_priority;
	attr.sched_nice = PRIO_TO_NICE(p->static_prio);

	if (clamp_min >= -1) {
		attr.sched_flags |= SCHED_FLAG_UTIL_CLAMP_MIN;
		attr.sched_util_min = clamp_min;
	}

	if (clamp_max >= -1) {
		attr.sched_flags |= SCHED_FLAG_UTIL_CLAMP_MAX;
		attr.sched_util_max = clamp_max;
	}

	return sched_setattr_nocheck(p, &attr);
#else
	return -EOPNOTSUPP;
#endif
}

static int metis_apply_task_uclamp(struct task_struct *p, int boost_level)
{
#ifdef CONFIG_UCLAMP_TASK
	if (!p || (p->flags & PF_EXITING))
		return -ESRCH;

	if (boost_level > 0) {
		int target_min = SCHED_CAPACITY_SCALE;

		if (p->uclamp_req[UCLAMP_MAX].value < target_min)
			target_min = p->uclamp_req[UCLAMP_MAX].value;

		return metis_apply_task_uclamp_values(p, target_min, -2);
	} else {
		return metis_apply_task_uclamp_values(p, -1, -2);
	}
#else
	return 0;
#endif
}

static void metis_task_boost_entry_free(struct kref *kref)
{
	struct metis_task_boost_entry *entry =
		container_of(kref, struct metis_task_boost_entry, kref);

	if (entry->task)
		put_task_struct(entry->task);
	if (entry->caller_task)
		put_task_struct(entry->caller_task);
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
	struct task_struct *caller_task = NULL;
	bool is_prime_boosted = false;
	bool is_gold_boosted = false;
	bool is_cluster_pinned = false;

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
	is_prime_boosted = entry->is_prime_boosted;
	is_gold_boosted = entry->is_gold_boosted;
	is_cluster_pinned = entry->is_cluster_pinned;
	list_del_init(&entry->node);
	atomic_dec(&metis_active_boosted_tasks);
	task = entry->task;
	if (task)
		get_task_struct(task);
	caller_task = entry->caller_task;
	if (caller_task)
		get_task_struct(caller_task);
	mutex_unlock(&metis_task_boost_mutex);

	if (task) {
		if (!(task->flags & PF_EXITING)) {
			metis_apply_task_uclamp(task, 0);
			sched_set_task_boost(task, TASK_BOOST_NONE, 0);
		}
		put_task_struct(task);
	}

	if (caller_task) {
		if (!(caller_task->flags & PF_EXITING)) {
			metis_apply_task_uclamp(caller_task, 0);
			sched_set_task_boost(caller_task, TASK_BOOST_NONE, 0);
		}
		put_task_struct(caller_task);
	}

	if (is_prime_boosted) {
		if (atomic_dec_if_positive(&metis_clusters[METIS_CLUSTER_PRIME].refcount) == 0)
			metis_cluster_update_policy(METIS_CLUSTER_PRIME);
	}

	if (is_gold_boosted) {
		if (atomic_dec_if_positive(&metis_clusters[METIS_CLUSTER_GOLD].refcount) == 0)
			metis_cluster_update_policy(METIS_CLUSTER_GOLD);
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

	kref_get(&entry->kref);
	schedule_work(&entry->work);

	return HRTIMER_NORESTART;
}

/*
 * Task boost handler: METIS_IOC_TASK_BOOST, METIS_CMD_SET_DYNAMIC_VIP,
 * and METIS_CMD_REQ_ASYNC_BINDER_LINK
 */
static int metis_task_boost_cmd(pid_t tid, int duration_ms, unsigned int cmd)
{
	struct metis_task_boost_entry *entry = NULL, *pos;
	struct task_struct *task;
	bool should_prime_boost = false;
	bool should_gold_freq_boost = false;
	bool should_cluster_pin = false;
	int ret = 0;

	if (tid < 0)
		return -EINVAL;

	if (duration_ms < 0)
		return -EINVAL;

	if (duration_ms > MAX_BOOST_DURATION_MS)
		duration_ms = MAX_BOOST_DURATION_MS;

	if (tid == 0)
		tid = current->pid;

	if (tid == current->pid) {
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

	if (!metis_task_authorized(task, cmd)) {
		put_task_struct(task);
		return -EPERM;
	}

	if (task->flags & PF_EXITING) {
		put_task_struct(task);
		return -ESRCH;
	}

	atomic_inc(&metis_task_boost_events);

	if (cmd == METIS_CMD_REQ_ASYNC_BINDER_LINK) {
		if (metis_is_task_miui_home(current) || metis_is_task_miui_home(task))
			should_prime_boost = true;
	}

	if (render_prefer_cluster && !should_prime_boost)
		should_cluster_pin = true;
	if (vip_prefer_freq && !should_prime_boost)
		should_gold_freq_boost = true;

	if (duration_ms == 0) {
		/* Cancel / unboost request */
		struct metis_task_boost_entry *to_free = NULL;

		mutex_lock(&metis_task_boost_mutex);
		list_for_each_entry(pos, &metis_task_boost_list, node) {
			if (tid > 0) {
				if (pos->pid == tid || pos->task == task) {
					entry = pos;
					break;
				}
			} else {
				if (pos->pid == current->pid || pos->task == current ||
				    (pos->caller_task && pos->caller_task == current)) {
					entry = pos;
					break;
				}
			}
		}

		if (entry) {
			entry->active = false;
			list_del_init(&entry->node);
			atomic_dec(&metis_active_boosted_tasks);
			to_free = entry;
		}
		mutex_unlock(&metis_task_boost_mutex);

		if (to_free) {
			hrtimer_cancel(&to_free->timer);
			if (cancel_work_sync(&to_free->work))
				kref_put(&to_free->kref, metis_task_boost_entry_free);
			metis_apply_task_uclamp(task, 0);
			sched_set_task_boost(task, TASK_BOOST_NONE, 0);
			if (to_free->is_prime_boosted) {
				if (to_free->caller_task && !(to_free->caller_task->flags & PF_EXITING)) {
					metis_apply_task_uclamp(to_free->caller_task, 0);
					sched_set_task_boost(to_free->caller_task, TASK_BOOST_NONE, 0);
				} else if (task != current && !(current->flags & PF_EXITING) &&
					 metis_is_task_miui_home(current)) {
					metis_apply_task_uclamp(current, 0);
					sched_set_task_boost(current, TASK_BOOST_NONE, 0);
				}

				if (atomic_dec_if_positive(&metis_clusters[METIS_CLUSTER_PRIME].refcount) == 0)
					metis_cluster_update_policy(METIS_CLUSTER_PRIME);
			}

			if (to_free->is_gold_boosted) {
				if (atomic_dec_if_positive(&metis_clusters[METIS_CLUSTER_GOLD].refcount) == 0)
					metis_cluster_update_policy(METIS_CLUSTER_GOLD);
			}

			kref_put(&to_free->kref, metis_task_boost_entry_free);
		} else {
			metis_apply_task_uclamp(task, 0);
			sched_set_task_boost(task, TASK_BOOST_NONE, 0);
			if (task != current && !(current->flags & PF_EXITING) &&
			    metis_is_task_miui_home(current)) {
				metis_apply_task_uclamp(current, 0);
				sched_set_task_boost(current, TASK_BOOST_NONE, 0);
			}
		}

		put_task_struct(task);
		return 0;
	}

	/* Apply uclamp boost */
	ret = metis_apply_task_uclamp(task, 1);
	if (ret && ret != -EOPNOTSUPP && ret != -ENOSYS) {
		if (ret == -ESRCH) {
			put_task_struct(task);
			return ret;
		}
	}

	/* Steer task via scheduler-native TASK_BOOST and inflate WALT demand */
	if (should_prime_boost) {
		sched_set_task_boost(task, TASK_BOOST_ON_MAX, duration_ms);
		walt_boost_task_demand(task);
		if (metis_is_task_miui_home(current)) {
			sched_set_task_boost(current, TASK_BOOST_ON_MAX, duration_ms);
			walt_boost_task_demand(current);
			if (current != task)
				metis_apply_task_uclamp(current, 1);
		}
		if (task && metis_is_task_miui_home(task) && task != current) {
			sched_set_task_boost(task, TASK_BOOST_ON_MAX, duration_ms);
			walt_boost_task_demand(task);
		}
	} else {
		int boost_level = TASK_BOOST_ON_MID;

		if (cmd == METIS_CMD_FRAME_BOOST_TOKEN || cmd == METIS_IOC_MI_FRAME_VSYNC_TOUCH)
			boost_level = TASK_BOOST_STRICT_MAX;

		sched_set_task_boost(task, boost_level, duration_ms);
		walt_boost_task_demand(task);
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
		if (should_prime_boost) {
			if (entry->is_gold_boosted) {
				entry->is_gold_boosted = false;
				if (atomic_dec_if_positive(&metis_clusters[METIS_CLUSTER_GOLD].refcount) == 0)
					metis_cluster_update_policy(METIS_CLUSTER_GOLD);
			}
			if (!entry->is_prime_boosted) {
				entry->is_prime_boosted = true;
				if (atomic_inc_return(&metis_clusters[METIS_CLUSTER_PRIME].refcount) == 1)
					metis_cluster_update_policy(METIS_CLUSTER_PRIME);
			}
			if (!entry->caller_task && current != task &&
			    metis_is_task_miui_home(current)) {
				get_task_struct(current);
				entry->caller_task = current;
			}
		} else if (should_gold_freq_boost) {
			if (!entry->is_gold_boosted && !entry->is_prime_boosted) {
				entry->is_gold_boosted = true;
				if (atomic_inc_return(&metis_clusters[METIS_CLUSTER_GOLD].refcount) == 1)
					metis_cluster_update_policy(METIS_CLUSTER_GOLD);
			}
		}
		if (should_cluster_pin)
			entry->is_cluster_pinned = true;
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
		if (should_prime_boost) {
			if (metis_is_task_miui_home(current)) {
				set_cpus_allowed_ptr(current, cpu_possible_mask);
				if (current != task)
					metis_apply_task_uclamp(current, 0);
			}
			if (metis_is_task_miui_home(task) && task != current)
				set_cpus_allowed_ptr(task, cpu_possible_mask);
		} else if (should_cluster_pin) {
			set_cpus_allowed_ptr(task, cpu_possible_mask);
		}
		mutex_unlock(&metis_task_boost_mutex);
		put_task_struct(task);
		return -ENOMEM;
	}

	entry->pid = tid;
	entry->task = task; /* ownership of task reference transferred */
	if (should_prime_boost && current != task && metis_is_task_miui_home(current)) {
		get_task_struct(current);
		entry->caller_task = current;
	} else {
		entry->caller_task = NULL;
	}
	entry->active = true;
	entry->is_prime_boosted = should_prime_boost;
	if (should_prime_boost) {
		if (atomic_inc_return(&metis_clusters[METIS_CLUSTER_PRIME].refcount) == 1)
			metis_cluster_update_policy(METIS_CLUSTER_PRIME);
	} else if (should_gold_freq_boost) {
		entry->is_gold_boosted = true;
		if (atomic_inc_return(&metis_clusters[METIS_CLUSTER_GOLD].refcount) == 1)
			metis_cluster_update_policy(METIS_CLUSTER_GOLD);
	}
	if (should_cluster_pin)
		entry->is_cluster_pinned = true;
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
	case METIS_IOC_MIGROUP_CREATE_LATENCY_GRP: {
		struct task_struct *t;

		/* If group exists for this UID/TID, update in-place */
		list_for_each_entry(grp, &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				grp->op_type = args->op_type;
				grp->latency_level = args->arg2;
				grp->flags = args->arg3;
				goto migroup_apply_rtg;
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

migroup_apply_rtg:
		if (args->arg1 > 0) {
			rcu_read_lock();
			t = find_task_by_vpid(args->arg1);
			if (t)
				get_task_struct(t);
			rcu_read_unlock();
			if (t) {
				sched_set_group_id(t, 2);
				walt_boost_task_demand(t);
				put_task_struct(t);
			}
		}
		break;
	}

	case METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP: {
		struct task_struct *t;

		/* Destroy group matching target UID / TID */
		list_for_each_entry_safe(grp, tmp,
					 &metis_latency_groups, node) {
			if (grp->uid_or_tid == args->arg1) {
				list_del(&grp->node);
				kfree(grp);
				break;
			}
		}
		if (args->arg1 > 0) {
			rcu_read_lock();
			t = find_task_by_vpid(args->arg1);
			if (t)
				get_task_struct(t);
			rcu_read_unlock();
			if (t) {
				sched_set_group_id(t, 0);
				put_task_struct(t);
			}
		}
		break;
	}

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
	struct task_struct *leader;
	int i;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->pid = current->pid;
	ctx->uid = current_euid();
	ctx->async_binder_tid = 0;

	/*
	 * Track system_server and SurfaceFlinger TGID when they open /dev/metis
	 */
	leader = current->group_leader ? current->group_leader : current;
	if (uid_eq(ctx->uid, KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_SYSTEM))) {
		if (strncmp(leader->comm, "system_server", TASK_COMM_LEN) == 0 ||
		    strncmp(current->comm, "system_server", TASK_COMM_LEN) == 0) {
			sserver_tgid = task_tgid_vnr(current);
		}
	}
	if (uid_eq(ctx->uid, KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(ctx->uid, KUIDT_INIT(AID_GRAPHICS)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_SYSTEM)) ||
	    uid_eq(task_uid(leader), KUIDT_INIT(AID_GRAPHICS))) {
		if (strncmp(leader->comm, "surfaceflinger", 14) == 0 ||
		    strncmp(current->comm, "surfaceflinger", 14) == 0) {
			metis_sf_tgid = task_tgid_vnr(current);
		}
	}
	if (metis_is_task_miui_home(current)) {
		miui_home_tgid = task_tgid_vnr(current);
		if (miui_home_uid == 0)
			miui_home_uid = from_kuid(&init_user_ns, task_uid(leader)) % AID_USER_OFFSET;
	}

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
		return metis_task_boost_cmd(vip.tid, vip.duration_ms, cmd);
	}

	case METIS_CMD_RELEASE_DYNAMIC_VIP: {
		struct metis_dynamic_vip_args vip;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&vip, argp, sizeof(vip)))
			return -EFAULT;
		return metis_task_boost_cmd(vip.tid, 0, cmd);
	}

	case METIS_CMD_REQ_ASYNC_BINDER_LINK: {
		struct metis_dynamic_vip_args vip;
		int ret;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&vip, argp, sizeof(vip)))
			return -EFAULT;
		ret = metis_task_boost_cmd(vip.tid, vip.duration_ms, cmd);
		if (!ret) {
			pid_t boosted_tid = (vip.tid == 0) ? current->pid : vip.tid;

			mutex_lock(&metis_async_binder_mutex);
			metis_async_binder_tid = boosted_tid;
			mutex_unlock(&metis_async_binder_mutex);
		}
		return ret;
	}

	case METIS_CMD_RELEASE_ASYNC_BINDER_LINK: {
		pid_t ab_tid = 0;

		if (argp) {
			struct metis_dynamic_vip_args vip;

			if (!copy_from_user(&vip, argp, sizeof(vip)))
				ab_tid = vip.tid;
		}

		mutex_lock(&metis_async_binder_mutex);
		if (ab_tid <= 0)
			ab_tid = metis_async_binder_tid;
		metis_async_binder_tid = 0;
		mutex_unlock(&metis_async_binder_mutex);

		if (ab_tid <= 0)
			ab_tid = current->pid;

		return metis_task_boost_cmd(ab_tid, 0, cmd);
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
		return metis_task_boost_cmd(tb.tid, tb.boost_duration, cmd);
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
		enum fps target_fps = FPS60;

		if (!argp)
			return -EINVAL;
		if (copy_from_user(&fps_args, argp, sizeof(fps_args)))
			return -EFAULT;

		if (fps_args.fps > 0 && fps_args.fps <= 240) {
			spin_lock(&metis_fps_lock);
			metis_current_fps = fps_args.fps;
			spin_unlock(&metis_fps_lock);

			if (fps_args.fps >= 144)
				target_fps = FPS144;
			else if (fps_args.fps >= 120)
				target_fps = FPS120;
			else if (fps_args.fps >= 90)
				target_fps = FPS90;
			else if (fps_args.fps >= 60)
				target_fps = FPS60;
			else if (fps_args.fps >= 48)
				target_fps = FPS48;
			else if (fps_args.fps >= 30)
				target_fps = FPS30;

			sched_set_refresh_rate(target_fps);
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

static ssize_t uclamp_task_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
#ifdef CONFIG_UCLAMP_TASK
	struct task_struct *task;
	int tid = metis_uclamp_query_tid;
	unsigned int req_min = 0, req_max = 1024;
	unsigned int eff_min = 0, eff_max = 1024;

	if (tid <= 0)
		tid = current->pid;

	rcu_read_lock();
	task = find_task_by_vpid(tid);
	if (task) {
		get_task_struct(task);
		rcu_read_unlock();

		req_min = task->uclamp_req[UCLAMP_MIN].value;
		req_max = task->uclamp_req[UCLAMP_MAX].value;
		eff_min = uclamp_eff_value(task, UCLAMP_MIN);
		eff_max = uclamp_eff_value(task, UCLAMP_MAX);
		put_task_struct(task);

		return scnprintf(buf, PAGE_SIZE,
				 "tid=%d req_min=%u req_max=%u eff_min=%u eff_max=%u\n",
				 tid, req_min, req_max, eff_min, eff_max);
	}
	rcu_read_unlock();

	return scnprintf(buf, PAGE_SIZE, "tid=%d not found\n", tid);
#else
	return scnprintf(buf, PAGE_SIZE, "CONFIG_UCLAMP_TASK disabled\n");
#endif
}

static ssize_t uclamp_task_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
#ifdef CONFIG_UCLAMP_TASK
	int tid = 0, u_min = -2, u_max = -2;
	int num_args;
	struct task_struct *task;
	int ret = 0;

	num_args = sscanf(buf, "%d %d %d", &tid, &u_min, &u_max);
	if (num_args < 1)
		return -EINVAL;

	if (tid <= 0)
		return -EINVAL;

	metis_uclamp_query_tid = tid;

	if (num_args > 1) {
		rcu_read_lock();
		task = find_task_by_vpid(tid);
		if (!task) {
			rcu_read_unlock();
			return -ESRCH;
		}
		get_task_struct(task);
		rcu_read_unlock();

		if (!metis_task_authorized(task, 0)) {
			put_task_struct(task);
			return -EPERM;
		}

		ret = metis_apply_task_uclamp_values(task, u_min, u_max);
		put_task_struct(task);
		if (ret)
			return ret;
	}

	return count;
#else
	return -EOPNOTSUPP;
#endif
}
static DEVICE_ATTR_RW(uclamp_task);

static ssize_t metis_sf_tgid_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", metis_sf_tgid);
}

static ssize_t metis_sf_tgid_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	metis_sf_tgid = val;
	return count;
}
static DEVICE_ATTR_RW(metis_sf_tgid);

static ssize_t async_binder_auth_success_show(
	struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_async_binder_auth_success));
}
static DEVICE_ATTR_RO(async_binder_auth_success);

static ssize_t async_binder_auth_denied_show(
	struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&metis_async_binder_auth_denied));
}
static DEVICE_ATTR_RO(async_binder_auth_denied);

static ssize_t miui_home_uid_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", miui_home_uid);
}

static ssize_t miui_home_uid_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	miui_home_uid = val;
	return count;
}
static DEVICE_ATTR_RW(miui_home_uid);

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
	&dev_attr_metis_sf_tgid.attr,
	&dev_attr_miui_home_uid.attr,
	&dev_attr_async_binder_auth_success.attr,
	&dev_attr_async_binder_auth_denied.attr,
	&dev_attr_mi_boost_duration.attr,
	&dev_attr_boost_task.attr,
	&dev_attr_uclamp_task.attr,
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
			if (!(t_entry->task->flags & PF_EXITING)) {
				metis_apply_task_uclamp(t_entry->task, 0);
				if (t_entry->is_prime_boosted || t_entry->is_cluster_pinned)
					set_cpus_allowed_ptr(t_entry->task, cpu_possible_mask);
			}
		}
		if (t_entry->caller_task) {
			if (!(t_entry->caller_task->flags & PF_EXITING)) {
				metis_apply_task_uclamp(t_entry->caller_task, 0);
				if (t_entry->is_prime_boosted || t_entry->is_cluster_pinned)
					set_cpus_allowed_ptr(t_entry->caller_task, cpu_possible_mask);
			}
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
