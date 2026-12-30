// SPDX-License-Identifier: GPL-2.0-only
/*
 * ntsync.c - Kernel driver for NT synchronization primitives
 *
 * Adapted from Linux v6.14 drivers/misc/ntsync.c for 4.19.
 * Copyright (C) 2024 Elizabeth Figura <zfigura@codeweavers.com>
 */

#include <linux/anon_inodes.h>
#include <linux/compat.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <uapi/linux/ntsync.h>

#define NTSYNC_NAME	"ntsync"

enum ntsync_type {
	NTSYNC_TYPE_SEM,
	NTSYNC_TYPE_MUTEX,
	NTSYNC_TYPE_EVENT,
};

struct ntsync_device {
	/*
	 * Serializes all object state transitions and waiter lists inside a
	 * single NT instance (open("/dev/ntsync")), avoiding multi-object
	 * lock-ordering deadlocks on WAIT_ALL while keeping separate Wine
	 * prefixes completely independent.
	 */
	spinlock_t lock;
};

struct ntsync_obj {
	struct ntsync_device *dev;
	struct file *dev_file;
	enum ntsync_type type;

	struct list_head any_waiters;
	struct list_head all_waiters;

	union {
		struct {
			__u32 count;
			__u32 max;
		} sem;
		struct {
			__u32 count;
			__u32 owner;
			bool ownerdead;
		} mutex;
		struct {
			bool manual;
			bool signaled;
		} event;
	} u;
};

struct ntsync_q;

struct ntsync_q_entry {
	struct list_head node;
	struct ntsync_q *q;
	struct ntsync_obj *obj;
	__u32 index;
};

struct ntsync_q {
	struct task_struct *task;
	__u32 owner;
	int signaled;
	__u32 count;
	bool all;
	bool ownerdead;
	struct ntsync_q_entry entries[];
};

static bool ntsync_obj_is_signaled(const struct ntsync_obj *obj, __u32 owner)
{
	switch (obj->type) {
	case NTSYNC_TYPE_SEM:
		return obj->u.sem.count > 0;
	case NTSYNC_TYPE_MUTEX:
		if (obj->u.mutex.owner && obj->u.mutex.owner != owner)
			return false;
		return obj->u.mutex.count < UINT_MAX;
	case NTSYNC_TYPE_EVENT:
		return obj->u.event.signaled;
	}
	return false;
}

static bool ntsync_obj_acquire(struct ntsync_obj *obj, __u32 owner)
{
	bool ownerdead = false;

	switch (obj->type) {
	case NTSYNC_TYPE_SEM:
		obj->u.sem.count--;
		break;
	case NTSYNC_TYPE_MUTEX:
		if (obj->u.mutex.ownerdead) {
			obj->u.mutex.ownerdead = false;
			ownerdead = true;
		}
		obj->u.mutex.owner = owner;
		obj->u.mutex.count++;
		break;
	case NTSYNC_TYPE_EVENT:
		if (!obj->u.event.manual)
			obj->u.event.signaled = false;
		break;
	}
	return ownerdead;
}

static void ntsync_try_wake_all_obj(struct ntsync_obj *obj)
{
	struct ntsync_q_entry *entry;

	list_for_each_entry(entry, &obj->all_waiters, node) {
		struct ntsync_q *q = entry->q;
		bool can_wake = true;
		bool ownerdead = false;
		__u32 i;

		if (q->signaled != -1)
			continue;

		for (i = 0; i < q->count; i++) {
			if (!ntsync_obj_is_signaled(q->entries[i].obj, q->owner)) {
				can_wake = false;
				break;
			}
		}
		if (!can_wake)
			continue;

		for (i = 0; i < q->count; i++) {
			if (ntsync_obj_acquire(q->entries[i].obj, q->owner))
				ownerdead = true;
		}
		q->ownerdead = ownerdead;
		q->signaled = 0;
		wake_up_process(q->task);
	}
}

static void ntsync_try_wake_any_obj(struct ntsync_obj *obj)
{
	struct ntsync_q_entry *entry;

	list_for_each_entry(entry, &obj->any_waiters, node) {
		struct ntsync_q *q = entry->q;

		if (q->signaled != -1)
			continue;
		if (!ntsync_obj_is_signaled(obj, q->owner)) {
			if (obj->type == NTSYNC_TYPE_MUTEX)
				continue;
			break;
		}

		q->ownerdead = ntsync_obj_acquire(obj, q->owner);
		q->signaled = entry->index;
		wake_up_process(q->task);

		if (obj->type == NTSYNC_TYPE_SEM && !obj->u.sem.count)
			break;
		if (obj->type == NTSYNC_TYPE_MUTEX && obj->u.mutex.owner != q->owner)
			break;
		if (obj->type == NTSYNC_TYPE_EVENT && !obj->u.event.manual)
			break;
	}
}

static void ntsync_wake_obj(struct ntsync_obj *obj)
{
	ntsync_try_wake_all_obj(obj);
	ntsync_try_wake_any_obj(obj);
}

static int ntsync_sem_release(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	__u32 add, prev;
	int ret = 0;

	if (copy_from_user(&add, argp, sizeof(add)))
		return -EFAULT;

	spin_lock(&dev->lock);
	prev = obj->u.sem.count;
	if (add > obj->u.sem.max - obj->u.sem.count) {
		ret = -EOVERFLOW;
	} else {
		obj->u.sem.count += add;
		if (add)
			ntsync_wake_obj(obj);
	}
	spin_unlock(&dev->lock);

	if (!ret && copy_to_user(argp, &prev, sizeof(prev)))
		return -EFAULT;
	return ret;
}

static int ntsync_sem_read(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	struct ntsync_sem_args args;

	spin_lock(&dev->lock);
	args.count = obj->u.sem.count;
	args.max = obj->u.sem.max;
	spin_unlock(&dev->lock);

	if (copy_to_user(argp, &args, sizeof(args)))
		return -EFAULT;
	return 0;
}

static int ntsync_mutex_unlock(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	struct ntsync_mutex_args args;
	__u32 prev;
	int ret = 0;

	if (copy_from_user(&args, argp, sizeof(args)))
		return -EFAULT;
	if (!args.owner)
		return -EINVAL;

	spin_lock(&dev->lock);
	if (obj->u.mutex.owner != args.owner) {
		ret = -EPERM;
	} else {
		prev = obj->u.mutex.count;
		obj->u.mutex.count--;
		if (!obj->u.mutex.count) {
			obj->u.mutex.owner = 0;
			ntsync_wake_obj(obj);
		}
		args.count = prev;
	}
	spin_unlock(&dev->lock);

	if (!ret && copy_to_user(argp, &args, sizeof(args)))
		return -EFAULT;
	return ret;
}

static int ntsync_mutex_kill(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	__u32 owner;
	int ret = 0;

	if (copy_from_user(&owner, argp, sizeof(owner)))
		return -EFAULT;
	if (!owner)
		return -EINVAL;

	spin_lock(&dev->lock);
	if (obj->u.mutex.owner != owner) {
		ret = -EPERM;
	} else {
		obj->u.mutex.owner = 0;
		obj->u.mutex.count = 0;
		obj->u.mutex.ownerdead = true;
		ntsync_wake_obj(obj);
	}
	spin_unlock(&dev->lock);

	return ret;
}

static int ntsync_mutex_read(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	struct ntsync_mutex_args args;
	bool ownerdead;

	spin_lock(&dev->lock);
	args.owner = obj->u.mutex.owner;
	args.count = obj->u.mutex.count;
	ownerdead = obj->u.mutex.ownerdead;
	spin_unlock(&dev->lock);

	if (copy_to_user(argp, &args, sizeof(args)))
		return -EFAULT;
	return ownerdead ? -EOWNERDEAD : 0;
}

static int ntsync_event_set(struct ntsync_obj *obj, void __user *argp, bool pulse)
{
	struct ntsync_device *dev = obj->dev;
	__u32 prev;

	spin_lock(&dev->lock);
	prev = obj->u.event.signaled;
	obj->u.event.signaled = true;
	ntsync_wake_obj(obj);
	if (pulse)
		obj->u.event.signaled = false;
	spin_unlock(&dev->lock);

	if (copy_to_user(argp, &prev, sizeof(prev)))
		return -EFAULT;
	return 0;
}

static int ntsync_event_reset(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	__u32 prev;

	spin_lock(&dev->lock);
	prev = obj->u.event.signaled;
	obj->u.event.signaled = false;
	spin_unlock(&dev->lock);

	if (copy_to_user(argp, &prev, sizeof(prev)))
		return -EFAULT;
	return 0;
}

static int ntsync_event_read(struct ntsync_obj *obj, void __user *argp)
{
	struct ntsync_device *dev = obj->dev;
	struct ntsync_event_args args;

	spin_lock(&dev->lock);
	args.manual = obj->u.event.manual;
	args.signaled = obj->u.event.signaled;
	spin_unlock(&dev->lock);

	if (copy_to_user(argp, &args, sizeof(args)))
		return -EFAULT;
	return 0;
}

static int ntsync_obj_release(struct inode *inode, struct file *file)
{
	struct ntsync_obj *obj = file->private_data;

	fput(obj->dev_file);
	kfree(obj);
	return 0;
}

static long ntsync_obj_ioctl(struct file *file, unsigned int cmd,
			     unsigned long parm)
{
	struct ntsync_obj *obj = file->private_data;
	void __user *argp = (void __user *)parm;

	switch (obj->type) {
	case NTSYNC_TYPE_SEM:
		switch (cmd) {
		case NTSYNC_IOC_SEM_RELEASE:
			return ntsync_sem_release(obj, argp);
		case NTSYNC_IOC_SEM_READ:
			return ntsync_sem_read(obj, argp);
		}
		break;
	case NTSYNC_TYPE_MUTEX:
		switch (cmd) {
		case NTSYNC_IOC_MUTEX_UNLOCK:
			return ntsync_mutex_unlock(obj, argp);
		case NTSYNC_IOC_MUTEX_KILL:
			return ntsync_mutex_kill(obj, argp);
		case NTSYNC_IOC_MUTEX_READ:
			return ntsync_mutex_read(obj, argp);
		}
		break;
	case NTSYNC_TYPE_EVENT:
		switch (cmd) {
		case NTSYNC_IOC_EVENT_SET:
			return ntsync_event_set(obj, argp, false);
		case NTSYNC_IOC_EVENT_RESET:
			return ntsync_event_reset(obj, argp);
		case NTSYNC_IOC_EVENT_PULSE:
			return ntsync_event_set(obj, argp, true);
		case NTSYNC_IOC_EVENT_READ:
			return ntsync_event_read(obj, argp);
		}
		break;
	}
	return -ENOIOCTLCMD;
}

#ifdef CONFIG_COMPAT
static long ntsync_obj_compat_ioctl(struct file *file, unsigned int cmd,
				    unsigned long parm)
{
	return ntsync_obj_ioctl(file, cmd, (unsigned long)compat_ptr(parm));
}
#endif

static const struct file_operations ntsync_obj_fops = {
	.owner		= THIS_MODULE,
	.release	= ntsync_obj_release,
	.unlocked_ioctl	= ntsync_obj_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= ntsync_obj_compat_ioctl,
#endif
	.llseek		= no_llseek,
};

static struct ntsync_obj *ntsync_get_obj(struct ntsync_device *dev, int fd,
					 struct file **filep)
{
	struct file *file = fget(fd);
	struct ntsync_obj *obj;

	if (!file)
		return NULL;
	if (file->f_op != &ntsync_obj_fops) {
		fput(file);
		return NULL;
	}
	obj = file->private_data;
	if (obj->dev != dev) {
		fput(file);
		return NULL;
	}
	*filep = file;
	return obj;
}

static int ntsync_create_obj(struct file *dev_file, enum ntsync_type type,
			     const void *init_args)
{
	struct ntsync_obj *obj;
	int fd;

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	obj->dev = dev_file->private_data;
	obj->dev_file = get_file(dev_file);
	obj->type = type;
	INIT_LIST_HEAD(&obj->any_waiters);
	INIT_LIST_HEAD(&obj->all_waiters);

	switch (type) {
	case NTSYNC_TYPE_SEM: {
		const struct ntsync_sem_args *s = init_args;

		obj->u.sem.count = s->count;
		obj->u.sem.max = s->max;
		break;
	}
	case NTSYNC_TYPE_MUTEX: {
		const struct ntsync_mutex_args *m = init_args;

		obj->u.mutex.owner = m->owner;
		obj->u.mutex.count = m->count;
		break;
	}
	case NTSYNC_TYPE_EVENT: {
		const struct ntsync_event_args *e = init_args;

		obj->u.event.manual = !!e->manual;
		obj->u.event.signaled = !!e->signaled;
		break;
	}
	}

	fd = anon_inode_getfd("ntsync", &ntsync_obj_fops, obj,
			      O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		fput(obj->dev_file);
		kfree(obj);
	}
	return fd;
}

static int ntsync_wait(struct ntsync_device *dev, void __user *argp, bool all)
{
	struct ntsync_wait_args args;
	struct file *files[NTSYNC_MAX_WAIT_COUNT] = { NULL };
	struct file *alert_file = NULL;
	struct ntsync_obj *alert_obj = NULL;
	__u32 fds[NTSYNC_MAX_WAIT_COUNT];
	struct ntsync_q *q;
	ktime_t timeout, *timeout_ptr = NULL;
	clockid_t clock = CLOCK_MONOTONIC;
	__u32 i, j, total;
	int ret = 0;

	if (copy_from_user(&args, argp, sizeof(args)))
		return -EFAULT;
	if ((args.flags & ~NTSYNC_WAIT_REALTIME) || args.pad)
		return -EINVAL;
	if (args.count > NTSYNC_MAX_WAIT_COUNT)
		return -EINVAL;
	if (args.count &&
	    copy_from_user(fds, u64_to_user_ptr(args.objs),
			   args.count * sizeof(fds[0])))
		return -EFAULT;

	total = args.count + (args.alert ? 1 : 0);
	q = kzalloc(struct_size(q, entries, total), GFP_KERNEL);
	if (!q)
		return -ENOMEM;

	q->task = current;
	q->owner = args.owner;
	q->signaled = -1;
	q->count = args.count;
	q->all = all;

	for (i = 0; i < args.count; i++) {
		struct ntsync_obj *obj = ntsync_get_obj(dev, fds[i], &files[i]);

		if (!obj) {
			ret = -EINVAL;
			goto put_files;
		}
		if (obj->type == NTSYNC_TYPE_MUTEX && !args.owner) {
			i++;
			ret = -EINVAL;
			goto put_files;
		}
		if (all) {
			for (j = 0; j < i; j++) {
				if (q->entries[j].obj == obj) {
					i++;
					ret = -EINVAL;
					goto put_files;
				}
			}
		}
		q->entries[i].q = q;
		q->entries[i].obj = obj;
		q->entries[i].index = i;
	}

	if (args.alert) {
		alert_obj = ntsync_get_obj(dev, args.alert, &alert_file);
		if (!alert_obj || alert_obj->type != NTSYNC_TYPE_EVENT) {
			ret = -EINVAL;
			goto put_files;
		}
		if (all) {
			for (j = 0; j < args.count; j++) {
				if (q->entries[j].obj == alert_obj) {
					ret = -EINVAL;
					goto put_files;
				}
			}
		}
		q->entries[args.count].q = q;
		q->entries[args.count].obj = alert_obj;
		q->entries[args.count].index = args.count;
	}

	if (args.flags & NTSYNC_WAIT_REALTIME)
		clock = CLOCK_REALTIME;
	if (args.timeout != U64_MAX) {
		timeout = ns_to_ktime(args.timeout);
		timeout_ptr = &timeout;
	}

	spin_lock(&dev->lock);

	/* Check immediate readiness before sleeping. */
	if (all) {
		bool ready = args.count > 0;

		for (j = 0; j < args.count; j++) {
			if (!ntsync_obj_is_signaled(q->entries[j].obj, q->owner)) {
				ready = false;
				break;
			}
		}
		if (ready) {
			bool ownerdead = false;

			for (j = 0; j < args.count; j++) {
				if (ntsync_obj_acquire(q->entries[j].obj, q->owner))
					ownerdead = true;
			}
			q->ownerdead = ownerdead;
			q->signaled = 0;
		} else if (alert_obj &&
			   ntsync_obj_is_signaled(alert_obj, q->owner)) {
			q->ownerdead = ntsync_obj_acquire(alert_obj, q->owner);
			q->signaled = args.count;
		}
	} else {
		for (j = 0; j < total; j++) {
			if (ntsync_obj_is_signaled(q->entries[j].obj, q->owner)) {
				q->ownerdead = ntsync_obj_acquire(q->entries[j].obj,
								  q->owner);
				q->signaled = j;
				break;
			}
		}
	}

	if (q->signaled == -1 && timeout_ptr && !args.timeout) {
		spin_unlock(&dev->lock);
		ret = -ETIMEDOUT;
		goto put_files;
	}

	if (q->signaled == -1) {
		for (j = 0; j < args.count; j++) {
			struct list_head *head = all ?
				&q->entries[j].obj->all_waiters :
				&q->entries[j].obj->any_waiters;

			list_add_tail(&q->entries[j].node, head);
		}
		if (alert_obj)
			list_add_tail(&q->entries[args.count].node,
				      &alert_obj->any_waiters);

		while (q->signaled == -1) {
			set_current_state(TASK_INTERRUPTIBLE);
			if (q->signaled != -1)
				break;
			if (signal_pending(current)) {
				ret = -ERESTARTSYS;
				break;
			}
			spin_unlock(&dev->lock);
			if (!schedule_hrtimeout_range_clock(timeout_ptr, 0,
							    HRTIMER_MODE_ABS,
							    clock)) {
				spin_lock(&dev->lock);
				if (q->signaled == -1)
					ret = -ETIMEDOUT;
				break;
			}
			spin_lock(&dev->lock);
		}
		__set_current_state(TASK_RUNNING);

		for (j = 0; j < total; j++)
			list_del(&q->entries[j].node);
	}

	spin_unlock(&dev->lock);

	if (q->signaled >= 0) {
		args.index = q->signaled;
		if (copy_to_user(argp, &args, sizeof(args)))
			ret = -EFAULT;
		else
			ret = q->ownerdead ? -EOWNERDEAD : 0;
	}

put_files:
	if (alert_file)
		fput(alert_file);
	for (j = 0; j < i; j++)
		fput(files[j]);
	kfree(q);
	return ret;
}

static int ntsync_char_open(struct inode *inode, struct file *file)
{
	struct ntsync_device *dev;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	spin_lock_init(&dev->lock);
	file->private_data = dev;
	return nonseekable_open(inode, file);
}

static int ntsync_char_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static long ntsync_char_ioctl(struct file *file, unsigned int cmd,
			      unsigned long parm)
{
	struct ntsync_device *dev = file->private_data;
	void __user *argp = (void __user *)parm;

	switch (cmd) {
	case NTSYNC_IOC_CREATE_SEM: {
		struct ntsync_sem_args args;

		if (copy_from_user(&args, argp, sizeof(args)))
			return -EFAULT;
		if (args.count > args.max)
			return -EINVAL;
		return ntsync_create_obj(file, NTSYNC_TYPE_SEM, &args);
	}
	case NTSYNC_IOC_CREATE_MUTEX: {
		struct ntsync_mutex_args args;

		if (copy_from_user(&args, argp, sizeof(args)))
			return -EFAULT;
		if (!args.owner != !args.count)
			return -EINVAL;
		return ntsync_create_obj(file, NTSYNC_TYPE_MUTEX, &args);
	}
	case NTSYNC_IOC_CREATE_EVENT: {
		struct ntsync_event_args args;

		if (copy_from_user(&args, argp, sizeof(args)))
			return -EFAULT;
		return ntsync_create_obj(file, NTSYNC_TYPE_EVENT, &args);
	}
	case NTSYNC_IOC_WAIT_ANY:
		return ntsync_wait(dev, argp, false);
	case NTSYNC_IOC_WAIT_ALL:
		return ntsync_wait(dev, argp, true);
	default:
		return -ENOIOCTLCMD;
	}
}

#ifdef CONFIG_COMPAT
static long ntsync_char_compat_ioctl(struct file *file, unsigned int cmd,
				     unsigned long parm)
{
	return ntsync_char_ioctl(file, cmd, (unsigned long)compat_ptr(parm));
}
#endif

static const struct file_operations ntsync_fops = {
	.owner		= THIS_MODULE,
	.open		= ntsync_char_open,
	.release	= ntsync_char_release,
	.unlocked_ioctl	= ntsync_char_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= ntsync_char_compat_ioctl,
#endif
	.llseek		= no_llseek,
};

static struct miscdevice ntsync_misc = {
	.minor		= MISC_DYNAMIC_MINOR,
	.name		= NTSYNC_NAME,
	.fops		= &ntsync_fops,
	.mode		= 0666,
};

module_misc_device(ntsync_misc);

MODULE_AUTHOR("Elizabeth Figura <zfigura@codeweavers.com>");
MODULE_DESCRIPTION("Kernel driver for NT synchronization primitives");
MODULE_LICENSE("GPL");
