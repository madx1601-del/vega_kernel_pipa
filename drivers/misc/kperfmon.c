// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung KPerfMon (/proc/kperfmon & /proc/perf_reserve) ring-buffer logger
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#define KPERFMON_BUF_SIZE	(512 * 1024)

static char *kperfmon_buf;
static size_t kperfmon_head;
static size_t kperfmon_len;
static DEFINE_MUTEX(kperfmon_lock);

static void kperfmon_append(const char *data, size_t count)
{
	size_t i;

	if (!kperfmon_buf || !count)
		return;

	mutex_lock(&kperfmon_lock);
	if (count >= KPERFMON_BUF_SIZE) {
		data += count - KPERFMON_BUF_SIZE;
		count = KPERFMON_BUF_SIZE;
		memcpy(kperfmon_buf, data, count);
		kperfmon_head = 0;
		kperfmon_len = KPERFMON_BUF_SIZE;
	} else {
		for (i = 0; i < count; i++) {
			size_t pos = (kperfmon_head + kperfmon_len) % KPERFMON_BUF_SIZE;

			kperfmon_buf[pos] = data[i];
			if (kperfmon_len < KPERFMON_BUF_SIZE)
				kperfmon_len++;
			else
				kperfmon_head = (kperfmon_head + 1) % KPERFMON_BUF_SIZE;
		}
	}
	mutex_unlock(&kperfmon_lock);
}

static ssize_t kperfmon_read(struct file *file, char __user *buf,
			     size_t count, loff_t *ppos)
{
	ssize_t ret;
	size_t avail, chunk1, chunk2;
	char *tmp;

	if (!kperfmon_buf)
		return 0;

	mutex_lock(&kperfmon_lock);
	if (*ppos >= kperfmon_len) {
		mutex_unlock(&kperfmon_lock);
		return 0;
	}

	avail = min(count, kperfmon_len - (size_t)*ppos);
	tmp = kmalloc(avail, GFP_KERNEL);
	if (!tmp) {
		mutex_unlock(&kperfmon_lock);
		return -ENOMEM;
	}

	chunk1 = min(avail, KPERFMON_BUF_SIZE - ((kperfmon_head + (size_t)*ppos) % KPERFMON_BUF_SIZE));
	memcpy(tmp, kperfmon_buf + ((kperfmon_head + (size_t)*ppos) % KPERFMON_BUF_SIZE), chunk1);
	chunk2 = avail - chunk1;
	if (chunk2)
		memcpy(tmp + chunk1, kperfmon_buf, chunk2);
	mutex_unlock(&kperfmon_lock);

	if (copy_to_user(buf, tmp, avail))
		ret = -EFAULT;
	else {
		*ppos += avail;
		ret = avail;
	}

	kfree(tmp);
	return ret;
}

static ssize_t kperfmon_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	char *kbuf;
	size_t len = min_t(size_t, count, 4096);

	kbuf = memdup_user(buf, len);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	kperfmon_append(kbuf, len);
	kfree(kbuf);
	return count;
}

static const struct proc_ops kperfmon_fops = {
	.proc_read	= kperfmon_read,
	.proc_write	= kperfmon_write,
	.proc_lseek	= default_llseek,
};

static int perf_reserve_show(struct seq_file *m, void *v)
{
	seq_puts(m, "0\n");
	return 0;
}

static int perf_reserve_open(struct inode *inode, struct file *file)
{
	return single_open(file, perf_reserve_show, NULL);
}

static const struct proc_ops perf_reserve_fops = {
	.proc_open	= perf_reserve_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init kperfmon_init(void)
{
	kperfmon_buf = vzalloc(KPERFMON_BUF_SIZE);
	if (!kperfmon_buf)
		return -ENOMEM;

	proc_create("kperfmon", 0660, NULL, &kperfmon_fops);
	proc_create("perf_reserve", 0444, NULL, &perf_reserve_fops);
	return 0;
}
late_initcall(kperfmon_init);
