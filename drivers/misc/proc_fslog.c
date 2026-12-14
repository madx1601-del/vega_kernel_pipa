// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung /proc/fslog/{dlog_mm,dlog_efs,dlog_rmdir,dlog_etc,stlog} support
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

static int fslog_empty_show(struct seq_file *m, void *v)
{
	return 0;
}

static int fslog_open(struct inode *inode, struct file *file)
{
	return single_open(file, fslog_empty_show, NULL);
}

static const struct proc_ops fslog_fops = {
	.proc_open	= fslog_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init proc_fslog_init(void)
{
	struct proc_dir_entry *dir;

	dir = proc_mkdir("fslog", NULL);
	if (!dir)
		return -ENOMEM;

	proc_create("dlog_mm", 0440, dir, &fslog_fops);
	proc_create("dlog_efs", 0440, dir, &fslog_fops);
	proc_create("dlog_rmdir", 0440, dir, &fslog_fops);
	proc_create("dlog_etc", 0440, dir, &fslog_fops);
	proc_create("stlog", 0440, dir, &fslog_fops);
	return 0;
}
late_initcall(proc_fslog_init);
