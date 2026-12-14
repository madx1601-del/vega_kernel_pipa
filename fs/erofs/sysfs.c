// SPDX-License-Identifier: GPL-2.0
/*
 * fs/erofs/sysfs.c
 *
 * Expose /sys/fs/erofs/features for Android/One UI EROFS feature detection.
 */

#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>

#include "internal.h"

static ssize_t features_show(struct kobject *kobj, struct kobj_attribute *attr,
			     char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%s\n",
#ifdef CONFIG_EROFS_FS_ZIP
			 "lz4 lz4hc"
#else
			 ""
#endif
	);
}
static struct kobj_attribute erofs_attr_features = __ATTR_RO(features);

static struct attribute *erofs_attrs[] = {
	&erofs_attr_features.attr,
	NULL,
};

static const struct attribute_group erofs_attr_group = {
	.attrs = erofs_attrs,
};

static struct kobject *erofs_root;

int __init erofs_init_sysfs(void)
{
	int err;

	erofs_root = kobject_create_and_add("erofs", fs_kobj);
	if (!erofs_root)
		return -ENOMEM;

	err = sysfs_create_group(erofs_root, &erofs_attr_group);
	if (err) {
		kobject_put(erofs_root);
		erofs_root = NULL;
	}
	return err;
}

void erofs_exit_sysfs(void)
{
	if (erofs_root) {
		sysfs_remove_group(erofs_root, &erofs_attr_group);
		kobject_put(erofs_root);
		erofs_root = NULL;
	}
}
