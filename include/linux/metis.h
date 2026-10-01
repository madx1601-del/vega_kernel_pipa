/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Xiaomi Metis & TurboSched Internal Kernel Header
 * Target Platform: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 * Kernel Base: Linux 4.19
 */

#ifndef _LINUX_METIS_H
#define _LINUX_METIS_H

#include <linux/types.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/kernfs.h>
#include <linux/uidgid.h>
#include <linux/cred.h>
#include <linux/capability.h>
#include <uapi/linux/metis.h>

#ifndef AID_SYSTEM
#define AID_SYSTEM 1000
#endif

#if IS_ENABLED(CONFIG_METIS_DRIVER)
extern int metis_dev_minor;
extern int metis_link_dev_minor;
extern int mi_group_dev_minor;
extern int mi_frameload_dev_minor;
extern int migt_dev_minor;
extern int migt_reset_dev_minor;
extern bool is_metis_or_migt_inode(struct inode *inode);

static inline bool metis_is_authorized(void)
{
	kuid_t uid = current_euid();

	if (uid_eq(uid, GLOBAL_ROOT_UID) ||
	    uid_eq(uid, KUIDT_INIT(AID_SYSTEM)) ||
	    capable(CAP_SYS_NICE))
		return true;

	return false;
}

static inline void metis_set_kobj_params_system_gid(struct kobject *kobj)
{
	if (!kobj || !kobj->sd)
		return;

	kernfs_set_dir_system_gid(kobj->sd);
}
#else
static inline bool is_metis_or_migt_inode(struct inode *inode) { return false; }
static inline bool metis_is_authorized(void) { return false; }
static inline void metis_set_kobj_params_system_gid(struct kobject *kobj) {}
#endif

#endif /* _LINUX_METIS_H */
