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
#include <uapi/linux/metis.h>

#ifdef CONFIG_METIS_DRIVER
extern int metis_dev_minor;
extern int metis_link_dev_minor;
extern int migt_dev_minor;
extern int migt_reset_dev_minor;
extern bool is_metis_or_migt_inode(struct inode *inode);
#else
static inline bool is_metis_or_migt_inode(struct inode *inode) { return false; }
#endif

#endif /* _LINUX_METIS_H */
