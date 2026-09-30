/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Xiaomi MI Game Turbo (MIGT) & Frame Latency Window (FLW) UAPI
 * Target Platform: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 * Kernel Base: Linux 4.19
 */

#ifndef _UAPI_LINUX_MIGT_H
#define _UAPI_LINUX_MIGT_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define MIGT_IOC_MAGIC              'T' /* 0x54 */

/*
 * 32-byte parameter struct pushed by SurfaceFlinger TurboSchedManager::setBufferCount()
 * Passed via ioctl(migt_fd, 0x40205409, &param)
 */
struct migt_buffer_param {
	__u64 pred_vsync_time_ns;   /* +0x00: Predicted vsync presentation deadline in ns */
	__u64 target_delta_ns;      /* +0x08: Frame interval budget in ns (e.g. 16,100,000 for 60Hz) */
	__s64 time_to_vsync_ns;     /* +0x10: pred_vsync_time_ns - current_monotonic_time_ns */
	__s32 buffer_count;         /* +0x18: Current queued SurfaceFlinger graphics buffers */
	__s32 flags;                /* +0x1C: Frame flags / operational rendering mode */
};

/*
 * 16-byte parameter struct for /dev/mi_group latency group management
 * Passed via ioctl(fd, 0x40105500..05, &data) from libmiui_runtime.so
 */
struct mi_group_data {
	__s32 data_type;            /* Action type: 0=Status, 1=Destroy, 2=Change */
	__s32 pid;                  /* Target process PID */
	__s32 val1;                 /* Target thread TID / UID / scene code */
	__s32 val2;                 /* Target FPS / auxiliary attribute */
};

/*
 * Raw Integer IOCTL Constants used directly by libboost.so and libturboschedmanager_ssi.so
 * Notice: Userspace passes these exact integer values in register w1.
 */
#define MIGT_CMD_XGF_NOTIFY_QUEUE   0x5401
#define MIGT_CMD_NOTIFY_VSYNC       0x5402
#define MIGT_CMD_FREQ_LIMIT_QUEUE   0x5404

/*
 * Standard Linux _IOC Command Encodings
 * _IO('T', 1) evaluates to 0x5401.
 * _IO('T', 2) evaluates to 0x5402.
 * _IO('T', 4) evaluates to 0x5404.
 * _IOW('T', 9, struct migt_buffer_param) evaluates to 0x40205409.
 */
#define MIGT_IOC_XGF_NOTIFY_QUEUE   _IO(MIGT_IOC_MAGIC, 1) /* 0x5401 */
#define MIGT_IOC_NOTIFY_VSYNC       _IO(MIGT_IOC_MAGIC, 2) /* 0x5402 */
#define MIGT_IOC_FREQ_LIMIT_QUEUE   _IO(MIGT_IOC_MAGIC, 4) /* 0x5404 */
#define MIGT_IOC_SET_BUFFER_COUNT   _IOW(MIGT_IOC_MAGIC, 9, struct migt_buffer_param) /* 0x40205409 */

/* Auxiliary MIGROUP IOCTL Commands ('U' = 0x55) */
#define MIGROUP_IOC_MAGIC           0x55
#define MIGROUP_IOC_APP_STATUS      _IOW(MIGROUP_IOC_MAGIC, 0, struct mi_group_data)
#define MIGROUP_IOC_CREATE_GROUP    _IOW(MIGROUP_IOC_MAGIC, 1, struct mi_group_data)
#define MIGROUP_IOC_DESTROY_GROUP   _IOW(MIGROUP_IOC_MAGIC, 2, struct mi_group_data)
#define MIGROUP_IOC_CHANGE_GROUP    _IOW(MIGROUP_IOC_MAGIC, 3, struct mi_group_data)
#define MIGROUP_IOC_FG_FPS_CHANGE   _IOW(MIGROUP_IOC_MAGIC, 4, struct mi_group_data)
#define MIGROUP_IOC_TASK_FPS_CHANGE _IOW(MIGROUP_IOC_MAGIC, 5, struct mi_group_data)

/* Auxiliary MIFRAME IOCTL Commands */
#define MIFRAME_IOC_VSYNC_TOUCH     _IOW(MIGROUP_IOC_MAGIC, 2, __u64)
#define MIFRAME_IOC_FPS_CHANGE      _IOW(MIGROUP_IOC_MAGIC, 3, struct mi_group_data)

#endif /* _UAPI_LINUX_MIGT_H */
