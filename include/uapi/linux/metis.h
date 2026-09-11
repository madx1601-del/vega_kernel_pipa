/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Linux kernel UAPI header for Qualcomm SM8250 /dev/metis Driver
 * Target Hardware: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 * Kernel Base: Linux 4.19
 */

#ifndef _UAPI_LINUX_METIS_H
#define _UAPI_LINUX_METIS_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define METIS_IOC_MAGIC 'U' /* 0x55 */

/*
 * Direct Integer Commands for /dev/metis (passed as raw command integer to
 * ioctl(fd, cmd, ...))
 * Referenced by Android userspace TurboSchedManager / RenderInspector
 */
#define METIS_CMD_GET_UI_TOKEN              0
#define METIS_CMD_UI_TOKEN_ALT              1
#define METIS_CMD_RELEASE_UI_TOKEN          3
#define METIS_CMD_RENDER_BOOST_4            4
#define METIS_CMD_FRAME_BOOST_TOKEN         6
#define METIS_CMD_SET_DYNAMIC_VIP           8
#define METIS_CMD_RELEASE_DYNAMIC_VIP       9
#define METIS_CMD_REQ_ASYNC_BINDER_LINK     10
#define METIS_CMD_RELEASE_ASYNC_BINDER_LINK 11
#define METIS_CMD_RENDER_BOOST_19           19
#define METIS_CMD_NOTIFY_ON_SCROLL          20
#define METIS_CMD_NOTIFY_STOP_SCROLL        21

/*
 * Direct Integer Commands for secondary device /dev/metis_link
 * Used by TurboSchedMonitorImpl link boost client
 */
#define METIS_LINK_IOCTL_SET_BOOST          3
#define METIS_LINK_IOCTL_CLEAN_BOOST        4

/*
 * Confirmed Decoded Ioctl Command Numbers (_IOC macro encoding)
 */

/* MiGroup Task & Latency Management (16-byte payload) */
/* 0x40105500 */
#define METIS_IOC_MIGROUP_APP_STATUS_CHANGE \
	_IOW(METIS_IOC_MAGIC, 0, struct metis_migroup_args)
/* 0x40105501 */
#define METIS_IOC_MIGROUP_CREATE_LATENCY_GRP \
	_IOW(METIS_IOC_MAGIC, 1, struct metis_migroup_args)
/* 0x40105502 */
#define METIS_IOC_MIGROUP_DESTROY_LATENCY_GRP \
	_IOW(METIS_IOC_MAGIC, 2, struct metis_migroup_args)
/* 0x40105503 */
#define METIS_IOC_MIGROUP_CHANGE_LATENCY_GRP \
	_IOW(METIS_IOC_MAGIC, 3, struct metis_migroup_args)
/* 0x40105504 */
#define METIS_IOC_MIGROUP_FG_APP_FPS_CHANGE \
	_IOW(METIS_IOC_MAGIC, 4, struct metis_migroup_args)
/* 0x40105505 */
#define METIS_IOC_MIGROUP_TASK_FPS_CHANGE \
	_IOW(METIS_IOC_MAGIC, 5, struct metis_migroup_args)

/* Frame & Touch Latency Boost */
/* 0x00005506 */
#define METIS_IOC_FRAME_BOOST_TOKEN \
	_IO(METIS_IOC_MAGIC, 6)
/* 0x40085502 */
#define METIS_IOC_MI_FRAME_VSYNC_TOUCH \
	_IOW(METIS_IOC_MAGIC, 2, struct metis_frame_fps_args)
/* 0x40085503 */
#define METIS_IOC_MI_FRAME_FPS_CHANGE \
	_IOW(METIS_IOC_MAGIC, 3, struct metis_frame_fps_args)

/* Task & Cluster Frequency / Affinity Boost */
/* 0x40085507 */
#define METIS_IOC_TASK_BOOST \
	_IOW(METIS_IOC_MAGIC, 7, struct metis_task_boost_args)
/* 0x4008550c */
#define METIS_IOC_CLUSTER_BOOST_START \
	_IOW(METIS_IOC_MAGIC, 12, struct metis_cluster_boost_args)
/* 0x4008550d */
#define METIS_IOC_CLUSTER_BOOST_END \
	_IOW(METIS_IOC_MAGIC, 13, struct metis_cluster_boost_args)

/* SurfaceFlinger Token Acquisition / Release */
/* 0x0000550f */
#define METIS_IOC_SF_GET_TOKEN \
	_IO(METIS_IOC_MAGIC, 15)
/* 0x00005511 */
#define METIS_IOC_SF_RELEASE_TOKEN \
	_IO(METIS_IOC_MAGIC, 17)

/*
 * Verified Subtype Enums
 */
enum metis_migroup_app_type {
	METIS_MIGROUP_APP_SYSTEM = 0,
	METIS_MIGROUP_APP_BACKGROUND = 1,
	METIS_MIGROUP_APP_FORE_POINT = 2,
	METIS_MIGROUP_APP_FORE_NOPOINT = 3,
	METIS_MIGROUP_APP_LATENCY_SENSITIVE = 4,
	METIS_MIGROUP_APP_MAX = 5,
};

enum metis_cluster_id {
	METIS_CLUSTER_SILVER = 0, /* CPUs 0-3 */
	METIS_CLUSTER_GOLD = 1,   /* CPUs 4-6 */
	METIS_CLUSTER_PRIME = 2,  /* CPU 7 */
	METIS_CLUSTER_MAX = 3,
};

/*
 * Confirmed Structure Layouts
 */

/*
 * struct metis_task_boost_args - 8 bytes
 * Used by: METIS_IOC_TASK_BOOST (0x40085507)
 */
struct metis_task_boost_args {
	__s32 tid;            /* Offset 0x00 (4 bytes): Target thread ID */
	__s32 boost_duration; /* Offset 0x04 (4 bytes): Duration (ms) */
};

/*
 * struct metis_cluster_boost_args - 8 bytes
 * Used by: METIS_IOC_CLUSTER_BOOST_START, METIS_IOC_CLUSTER_BOOST_END
 */
struct metis_cluster_boost_args {
	__s32 tid;        /* Offset 0x00 (4 bytes): Target TID (0=global) */
	__s32 cluster_id; /* Offset 0x04 (4 bytes): 0=Silver, 1=Gold, 2=Prime */
};

/*
 * struct metis_migroup_args - 16 bytes
 * Used by: METIS_IOC_MIGROUP_* (0x40105500 - 0x40105505)
 */
struct metis_migroup_args {
	__s32 op_type; /* Offset 0x00 (4 bytes): Subtype enum (0..4) */
	__s32 arg1;    /* Offset 0x04 (4 bytes): UID or TID */
	__s32 arg2;    /* Offset 0x08 (4 bytes): Latency level, group ID, FPS */
	__s32 arg3;    /* Offset 0x0c (4 bytes): Extra flags / aux parameter */
};

/*
 * struct metis_dynamic_vip_args - 8 bytes
 * Used by: METIS_CMD_SET_DYNAMIC_VIP (8), METIS_CMD_RELEASE_DYNAMIC_VIP (9)
 */
struct metis_dynamic_vip_args {
	__s32 tid;         /* Offset 0x00 (4 bytes): Target thread ID */
	__s32 duration_ms; /* Offset 0x04 (4 bytes): Duration in ms */
};

/*
 * struct metis_frame_fps_args - 8 bytes
 * Used by: METIS_IOC_MI_FRAME_FPS_CHANGE, METIS_IOC_MI_FRAME_VSYNC_TOUCH
 */
struct metis_frame_fps_args {
	__s32 fps;   /* Offset 0x00 (4 bytes): Target display frame rate */
	__s32 flags; /* Offset 0x04 (4 bytes): Mode / state flags */
};

#define metis_fps_args metis_frame_fps_args

#endif /* _UAPI_LINUX_METIS_H */
