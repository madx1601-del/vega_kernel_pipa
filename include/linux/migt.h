/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Xiaomi MI Game Turbo (MIGT) & Frame Latency Window (FLW) Internal Header
 * Target Platform: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 * Kernel Base: Linux 4.19
 */

#ifndef _LINUX_MIGT_H
#define _LINUX_MIGT_H

#include <uapi/linux/migt.h>

#ifdef CONFIG_METIS_DRIVER
extern bool migt_is_flw_enabled(void);
extern int migt_get_target_delta(void);
extern int migt_get_up_thresh_margin(void);
extern void migt_trigger_boost(int duration_ms, unsigned int floor_khz, unsigned int ceiling_khz);
#else
static inline bool migt_is_flw_enabled(void) { return false; }
static inline int migt_get_target_delta(void) { return 0; }
static inline int migt_get_up_thresh_margin(void) { return 0; }
static inline void migt_trigger_boost(int duration_ms, unsigned int floor_khz, unsigned int ceiling_khz) { }
#endif

#endif /* _LINUX_MIGT_H */
