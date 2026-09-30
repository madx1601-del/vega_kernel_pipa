/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Xiaomi MIST (Memory Latency Intelligent Scaling & Tuning) & Devfreq Bridge
 * Target Architecture: Qualcomm Snapdragon 870 / SM8250 (Xiaomi Pad 6 / pipa)
 * Kernel Baseline: Linux 4.19
 *
 * Cleanroom implementation of Xiaomi MIST, GFLT & DFLT subsystem interfaces.
 * Incorporates all hardware conflict mitigations and safe stall ratio floors
 * validated against the Adversarial Audit Report.
 */

#ifndef _LINUX_MIST_H
#define _LINUX_MIST_H

#include <linux/types.h>
#include <linux/errno.h>

#define MIST_VERSION_STRING "1.0.0"
#define MIST_NUM_CLUSTERS 4

/*
 * Critical Hardware Safety Floor:
 * Modern out-of-order execution pipelines (Kryo 585 / Cortex-A77 / Cortex-A55)
 * exhibit baseline pipeline stall noise between 5% and 12% even under idle loads.
 * A threshold of 0% would permanently lock LPDDR5 to OPP 12 (10,437 MB/s),
 * dissipating 2.2W - 2.5W of continuous thermal power and choking the 7.0W passive
 * thermal envelope of pipa.
 * We strictly enforce a safe floor of >= 15% across all clusters.
 */
#define MIST_STALLRATIO_SAFE_FLOOR 15U

/* SM8250 CPU Cluster Indices */
#define MIST_CLUSTER_SILVER 0 /* Cortex-A55 Little cores (CPU 0-3) */
#define MIST_CLUSTER_GOLD_0 1 /* Cortex-A77 Big cores (CPU 4-5) */
#define MIST_CLUSTER_GOLD_1 2 /* Cortex-A77 Big cores (CPU 6) */
#define MIST_CLUSTER_PRIME  3 /* Cortex-A77 Prime core (CPU 7) */

struct mist_telemetry_stats {
	atomic64_t total_evaluations;
	atomic64_t boosts_triggered;
	atomic64_t boosts_rejected_floor;
};

#if IS_ENABLED(CONFIG_METIS_DRIVER)

/* Public API exported by drivers/misc/mist.c */
void mist_evaluate_frame_stall(unsigned int cluster_id, unsigned long stall_pct,
			       unsigned long inst_count);

bool mist_is_memlat_vote_enabled(void);
bool mist_is_gflt_enabled(void);
bool mist_is_gflt_debug(void);
bool mist_is_dflt_bw_enabled(void);
bool mist_is_dflt_lat_enabled(void);
bool mist_is_dflt_debug(void);

unsigned int mist_get_stallratio_thresh(unsigned int cluster_id);
bool mist_is_flt_cal_freq_enabled(unsigned int cluster_id);

uid_t mist_get_active_uid(void);
void mist_set_active_uid(uid_t uid);

void mist_devfreq_bw_boost(bool enable);
void mist_devfreq_bw_kick(void);
void mist_devfreq_bw_kick_max(unsigned int duration_ms);

#else /* !CONFIG_METIS_DRIVER */

static inline void mist_evaluate_frame_stall(unsigned int cluster_id,
					     unsigned long stall_pct,
					     unsigned long inst_count)
{
}

static inline bool mist_is_memlat_vote_enabled(void)
{
	return false;
}

static inline bool mist_is_gflt_enabled(void)
{
	return false;
}

static inline bool mist_is_gflt_debug(void)
{
	return false;
}

static inline bool mist_is_dflt_bw_enabled(void)
{
	return false;
}

static inline bool mist_is_dflt_lat_enabled(void)
{
	return false;
}

static inline bool mist_is_dflt_debug(void)
{
	return false;
}

static inline unsigned int mist_get_stallratio_thresh(unsigned int cluster_id)
{
	return MIST_STALLRATIO_SAFE_FLOOR;
}

static inline bool mist_is_flt_cal_freq_enabled(unsigned int cluster_id)
{
	return false;
}

static inline uid_t mist_get_active_uid(void)
{
	return 0;
}

static inline void mist_set_active_uid(uid_t uid)
{
}

static inline void mist_devfreq_bw_boost(bool enable)
{
}

static inline void mist_devfreq_bw_kick(void)
{
}

static inline void mist_devfreq_bw_kick_max(unsigned int duration_ms)
{
}

#endif /* CONFIG_METIS_DRIVER */

#endif /* _LINUX_MIST_H */
