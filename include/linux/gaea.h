/* SPDX-License-Identifier: GPL-2.0 */
/*
 * General Adaptive Energy & Capacity Architecture (GAEA)
 * Xiaomi Low-End / Constrained SoC Energy Scheduler Engine
 *
 * Cleanroom production-grade implementation for Linux 4.19 SM8250.
 * Incorporates fixes from ADVERSARIAL_GAEA_AUDIT_REPORT.md.
 *
 * Copyright (C) 2026 Cleanroom Systems Engineering Swarm
 */

#ifndef _LINUX_GAEA_H
#define _LINUX_GAEA_H

#include <linux/sched.h>
#include <linux/types.h>
#include <linux/cpumask.h>

#if IS_ENABLED(CONFIG_METIS_DRIVER)

/* Runtime sysfs tunables */
extern int mi_gaea_enable;
extern unsigned int gaea_silver_clamp;
extern unsigned int gaea_capacity_margin;
extern int gaea_ui_vip_enable;
extern int gaea_isolate_bg;

/* Core GAEA scheduler hooks */
bool gaea_is_active(void);
bool gaea_should_suppress_preemption(struct task_struct *curr, struct task_struct *next, u64 delta_exec);
unsigned long gaea_clamp_task_util(struct task_struct *p, unsigned long util);
int gaea_select_cpu_override(struct task_struct *p, int prev_cpu, int target_cpu);

#else /* !CONFIG_METIS_DRIVER */

#define mi_gaea_enable (0)
#define gaea_silver_clamp (280)
#define gaea_capacity_margin (1280)
#define gaea_ui_vip_enable (0)
#define gaea_isolate_bg (0)

static inline bool gaea_is_active(void)
{
	return false;
}

static inline bool gaea_should_suppress_preemption(struct task_struct *curr,
						   struct task_struct *next,
						   u64 delta_exec)
{
	return false;
}

static inline unsigned long gaea_clamp_task_util(struct task_struct *p,
						 unsigned long util)
{
	return util;
}

static inline int gaea_select_cpu_override(struct task_struct *p,
					   int prev_cpu,
					   int target_cpu)
{
	return target_cpu;
}

#endif /* CONFIG_METIS_DRIVER */

#endif /* _LINUX_GAEA_H */
