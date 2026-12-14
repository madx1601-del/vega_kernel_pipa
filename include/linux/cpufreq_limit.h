/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_CPUFREQ_LIMIT_H
#define _LINUX_CPUFREQ_LIMIT_H

enum {
	DVFS_USER_ID = 0,
	DVFS_TOUCH_ID = 1,
	DVFS_FINGER_ID = 2,
	DVFS_ARG_ID = 3,
	DVFS_MAX_ID = 4,
};

#define CFLM_MAX_ITEM DVFS_MAX_ID

#ifdef CONFIG_CPUFREQ_LIMIT
int set_freq_limit(unsigned int id, int freq);
#else
static inline int set_freq_limit(unsigned int id, int freq)
{
	return 0;
}
#endif

#endif /* _LINUX_CPUFREQ_LIMIT_H */
