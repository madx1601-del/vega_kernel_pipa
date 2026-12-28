// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung CPUFreq Limit (cflm) compatibility driver for Linux 4.19 (SM8250 4:3:1)
 *
 * Exposes /sys/devices/system/cpu/cpufreq_limit/* and /sys/power/cpufreq_*
 * and enforces aggregated min/max frequency limits across policy0 (Little),
 * policy4 (Big), and policy7 (Prime) using CPUFREQ_POLICY_NOTIFIER.
 */

#define pr_fmt(fmt) "cpufreq_limit: " fmt

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpufreq_limit.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sysfs.h>

#define CFLM_MAX_FREQ_TABLE_LEN 64

/* SM8250 (pipa) 4:3:1 cluster layout */
#define LIT_CPU 0
#define BIG_CPU 4
#define PRIME_CPU 7

struct cflm_limit_item {
	int min;
	int max;
	ktime_t min_start;
	ktime_t max_start;
	u64 min_time_ms;
	u64 max_time_ms;
};

static DEFINE_MUTEX(cflm_mutex);
static struct kobject *cflm_kobj;

static struct cflm_limit_item cflm_items[DVFS_MAX_ID] = {
	[0 ... DVFS_MAX_ID - 1] = { .min = -1, .max = -1 },
};

static int cflm_min_limit = -1;
static int cflm_max_limit = -1;
static int cflm_over_limit = -1;
static int cflm_sched_boost_type;

static unsigned int cflm_table[CFLM_MAX_FREQ_TABLE_LEN];
static unsigned int cflm_table_len;
static bool cflm_table_ready;

static unsigned int lit_min, lit_max;
static unsigned int big_min, big_max;
static unsigned int prime_min, prime_max;

static int cflm_eff_min;
static int cflm_eff_max = INT_MAX;

static void cflm_init_tables(void)
{
	struct cpufreq_policy *pol_lit, *pol_big, *pol_prime;
	struct cpufreq_frequency_table *pos;
	unsigned int tmp[CFLM_MAX_FREQ_TABLE_LEN];
	unsigned int cnt = 0;
	int i, j;

	if (cflm_table_ready)
		return;

	pol_lit = cpufreq_cpu_get(LIT_CPU);
	if (pol_lit) {
		lit_min = pol_lit->cpuinfo.min_freq;
		lit_max = pol_lit->cpuinfo.max_freq;
		cpufreq_cpu_put(pol_lit);
	}

	pol_big = cpufreq_cpu_get(BIG_CPU);
	if (pol_big) {
		big_min = pol_big->cpuinfo.min_freq;
		big_max = pol_big->cpuinfo.max_freq;
		if (pol_big->freq_table) {
			cpufreq_for_each_valid_entry(pos, pol_big->freq_table) {
				if (cnt < CFLM_MAX_FREQ_TABLE_LEN)
					tmp[cnt++] = pos->frequency;
			}
		}
		cpufreq_cpu_put(pol_big);
	}

	pol_prime = cpufreq_cpu_get(PRIME_CPU);
	if (pol_prime) {
		prime_min = pol_prime->cpuinfo.min_freq;
		prime_max = pol_prime->cpuinfo.max_freq;
		if (pol_prime->freq_table) {
			cpufreq_for_each_valid_entry(pos, pol_prime->freq_table) {
				bool dup = false;

				for (i = 0; i < cnt; i++) {
					if (tmp[i] == pos->frequency) {
						dup = true;
						break;
					}
				}
				if (!dup && cnt < CFLM_MAX_FREQ_TABLE_LEN)
					tmp[cnt++] = pos->frequency;
			}
		}
		cpufreq_cpu_put(pol_prime);
	}

	/* Sort descending (Samsung cpufreq_table expects highest -> lowest) */
	for (i = 0; i < cnt; i++) {
		for (j = i + 1; j < cnt; j++) {
			if (tmp[j] > tmp[i]) {
				unsigned int t = tmp[i];

				tmp[i] = tmp[j];
				tmp[j] = t;
			}
		}
	}

	if (cnt > 0) {
		memcpy(cflm_table, tmp, cnt * sizeof(unsigned int));
		cflm_table_len = cnt;
		cflm_table_ready = true;
	}
}

static void cflm_update_stats_locked(unsigned int id, int new_min, int new_max)
{
	ktime_t now = ktime_get();
	struct cflm_limit_item *item = &cflm_items[id];

	if (new_min != item->min) {
		if (item->min > 0 && ktime_to_ns(item->min_start) > 0) {
			item->min_time_ms += ktime_to_ms(ktime_sub(now, item->min_start));
			item->min_start = ns_to_ktime(0);
		}
		item->min = new_min;
		if (new_min > 0)
			item->min_start = now;
	}

	if (new_max != item->max) {
		if (item->max > 0 && ktime_to_ns(item->max_start) > 0) {
			item->max_time_ms += ktime_to_ms(ktime_sub(now, item->max_start));
			item->max_start = ns_to_ktime(0);
		}
		item->max = new_max;
		if (new_max > 0)
			item->max_start = now;
	}
}

static void cflm_apply_locked(void)
{
	int eff_min = 0;
	int eff_max = INT_MAX;
	int i;
	int target_cpus[3] = { LIT_CPU, BIG_CPU, PRIME_CPU };

	for (i = 0; i < DVFS_MAX_ID; i++) {
		if (cflm_items[i].min > 0 && cflm_items[i].min > eff_min)
			eff_min = cflm_items[i].min;
		if (cflm_items[i].max > 0 && cflm_items[i].max < eff_max)
			eff_max = cflm_items[i].max;
	}

	if (cflm_over_limit > 0 && eff_max != INT_MAX && cflm_over_limit > eff_max) {
		/* over_limit acts as thermal ceiling bypass/override if lower/set */
		if (eff_min > eff_max && cflm_over_limit >= eff_min)
			eff_max = cflm_over_limit;
	} else if (cflm_over_limit > 0 && cflm_over_limit < eff_max) {
		eff_max = cflm_over_limit;
	}

	if (eff_min > eff_max)
		eff_min = eff_max;

	WRITE_ONCE(cflm_eff_min, eff_min);
	WRITE_ONCE(cflm_eff_max, eff_max);

	mutex_unlock(&cflm_mutex);
	get_online_cpus();
	for (i = 0; i < 3; i++) {
		if (cpu_online(target_cpus[i]))
			cpufreq_update_policy(target_cpus[i]);
	}
	put_online_cpus();
	mutex_lock(&cflm_mutex);
}

static void cflm_freq_decision_locked(unsigned int id, int min_freq, int max_freq)
{
	int new_min, new_max;

	if (id >= DVFS_MAX_ID)
		return;

	cflm_init_tables();

	new_min = (min_freq == 0) ? cflm_items[id].min : min_freq;
	new_max = (max_freq == 0) ? cflm_items[id].max : max_freq;

	cflm_update_stats_locked(id, new_min, new_max);
	cflm_apply_locked();
}

int set_freq_limit(unsigned int id, int freq)
{
	if (id >= DVFS_MAX_ID)
		return -EINVAL;

	mutex_lock(&cflm_mutex);
	cflm_freq_decision_locked(id, freq, 0);
	mutex_unlock(&cflm_mutex);
	return 0;
}
EXPORT_SYMBOL_GPL(set_freq_limit);

static unsigned int cflm_map_cluster_min(struct cpufreq_policy *policy, unsigned int virt_min)
{
	if (!virt_min)
		return policy->cpuinfo.min_freq;

	if (policy->cpu < BIG_CPU) {
		/* Little cluster scales proportionally relative to Big max */
		if (big_max > 0)
			return clamp_val((unsigned int)div_u64((u64)virt_min * policy->cpuinfo.max_freq, big_max),
					 policy->cpuinfo.min_freq, policy->cpuinfo.max_freq);
	}
	return clamp_val(virt_min, policy->cpuinfo.min_freq, policy->cpuinfo.max_freq);
}

static unsigned int cflm_map_cluster_max(struct cpufreq_policy *policy, int virt_max)
{
	if (virt_max <= 0 || virt_max == INT_MAX)
		return policy->cpuinfo.max_freq;

	if (policy->cpu < BIG_CPU) {
		if (big_max > 0 && (unsigned int)virt_max < big_max)
			return clamp_val((unsigned int)div_u64((u64)virt_max * policy->cpuinfo.max_freq, big_max),
					 policy->cpuinfo.min_freq, policy->cpuinfo.max_freq);
		return policy->cpuinfo.max_freq;
	}
	return clamp_val((unsigned int)virt_max, policy->cpuinfo.min_freq, policy->cpuinfo.max_freq);
}

static int cflm_cpufreq_notifier(struct notifier_block *nb, unsigned long val, void *data)
{
	struct cpufreq_policy *policy = data;
	unsigned int min_f, max_f;

	if (val != CPUFREQ_ADJUST)
		return NOTIFY_OK;

	min_f = cflm_map_cluster_min(policy, (unsigned int)READ_ONCE(cflm_eff_min));
	max_f = cflm_map_cluster_max(policy, READ_ONCE(cflm_eff_max));
	if (min_f > max_f)
		min_f = max_f;

	cpufreq_verify_within_limits(policy, min_f, max_f);
	return NOTIFY_OK;
}

static struct notifier_block cflm_nb = {
	.notifier_call = cflm_cpufreq_notifier,
};

static ssize_t cpufreq_min_limit_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", cflm_min_limit);
}

static ssize_t cpufreq_min_limit_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	mutex_lock(&cflm_mutex);
	cflm_min_limit = val;
	cflm_freq_decision_locked(DVFS_USER_ID, val, 0);
	mutex_unlock(&cflm_mutex);
	return count;
}

static ssize_t cpufreq_max_limit_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", cflm_max_limit);
}

static ssize_t cpufreq_max_limit_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	mutex_lock(&cflm_mutex);
	cflm_max_limit = val;
	cflm_freq_decision_locked(DVFS_USER_ID, 0, val);
	mutex_unlock(&cflm_mutex);
	return count;
}

static ssize_t cpufreq_table_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	ssize_t len = 0;
	unsigned int i;

	mutex_lock(&cflm_mutex);
	cflm_init_tables();
	for (i = 0; i < cflm_table_len; i++) {
		len += scnprintf(buf + len, PAGE_SIZE - len, "%u%s",
				 cflm_table[i],
				 (i + 1 < cflm_table_len) ? " " : "");
	}
	mutex_unlock(&cflm_mutex);
	if (len > 0)
		len += scnprintf(buf + len, PAGE_SIZE - len, "\n");
	return len;
}

static ssize_t over_limit_show(struct kobject *kobj,
			       struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", cflm_over_limit);
}

static ssize_t over_limit_store(struct kobject *kobj,
				struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	mutex_lock(&cflm_mutex);
	if (cflm_over_limit != val) {
		cflm_over_limit = val;
		cflm_apply_locked();
	}
	mutex_unlock(&cflm_mutex);
	return count;
}

static ssize_t limit_stat_show(struct kobject *kobj,
			       struct kobj_attribute *attr, char *buf)
{
	ssize_t len = 0;
	int i;

	mutex_lock(&cflm_mutex);
	for (i = 0; i < DVFS_MAX_ID; i++) {
		len += scnprintf(buf + len, PAGE_SIZE - len, "%llu %llu 0\n",
				 cflm_items[i].min_time_ms,
				 cflm_items[i].max_time_ms);
	}
	mutex_unlock(&cflm_mutex);
	return len;
}

static ssize_t info_show(struct kobject *kobj,
			 struct kobj_attribute *attr, char *buf)
{
	ssize_t len = 0;
	int i;

	mutex_lock(&cflm_mutex);
	cflm_init_tables();
	len += scnprintf(buf + len, PAGE_SIZE - len,
			 "real: silver(%u ~ %u), gold(%u ~ %u), prime(%u ~ %u)\n",
			 lit_min, lit_max, big_min, big_max, prime_min, prime_max);
	len += scnprintf(buf + len, PAGE_SIZE - len,
			 "effective: min(%d), max(%d), over_limit(%d)\n",
			 cflm_eff_min, cflm_eff_max, cflm_over_limit);
	for (i = 0; i < DVFS_MAX_ID; i++) {
		len += scnprintf(buf + len, PAGE_SIZE - len,
				 "requested: [%d] min(%d), max(%d)\n",
				 i, cflm_items[i].min, cflm_items[i].max);
	}
	mutex_unlock(&cflm_mutex);
	return len;
}

static ssize_t sched_boost_type_show(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", cflm_sched_boost_type);
}

static ssize_t sched_boost_type_store(struct kobject *kobj,
				      struct kobj_attribute *attr,
				      const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	cflm_sched_boost_type = val;
	return count;
}

static struct kobj_attribute cpufreq_min_limit_attr = __ATTR_RW(cpufreq_min_limit);
static struct kobj_attribute cpufreq_max_limit_attr = __ATTR_RW(cpufreq_max_limit);
static struct kobj_attribute cpufreq_table_attr = __ATTR_RO(cpufreq_table);
static struct kobj_attribute over_limit_attr = __ATTR_RW(over_limit);
static struct kobj_attribute limit_stat_attr = __ATTR_RO(limit_stat);
static struct kobj_attribute info_attr = __ATTR_RO(info);
static struct kobj_attribute sched_boost_type_attr = __ATTR_RW(sched_boost_type);

static struct attribute *cflm_attrs[] = {
	&cpufreq_min_limit_attr.attr,
	&cpufreq_max_limit_attr.attr,
	&cpufreq_table_attr.attr,
	&over_limit_attr.attr,
	&limit_stat_attr.attr,
	&info_attr.attr,
	&sched_boost_type_attr.attr,
	NULL,
};

static const struct attribute_group cflm_attr_group = {
	.attrs = cflm_attrs,
};

static struct attribute *cflm_power_attrs[] = {
	&cpufreq_min_limit_attr.attr,
	&cpufreq_max_limit_attr.attr,
	&cpufreq_table_attr.attr,
	NULL,
};

static const struct attribute_group cflm_power_attr_group = {
	.attrs = cflm_power_attrs,
};

static int __init cpufreq_limit_init(void)
{
	int ret;

	cpufreq_register_notifier(&cflm_nb, CPUFREQ_POLICY_NOTIFIER);

	if (cpu_subsys.dev_root) {
		cflm_kobj = kobject_create_and_add("cpufreq_limit",
						   &cpu_subsys.dev_root->kobj);
		if (cflm_kobj) {
			ret = sysfs_create_group(cflm_kobj, &cflm_attr_group);
			if (ret)
				pr_err("failed to create cflm sysfs group: %d\n", ret);
		}
	}

	if (power_kobj) {
		ret = sysfs_create_group(power_kobj, &cflm_power_attr_group);
		if (ret)
			pr_warn("failed to create /sys/power cpufreq attrs: %d\n", ret);
	}

	return 0;
}
late_initcall(cpufreq_limit_init);
