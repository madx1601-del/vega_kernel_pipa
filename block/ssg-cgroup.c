// SPDX-License-Identifier: GPL-2.0
/*
 *  Control Group of SamSung Generic I/O scheduler
 *
 *  Copyright (C) 2021 Changheun Lee <nanich.lee@samsung.com>
 *
 *  Adapted for Linux 4.19 (vega_kernel_pipa) with One UI 8 boost_on and
 *  RW max_available_ratio [30..100] support (s5e8855 model).
 */

#include <linux/blkdev.h>
#include <linux/blk-mq.h>

#include "blk-mq.h"
#include "blk-mq-tag.h"
#include "ssg.h"

static struct blkcg_policy ssg_blkcg_policy;

static inline struct ssg_blkcg *cpd_to_ssg_blkcg(struct blkcg_policy_data *cpd)
{
	return cpd ? container_of(cpd, struct ssg_blkcg, cpd) : NULL;
}

static inline struct ssg_blkcg *blkcg_to_ssg_blkcg(struct blkcg *blkcg)
{
	return cpd_to_ssg_blkcg(blkcg_to_cpd(blkcg, &ssg_blkcg_policy));
}

static inline struct ssg_blkg *pd_to_ssg_blkg(struct blkg_policy_data *pd)
{
	return pd ? container_of(pd, struct ssg_blkg, pd) : NULL;
}

static inline struct ssg_blkg *blkg_to_ssg_blkg(struct blkcg_gq *blkg)
{
	return pd_to_ssg_blkg(blkg_to_pd(blkg, &ssg_blkcg_policy));
}

static inline struct ssg_blkcg *css_to_ssg_blkcg(struct cgroup_subsys_state *css)
{
	return blkcg_to_ssg_blkcg(css_to_blkcg(css));
}

#define MIN_SCHED_TAGS		32
#define MIN_AVAILABLE_RATIO	30 /* note: max_async_write_ratio is 25% */
#define MAX_AVAILABLE_RATIO	100

static struct blkcg_policy_data *ssg_blkcg_cpd_alloc(gfp_t gfp)
{
	struct ssg_blkcg *ssg_blkcg;

	ssg_blkcg = kzalloc(sizeof(*ssg_blkcg), gfp);
	if (ZERO_OR_NULL_PTR(ssg_blkcg))
		return NULL;

	spin_lock_init(&ssg_blkcg->lock);
	ssg_blkcg->max_available_ratio = MAX_AVAILABLE_RATIO;
	ssg_blkcg->boost_on = false;

	return &ssg_blkcg->cpd;
}

static void ssg_blkcg_cpd_init(struct blkcg_policy_data *cpd)
{
	struct ssg_blkcg *ssg_blkcg = cpd_to_ssg_blkcg(cpd);

	if (!ssg_blkcg)
		return;

	ssg_blkcg->max_available_ratio = MAX_AVAILABLE_RATIO;
	ssg_blkcg->boost_on = false;
}

static void ssg_blkcg_cpd_free(struct blkcg_policy_data *cpd)
{
	struct ssg_blkcg *ssg_blkcg = cpd_to_ssg_blkcg(cpd);

	kfree(ssg_blkcg);
}

static void ssg_blkg_set_shallow_depth(struct blkcg_gq *blkg,
		struct blk_mq_tags *tags)
{
	unsigned int depth, map_nr;
	struct ssg_blkg *ssg_blkg;
	struct ssg_blkcg *ssg_blkcg;
	unsigned long flags;
	int ratio;

	if (!blkg || !tags)
		return;

	depth = tags->bitmap_tags.sb.depth;
	map_nr = tags->bitmap_tags.sb.map_nr;
	if (depth < MIN_SCHED_TAGS || !map_nr)
		return;

	ssg_blkg = blkg_to_ssg_blkg(blkg);
	if (!ssg_blkg)
		return;

	ssg_blkcg = blkcg_to_ssg_blkcg(blkg->blkcg);
	if (!ssg_blkcg)
		return;

	spin_lock_irqsave(&ssg_blkcg->lock, flags);
	ratio = ssg_blkcg->max_available_ratio;
	spin_unlock_irqrestore(&ssg_blkcg->lock, flags);

	WRITE_ONCE(ssg_blkg->max_available_rqs, depth * ratio / 100U);
	WRITE_ONCE(ssg_blkg->shallow_depth,
		max_t(unsigned int, 1,
		      READ_ONCE(ssg_blkg->max_available_rqs) / map_nr));
}

static struct blkg_policy_data *ssg_blkcg_pd_alloc(gfp_t gfp, int node)
{
	struct ssg_blkg *ssg_blkg;

	ssg_blkg = kzalloc_node(sizeof(*ssg_blkg), gfp, node);
	if (ZERO_OR_NULL_PTR(ssg_blkg))
		return NULL;

	return &ssg_blkg->pd;
}

static void ssg_blkcg_pd_init(struct blkg_policy_data *pd)
{
	struct ssg_blkg *ssg_blkg;
	struct blk_mq_hw_ctx *hctx;
	int i;

	ssg_blkg = pd_to_ssg_blkg(pd);
	if (!ssg_blkg)
		return;

	atomic_set(&ssg_blkg->current_rqs, 0);
	queue_for_each_hw_ctx(pd->blkg->q, hctx, i) {
		if (!hctx || !hctx->sched_tags)
			continue;
		ssg_blkg_set_shallow_depth(pd->blkg, hctx->sched_tags);
	}
}

static void ssg_blkcg_pd_free(struct blkg_policy_data *pd)
{
	struct ssg_blkg *ssg_blkg = pd_to_ssg_blkg(pd);

	kfree(ssg_blkg);
}

unsigned int ssg_blkcg_shallow_depth(struct request_queue *q)
{
	struct blkcg_gq *blkg;
	struct ssg_blkg *ssg_blkg;
	unsigned int shallow_depth = 0;

	rcu_read_lock();
	blkg = blkg_lookup(bio_blkcg(NULL), q);
	ssg_blkg = blkg_to_ssg_blkg(blkg);
	if (ssg_blkg) {
		int max_rqs = READ_ONCE(ssg_blkg->max_available_rqs);

		if (max_rqs > 0 &&
		    atomic_read(&ssg_blkg->current_rqs) >= max_rqs)
			shallow_depth = READ_ONCE(ssg_blkg->shallow_depth);
	}
	rcu_read_unlock();

	return shallow_depth;
}

void ssg_blkcg_depth_updated(struct blk_mq_hw_ctx *hctx)
{
	struct request_queue *q = hctx->queue;
	struct cgroup_subsys_state *pos_css;
	struct blkcg_gq *blkg;
	struct ssg_blkg *ssg_blkg;

	if (!hctx->sched_tags)
		return;

	rcu_read_lock();
	blkg_for_each_descendant_pre(blkg, pos_css, q->root_blkg) {
		ssg_blkg = blkg_to_ssg_blkg(blkg);
		if (!ssg_blkg)
			continue;

		atomic_set(&ssg_blkg->current_rqs, 0);
		ssg_blkg_set_shallow_depth(blkg, hctx->sched_tags);
	}
	rcu_read_unlock();
}

void ssg_blkcg_inc_rq(struct blkcg_gq *blkg)
{
	struct ssg_blkg *ssg_blkg = blkg_to_ssg_blkg(blkg);

	if (!ssg_blkg)
		return;

	atomic_inc(&ssg_blkg->current_rqs);
}

void ssg_blkcg_dec_rq(struct blkcg_gq *blkg)
{
	struct ssg_blkg *ssg_blkg = blkg_to_ssg_blkg(blkg);

	if (!ssg_blkg)
		return;

	atomic_dec(&ssg_blkg->current_rqs);
}

bool ssg_blkcg_check_boost(struct blkcg_gq *blkg)
{
	struct ssg_blkcg *ssg_blkcg;

	if (!blkg)
		return false;

	ssg_blkcg = blkcg_to_ssg_blkcg(blkg->blkcg);
	if (!ssg_blkcg)
		return false;

	return READ_ONCE(ssg_blkcg->boost_on);
}

bool ssg_blkcg_is_boosted(struct request_queue *q)
{
	struct blkcg_gq *blkg;
	bool boosted;

	rcu_read_lock();
	blkg = blkg_lookup(bio_blkcg(NULL), q);
	boosted = ssg_blkcg_check_boost(blkg);
	rcu_read_unlock();

	return boosted;
}

static int ssg_blkcg_show_max_available_ratio(struct seq_file *sf, void *v)
{
	struct ssg_blkcg *ssg_blkcg = css_to_ssg_blkcg(seq_css(sf));

	if (!ssg_blkcg)
		return -EINVAL;

	seq_printf(sf, "%d\n", READ_ONCE(ssg_blkcg->max_available_ratio));
	return 0;
}

static int ssg_blkcg_set_max_available_ratio(struct cgroup_subsys_state *css,
		struct cftype *cftype, u64 ratio)
{
	struct blkcg *blkcg = css_to_blkcg(css);
	struct ssg_blkcg *ssg_blkcg = blkcg_to_ssg_blkcg(blkcg);
	struct blkcg_gq *blkg;
	struct blk_mq_hw_ctx *hctx;
	unsigned long flags;
	int i;

	if (!ssg_blkcg)
		return -EINVAL;

	if (ratio < MIN_AVAILABLE_RATIO || ratio > MAX_AVAILABLE_RATIO)
		return -EINVAL;

	spin_lock_irqsave(&blkcg->lock, flags);
	WRITE_ONCE(ssg_blkcg->max_available_ratio, (int)ratio);
	hlist_for_each_entry(blkg, &blkcg->blkg_list, blkcg_node) {
		queue_for_each_hw_ctx(blkg->q, hctx, i) {
			if (!hctx || !hctx->sched_tags)
				continue;
			ssg_blkg_set_shallow_depth(blkg, hctx->sched_tags);
		}
	}
	spin_unlock_irqrestore(&blkcg->lock, flags);

	return 0;
}

static int ssg_blkcg_show_boost_on(struct seq_file *sf, void *v)
{
	struct ssg_blkcg *ssg_blkcg = css_to_ssg_blkcg(seq_css(sf));

	if (!ssg_blkcg)
		return -EINVAL;

	seq_printf(sf, "%d\n", READ_ONCE(ssg_blkcg->boost_on) ? 1 : 0);
	return 0;
}

static int ssg_blkcg_set_boost_on(struct cgroup_subsys_state *css,
		struct cftype *cftype, u64 boost_on)
{
	struct blkcg *blkcg = css_to_blkcg(css);
	struct ssg_blkcg *ssg_blkcg = blkcg_to_ssg_blkcg(blkcg);
	unsigned long flags;

	if (!ssg_blkcg)
		return -EINVAL;

	if (boost_on > 1)
		return -EINVAL;

	spin_lock_irqsave(&ssg_blkcg->lock, flags);
	WRITE_ONCE(ssg_blkcg->boost_on, !!boost_on);
	spin_unlock_irqrestore(&ssg_blkcg->lock, flags);

	return 0;
}

static struct cftype ssg_blkg_files[] = {
	{
		.name = "ssg.max_available_ratio",
		.flags = CFTYPE_NOT_ON_ROOT,
		.seq_show = ssg_blkcg_show_max_available_ratio,
		.write_u64 = ssg_blkcg_set_max_available_ratio,
	},
	{
		.name = "ssg.boost_on",
		.flags = CFTYPE_NOT_ON_ROOT,
		.seq_show = ssg_blkcg_show_boost_on,
		.write_u64 = ssg_blkcg_set_boost_on,
	},
	{} /* terminate */
};

static struct blkcg_policy ssg_blkcg_policy = {
	.legacy_cftypes	= ssg_blkg_files,

	.cpd_alloc_fn	= ssg_blkcg_cpd_alloc,
	.cpd_init_fn	= ssg_blkcg_cpd_init,
	.cpd_free_fn	= ssg_blkcg_cpd_free,

	.pd_alloc_fn	= ssg_blkcg_pd_alloc,
	.pd_init_fn	= ssg_blkcg_pd_init,
	.pd_free_fn	= ssg_blkcg_pd_free,
};

int ssg_blkcg_activate(struct request_queue *q)
{
	return blkcg_activate_policy(q, &ssg_blkcg_policy);
}

void ssg_blkcg_deactivate(struct request_queue *q)
{
	blkcg_deactivate_policy(q, &ssg_blkcg_policy);
}

int ssg_blkcg_init(void)
{
	return blkcg_policy_register(&ssg_blkcg_policy);
}

void ssg_blkcg_exit(void)
{
	blkcg_policy_unregister(&ssg_blkcg_policy);
}
