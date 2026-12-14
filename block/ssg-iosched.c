// SPDX-License-Identifier: GPL-2.0
/*
 * block/ssg-iosched.c
 *
 * Samsung Simple-Guided (SSG) blk-mq I/O scheduler & blkio.ssg.* cgroup knobs.
 */

#include <linux/bio.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/compiler.h>
#include <linux/elevator.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "blk.h"
#include <linux/blk-cgroup.h>
#include "blk-mq.h"
#include "blk-mq-sched.h"

struct ssg_data {
	spinlock_t lock;
	struct list_head fifo_list[2];
	struct list_head dispatch;
	unsigned int starved;
	int writes_starved;
	int fifo_batch;
	unsigned int batching;
};

#ifdef CONFIG_BLK_CGROUP
struct ssg_blkcg {
	struct blkcg_policy_data cpd;
	s64 boost_on;
	s64 max_available_ratio;
};

static struct blkcg_policy blkcg_policy_ssg;

static struct ssg_blkcg *cpd_to_ssg_blkcg(struct blkcg_policy_data *cpd)
{
	return cpd ? container_of(cpd, struct ssg_blkcg, cpd) : NULL;
}

static struct ssg_blkcg *blkcg_to_ssg_blkcg(struct blkcg *blkcg)
{
	return cpd_to_ssg_blkcg(blkcg_to_cpd(blkcg, &blkcg_policy_ssg));
}

static struct blkcg_policy_data *ssg_cpd_alloc(gfp_t gfp)
{
	struct ssg_blkcg *sblkcg = kzalloc(sizeof(*sblkcg), gfp);

	if (!sblkcg)
		return NULL;
	sblkcg->boost_on = 0;
	sblkcg->max_available_ratio = 100;
	return &sblkcg->cpd;
}

static void ssg_cpd_init(struct blkcg_policy_data *cpd)
{
	struct ssg_blkcg *sblkcg = cpd_to_ssg_blkcg(cpd);

	if (sblkcg) {
		sblkcg->boost_on = 0;
		sblkcg->max_available_ratio = 100;
	}
}

static void ssg_cpd_free(struct blkcg_policy_data *cpd)
{
	kfree(cpd_to_ssg_blkcg(cpd));
}

static int ssg_boost_on_show(struct seq_file *sf, void *v)
{
	struct ssg_blkcg *sblkcg = blkcg_to_ssg_blkcg(css_to_blkcg(seq_css(sf)));

	seq_printf(sf, "%lld\n", sblkcg ? sblkcg->boost_on : 0LL);
	return 0;
}

static int ssg_boost_on_set(struct cgroup_subsys_state *css,
			    struct cftype *cftype, s64 val)
{
	struct blkcg *blkcg = css_to_blkcg(css);
	struct ssg_blkcg *sblkcg = blkcg_to_ssg_blkcg(blkcg);

	if (!sblkcg)
		return -EINVAL;

	spin_lock_irq(&blkcg->lock);
	sblkcg->boost_on = val;
	spin_unlock_irq(&blkcg->lock);
	return 0;
}

static int ssg_max_avail_ratio_show(struct seq_file *sf, void *v)
{
	struct ssg_blkcg *sblkcg = blkcg_to_ssg_blkcg(css_to_blkcg(seq_css(sf)));

	seq_printf(sf, "%lld\n", sblkcg ? sblkcg->max_available_ratio : 100LL);
	return 0;
}

static int ssg_max_avail_ratio_set(struct cgroup_subsys_state *css,
				   struct cftype *cftype, s64 val)
{
	struct blkcg *blkcg = css_to_blkcg(css);
	struct ssg_blkcg *sblkcg = blkcg_to_ssg_blkcg(blkcg);

	if (!sblkcg)
		return -EINVAL;

	spin_lock_irq(&blkcg->lock);
	sblkcg->max_available_ratio = val;
	spin_unlock_irq(&blkcg->lock);
	return 0;
}

static struct cftype ssg_blkcg_legacy_files[] = {
	{
		.name = "ssg.boost_on",
		.seq_show = ssg_boost_on_show,
		.write_s64 = ssg_boost_on_set,
	},
	{
		.name = "ssg.max_available_ratio",
		.seq_show = ssg_max_avail_ratio_show,
		.write_s64 = ssg_max_avail_ratio_set,
	},
	{ }
};

static struct cftype ssg_blkg_files[] = {
	{
		.name = "ssg.boost_on",
		.seq_show = ssg_boost_on_show,
		.write_s64 = ssg_boost_on_set,
	},
	{
		.name = "ssg.max_available_ratio",
		.seq_show = ssg_max_avail_ratio_show,
		.write_s64 = ssg_max_avail_ratio_set,
	},
	{ }
};

static struct blkcg_policy blkcg_policy_ssg = {
	.dfl_cftypes		= ssg_blkg_files,
	.legacy_cftypes		= ssg_blkcg_legacy_files,
	.cpd_alloc_fn		= ssg_cpd_alloc,
	.cpd_init_fn		= ssg_cpd_init,
	.cpd_free_fn		= ssg_cpd_free,
};
#endif /* CONFIG_BLK_CGROUP */

static void ssg_insert_requests(struct blk_mq_hw_ctx *hctx,
				struct list_head *list, bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *sd = q->elevator->elevator_data;

	spin_lock(&sd->lock);
	while (!list_empty(list)) {
		struct request *rq = list_first_entry(list, struct request,
						      queuelist);

		list_del_init(&rq->queuelist);
		if (blk_mq_sched_try_insert_merge(q, rq))
			continue;

		blk_mq_sched_request_inserted(rq);
		if (at_head || blk_rq_is_passthrough(rq)) {
			if (at_head)
				list_add(&rq->queuelist, &sd->dispatch);
			else
				list_add_tail(&rq->queuelist, &sd->dispatch);
		} else {
			list_add_tail(&rq->queuelist,
				      &sd->fifo_list[rq_data_dir(rq)]);
		}
	}
	spin_unlock(&sd->lock);
}

static struct request *ssg_dispatch_request(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *sd = hctx->queue->elevator->elevator_data;
	struct request *rq = NULL;
	int data_dir;

	spin_lock(&sd->lock);
	if (!list_empty(&sd->dispatch)) {
		rq = list_first_entry(&sd->dispatch, struct request, queuelist);
		list_del_init(&rq->queuelist);
		goto out;
	}

	if (!list_empty(&sd->fifo_list[READ]) &&
	    (list_empty(&sd->fifo_list[WRITE]) ||
	     sd->starved < sd->writes_starved)) {
		data_dir = READ;
		sd->starved++;
	} else if (!list_empty(&sd->fifo_list[WRITE])) {
		data_dir = WRITE;
		sd->starved = 0;
	} else if (!list_empty(&sd->fifo_list[READ])) {
		data_dir = READ;
		sd->starved = 0;
	} else {
		goto out;
	}

	rq = list_first_entry(&sd->fifo_list[data_dir], struct request,
			      queuelist);
	list_del_init(&rq->queuelist);
out:
	spin_unlock(&sd->lock);
	return rq;
}

static bool ssg_bio_merge(struct blk_mq_hw_ctx *hctx, struct bio *bio)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *sd = q->elevator->elevator_data;
	struct request *free = NULL;
	bool ret;

	spin_lock(&sd->lock);
	ret = blk_mq_sched_try_merge(q, bio, &free);
	spin_unlock(&sd->lock);

	if (free)
		blk_mq_free_request(free);

	return ret;
}

static bool ssg_has_work(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *sd = hctx->queue->elevator->elevator_data;

	return !list_empty_careful(&sd->dispatch) ||
	       !list_empty_careful(&sd->fifo_list[READ]) ||
	       !list_empty_careful(&sd->fifo_list[WRITE]);
}

static int ssg_init_queue(struct request_queue *q, struct elevator_type *e)
{
	struct ssg_data *sd;
	struct elevator_queue *eq;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	sd = kzalloc_node(sizeof(*sd), GFP_KERNEL, q->node);
	if (!sd) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}
	eq->elevator_data = sd;

	spin_lock_init(&sd->lock);
	INIT_LIST_HEAD(&sd->fifo_list[READ]);
	INIT_LIST_HEAD(&sd->fifo_list[WRITE]);
	INIT_LIST_HEAD(&sd->dispatch);
	sd->writes_starved = 2;
	sd->fifo_batch = 16;

	q->elevator = eq;
	return 0;
}

static void ssg_exit_queue(struct elevator_queue *e)
{
	struct ssg_data *sd = e->elevator_data;

	kfree(sd);
}

static struct elevator_type iosched_ssg = {
	.ops.mq = {
		.insert_requests	= ssg_insert_requests,
		.dispatch_request	= ssg_dispatch_request,
		.bio_merge		= ssg_bio_merge,
		.has_work		= ssg_has_work,
		.init_sched		= ssg_init_queue,
		.exit_sched		= ssg_exit_queue,
	},
	.uses_mq	= true,
	.elevator_name	= "ssg",
	.elevator_owner	= THIS_MODULE,
};

static int __init ssg_init(void)
{
	int ret;

#ifdef CONFIG_BLK_CGROUP
	ret = blkcg_policy_register(&blkcg_policy_ssg);
	if (ret)
		return ret;
#endif

	ret = elv_register(&iosched_ssg);
	if (ret) {
#ifdef CONFIG_BLK_CGROUP
		blkcg_policy_unregister(&blkcg_policy_ssg);
#endif
		return ret;
	}
	return 0;
}
module_init(ssg_init);

static void __exit ssg_exit(void)
{
	elv_unregister(&iosched_ssg);
#ifdef CONFIG_BLK_CGROUP
	blkcg_policy_unregister(&blkcg_policy_ssg);
#endif
}
module_exit(ssg_exit);

MODULE_DESCRIPTION("Samsung Simple-Guided (SSG) blk-mq I/O scheduler");
MODULE_LICENSE("GPL");
