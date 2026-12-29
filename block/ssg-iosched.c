// SPDX-License-Identifier: GPL-2.0
/*
 *  SamSung Generic I/O scheduler
 *  for the blk-mq scheduling framework
 *
 *  Copyright (C) 2021 Jisoo Oh <jisoo2146.oh@samsung.com>
 *  Copyright (C) 2021 Manjong Lee <mj0123.lee@samsung.com>
 *  Copyright (C) 2021 Changheun Lee <nanich.lee@samsung.com>
 *
 *  Adapted for Linux 4.19 (vega_kernel_pipa) with 3-lane BOOST dispatch
 *  (s5e8855 model) for One UI 8 blkio.ssg.{boost_on,max_available_ratio}.
 */
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/blkdev.h>
#include <linux/blk-mq.h>
#include <linux/elevator.h>
#include <linux/bio.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/compiler.h>
#include <linux/rbtree.h>
#include <linux/sbitmap.h>

#include "blk.h"
#include "blk-mq.h"
#include "blk-mq-debugfs.h"
#include "blk-mq-tag.h"
#include "blk-mq-sched.h"
#include "ssg.h"

#define MAX_ASYNC_WRITE_RQS	8

static const int read_expire = HZ / 2;		/* max time before a read is submitted. */
static const int write_expire = 5 * HZ;		/* ditto for writes, these limits are SOFT! */
static const int boost_expire = HZ / 2;		/* max time before a boost request is submitted. */
static const int max_write_starvation = 2;	/* max times reads can starve a write */
static const int max_normal_starvation = 2;	/* max times boosts can starve normal I/O */
static const int congestion_threshold = 90;	/* percentage of congestion threshold */
static const int max_tgroup_io_ratio = 50;	/* maximum service ratio for each thread group */
static const int max_async_write_ratio = 25;	/* maximum service ratio for async write */

static void init_ssg_rq_info(struct ssg_request_info *rq_info,
			     unsigned int depth)
{
	unsigned int i;

	if (!rq_info)
		return;

	for (i = 0; i < depth; i++) {
		rq_info[i].tgid = 0;
		rq_info[i].rq_type = RQ_TYPE_UNKNOWN;
		rq_info[i].blkg = NULL;
		rq_info[i].data_size = 0;
	}
}

static inline struct ssg_request_info *ssg_rq_info(struct ssg_data *ssg,
						   struct request *rq)
{
	if (unlikely(!ssg->rq_info || !rq))
		return NULL;

	if (unlikely(rq->internal_tag < 0 ||
		     (unsigned int)rq->internal_tag >= ssg->rq_info_depth))
		return NULL;

	return &ssg->rq_info[rq->internal_tag];
}

static inline int ssg_rq_type(struct ssg_data *ssg, struct request *rq)
{
	struct ssg_request_info *rqi = ssg_rq_info(ssg, rq);

	if (likely(rqi) && rqi->rq_type >= 0 && rqi->rq_type < NR_RQ_TYPES)
		return rqi->rq_type;

	return rq_data_dir(rq);
}

static inline struct rb_root *ssg_rb_root(struct ssg_data *ssg, int rq_type)
{
	return &ssg->sort_list[rq_type];
}

/*
 * get the request after `rq' in sector-sorted order
 */
static inline struct request *ssg_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	if (node)
		return rb_entry_rq(node);

	return NULL;
}

static void ssg_add_rq_rb(struct ssg_data *ssg, struct request *rq, int rq_type)
{
	elv_rb_add(ssg_rb_root(ssg, rq_type), rq);
}

static inline void ssg_del_rq_rb(struct ssg_data *ssg, struct request *rq,
				 int rq_type)
{
	if (ssg->next_rq[rq_type] == rq)
		ssg->next_rq[rq_type] = ssg_latter_request(rq);

	elv_rb_del(ssg_rb_root(ssg, rq_type), rq);
}

/*
 * remove rq from rbtree and fifo.
 */
static void ssg_remove_request(struct request_queue *q, struct request *rq)
{
	struct ssg_data *ssg = q->elevator->elevator_data;

	list_del_init(&rq->queuelist);

	/*
	 * We might not be on the rbtree, if we are doing an insert merge
	 */
	if (!RB_EMPTY_NODE(&rq->rb_node))
		ssg_del_rq_rb(ssg, rq, ssg_rq_type(ssg, rq));

	elv_rqhash_del(q, rq);
	if (q->last_merge == rq)
		q->last_merge = NULL;
}

static void ssg_request_merged(struct request_queue *q, struct request *req,
			       enum elv_merge type)
{
	struct ssg_data *ssg = q->elevator->elevator_data;
	int rq_type = ssg_rq_type(ssg, req);

	/*
	 * if the merge was a front merge, we need to reposition request
	 */
	if (type == ELEVATOR_FRONT_MERGE) {
		elv_rb_del(ssg_rb_root(ssg, rq_type), req);
		ssg_add_rq_rb(ssg, req, rq_type);
	}
}

static void ssg_merged_requests(struct request_queue *q, struct request *req,
				struct request *next)
{
	struct ssg_data *ssg = q->elevator->elevator_data;

	/*
	 * if next expires before rq, assign its expire time to rq
	 * and move into next position (next will be deleted) in fifo
	 */
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before((unsigned long)next->fifo_time,
				(unsigned long)req->fifo_time)) {
			if (ssg_rq_type(ssg, req) == ssg_rq_type(ssg, next))
				list_move(&req->queuelist, &next->queuelist);
			req->fifo_time = next->fifo_time;
		}
	}

	/*
	 * kill knowledge of next, this one is a goner
	 */
	ssg_remove_request(q, next);
}

/*
 * move an entry to dispatch queue
 */
static void ssg_move_request(struct ssg_data *ssg, struct request *rq)
{
	const int rq_type = ssg_rq_type(ssg, rq);

	ssg->next_rq[rq_type] = ssg_latter_request(rq);

	/*
	 * take it off the sort and fifo list
	 */
	ssg_remove_request(rq->q, rq);
}

/*
 * ssg_check_fifo returns 0 if there are no expired requests on the fifo,
 * 1 otherwise. Requires !list_empty(&ssg->fifo_list[rq_type])
 */
static inline int ssg_check_fifo(struct ssg_data *ssg, int rq_type)
{
	struct request *rq = rq_entry_fifo(ssg->fifo_list[rq_type].next);

	if (time_after_eq(jiffies, (unsigned long)rq->fifo_time))
		return 1;

	return 0;
}

static inline bool ssg_rq_needs_zone_check(struct request *rq, int rq_type)
{
	return blk_queue_is_zoned(rq->q) &&
	       (rq_type == RQ_TYPE_WRITE ||
		(rq_type == RQ_TYPE_BOOST && rq_data_dir(rq) == WRITE));
}

/*
 * For the specified lane, return the next request to dispatch
 * using arrival ordered lists.
 */
static struct request *ssg_fifo_request(struct ssg_data *ssg, int rq_type)
{
	struct request *rq;
	unsigned long flags;

	if (WARN_ON_ONCE(rq_type < 0 || rq_type >= NR_RQ_TYPES))
		return NULL;

	if (list_empty(&ssg->fifo_list[rq_type]))
		return NULL;

	rq = rq_entry_fifo(ssg->fifo_list[rq_type].next);
	if (!ssg_rq_needs_zone_check(rq, rq_type))
		return rq;

	spin_lock_irqsave(&ssg->zone_lock, flags);
	list_for_each_entry(rq, &ssg->fifo_list[rq_type], queuelist) {
		if (rq_data_dir(rq) == READ || blk_req_can_dispatch_to_zone(rq))
			goto out;
	}
	rq = NULL;
out:
	spin_unlock_irqrestore(&ssg->zone_lock, flags);

	return rq;
}

/*
 * For the specified lane, return the next request to dispatch
 * using sector position sorted lists.
 */
static struct request *ssg_next_request(struct ssg_data *ssg, int rq_type)
{
	struct request *rq;
	unsigned long flags;

	if (WARN_ON_ONCE(rq_type < 0 || rq_type >= NR_RQ_TYPES))
		return NULL;

	rq = ssg->next_rq[rq_type];
	if (!rq)
		return NULL;

	if (!ssg_rq_needs_zone_check(rq, rq_type))
		return rq;

	spin_lock_irqsave(&ssg->zone_lock, flags);
	while (rq) {
		if (rq_data_dir(rq) == READ || blk_req_can_dispatch_to_zone(rq))
			break;
		rq = ssg_latter_request(rq);
	}
	spin_unlock_irqrestore(&ssg->zone_lock, flags);

	return rq;
}

/*
 * ssg_dispatch_requests selects the best request according to
 * boost / read / write priority, anti-starvation, and expire time.
 */
static struct request *__ssg_dispatch_request(struct ssg_data *ssg)
{
	struct request *rq, *next_rq;
	bool reads, writes, boosts;
	int rq_type;

	if (!list_empty(&ssg->dispatch)) {
		rq = list_first_entry(&ssg->dispatch, struct request, queuelist);
		list_del_init(&rq->queuelist);
		goto done;
	}

	reads = !list_empty(&ssg->fifo_list[RQ_TYPE_READ]);
	writes = !list_empty(&ssg->fifo_list[RQ_TYPE_WRITE]);
	boosts = !list_empty(&ssg->fifo_list[RQ_TYPE_BOOST]);

	if (boosts) {
		BUG_ON(RB_EMPTY_ROOT(&ssg->sort_list[RQ_TYPE_BOOST]));

		if ((reads || writes) &&
		    (ssg->starved_normal++ >= ssg->max_normal_starvation))
			goto dispatch_normal;

		rq_type = RQ_TYPE_BOOST;
		goto dispatch_find_request;
	}

dispatch_normal:
	ssg->starved_normal = 0;

	if (reads) {
		BUG_ON(RB_EMPTY_ROOT(&ssg->sort_list[RQ_TYPE_READ]));

		if (ssg_fifo_request(ssg, RQ_TYPE_WRITE) &&
		    (ssg->starved_writes++ >= ssg->max_write_starvation))
			goto dispatch_writes;

		rq_type = RQ_TYPE_READ;
		goto dispatch_find_request;
	}

	if (writes) {
dispatch_writes:
		BUG_ON(RB_EMPTY_ROOT(&ssg->sort_list[RQ_TYPE_WRITE]));

		ssg->starved_writes = 0;
		rq_type = RQ_TYPE_WRITE;
		goto dispatch_find_request;
	}

	return NULL;

dispatch_find_request:
	next_rq = ssg_next_request(ssg, rq_type);
	if (ssg_check_fifo(ssg, rq_type) || !next_rq) {
		rq = ssg_fifo_request(ssg, rq_type);
	} else {
		rq = next_rq;
	}

	if (!rq) {
		if (rq_type == RQ_TYPE_BOOST && (reads || writes))
			goto dispatch_normal;
		return NULL;
	}

	ssg_move_request(ssg, rq);
done:
	blk_req_zone_write_lock(rq);
	rq->rq_flags |= RQF_STARTED;
	return rq;
}

static struct request *ssg_dispatch_request(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;
	struct request *rq;
	struct ssg_request_info *rqi;

	spin_lock(&ssg->lock);
	rq = __ssg_dispatch_request(ssg);
	spin_unlock(&ssg->lock);

	rqi = ssg_rq_info(ssg, rq);
	if (likely(rqi))
		rqi->data_size = blk_rq_bytes(rq);

	return rq;
}

static void ssg_set_shallow_depth(struct ssg_data *ssg,
				  struct blk_mq_tags *tags)
{
	unsigned int depth, map_nr;

	if (!tags)
		return;

	depth = tags->bitmap_tags.sb.depth;
	map_nr = tags->bitmap_tags.sb.map_nr;
	if (!depth || !map_nr)
		return;

	ssg->max_async_write_rqs = depth * max_async_write_ratio / 100U;
	ssg->max_async_write_rqs =
		min_t(int, ssg->max_async_write_rqs, MAX_ASYNC_WRITE_RQS);
	ssg->async_write_shallow_depth =
		max_t(unsigned int, ssg->max_async_write_rqs / map_nr, 1);

	ssg->max_tgroup_rqs = depth * max_tgroup_io_ratio / 100U;
	ssg->tgroup_shallow_depth =
		max_t(unsigned int, ssg->max_tgroup_rqs / map_nr, 1);
}

static void ssg_depth_updated(struct blk_mq_hw_ctx *hctx)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;
	struct blk_mq_tags *tags = hctx->sched_tags;
	struct ssg_request_info *new_info, *old_info;
	unsigned int depth;
	unsigned long flags;

	if (!tags)
		return;

	depth = tags->bitmap_tags.sb.depth;
	ssg->congestion_threshold_rqs = depth * congestion_threshold / 100U;

	new_info = kmalloc_array(depth, sizeof(*new_info), GFP_KERNEL);
	init_ssg_rq_info(new_info, depth);

	spin_lock_irqsave(&ssg->lock, flags);
	old_info = ssg->rq_info;
	ssg->rq_info = new_info;
	ssg->rq_info_depth = new_info ? depth : 0;
	spin_unlock_irqrestore(&ssg->lock, flags);

	kfree(old_info);

	ssg_set_shallow_depth(ssg, tags);
	sbitmap_queue_min_shallow_depth(&tags->bitmap_tags,
					ssg->async_write_shallow_depth);

	ssg_blkcg_depth_updated(hctx);
}

static inline bool ssg_op_is_async_write(unsigned int op)
{
	return (op & REQ_OP_MASK) == REQ_OP_WRITE && !op_is_sync(op);
}

static unsigned int ssg_async_write_shallow_depth(unsigned int op,
		struct blk_mq_alloc_data *data)
{
	struct ssg_data *ssg = data->q->elevator->elevator_data;

	if (!ssg_op_is_async_write(op))
		return 0;

	if (atomic_read(&ssg->async_write_rqs) < ssg->max_async_write_rqs)
		return 0;

	return ssg->async_write_shallow_depth;
}

static unsigned int ssg_tgroup_shallow_depth(struct blk_mq_alloc_data *data)
{
	struct ssg_data *ssg = data->q->elevator->elevator_data;
	pid_t tgid = task_tgid_nr(current->group_leader);
	unsigned int i, depth;
	int tgroup_rqs = 0;

	if (unlikely(!ssg->rq_info))
		return 0;

	depth = READ_ONCE(ssg->rq_info_depth);
	for (i = 0; i < depth; i++)
		if (tgid == READ_ONCE(ssg->rq_info[i].tgid))
			tgroup_rqs++;

	if (tgroup_rqs < ssg->max_tgroup_rqs)
		return 0;

	return ssg->tgroup_shallow_depth;
}

static void ssg_limit_depth(unsigned int op, struct blk_mq_alloc_data *data)
{
	struct ssg_data *ssg = data->q->elevator->elevator_data;
	unsigned int shallow_depth = ssg_blkcg_shallow_depth(data->q);

	shallow_depth = min_not_zero(shallow_depth,
				     ssg_async_write_shallow_depth(op, data));

	if (!ssg_blkcg_is_boosted(data->q) &&
	    atomic_read(&ssg->allocated_rqs) > ssg->congestion_threshold_rqs)
		shallow_depth = min_not_zero(shallow_depth,
					     ssg_tgroup_shallow_depth(data));

	data->shallow_depth = shallow_depth;
}

static int ssg_init_hctx(struct blk_mq_hw_ctx *hctx, unsigned int hctx_idx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;
	struct blk_mq_tags *tags = hctx->sched_tags;

	if (!tags)
		return 0;

	ssg_set_shallow_depth(ssg, tags);
	sbitmap_queue_min_shallow_depth(&tags->bitmap_tags,
					ssg->async_write_shallow_depth);

	return 0;
}

static void ssg_exit_queue(struct elevator_queue *e)
{
	struct ssg_data *ssg = e->elevator_data;
	int i;

	if (ssg->cg_active)
		ssg_blkcg_deactivate(ssg->queue);

	for (i = 0; i < NR_RQ_TYPES; i++)
		WARN_ON_ONCE(!list_empty(&ssg->fifo_list[i]));

	kfree(ssg->rq_info);
	kfree(ssg);
}

static int ssg_init_queue(struct request_queue *q, struct elevator_type *e)
{
	struct ssg_data *ssg;
	struct elevator_queue *eq;
	int i, ret;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	ssg = kzalloc_node(sizeof(*ssg), GFP_KERNEL, q->node);
	if (!ssg) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}
	eq->elevator_data = ssg;

	ssg->queue = q;
	for (i = 0; i < NR_RQ_TYPES; i++) {
		INIT_LIST_HEAD(&ssg->fifo_list[i]);
		ssg->sort_list[i] = RB_ROOT;
	}
	ssg->fifo_expire[RQ_TYPE_READ] = read_expire;
	ssg->fifo_expire[RQ_TYPE_WRITE] = write_expire;
	ssg->fifo_expire[RQ_TYPE_BOOST] = boost_expire;
	ssg->max_write_starvation = max_write_starvation;
	ssg->max_normal_starvation = max_normal_starvation;
	ssg->front_merges = 1;

	atomic_set(&ssg->allocated_rqs, 0);
	atomic_set(&ssg->async_write_rqs, 0);
	ssg->congestion_threshold_rqs =
		q->nr_requests * congestion_threshold / 100U;
	ssg->rq_info_depth = q->nr_requests;
	ssg->rq_info = kmalloc_array(ssg->rq_info_depth, sizeof(*ssg->rq_info),
				     GFP_KERNEL);
	if (ssg->rq_info)
		init_ssg_rq_info(ssg->rq_info, ssg->rq_info_depth);
	else
		ssg->rq_info_depth = 0;

	spin_lock_init(&ssg->lock);
	spin_lock_init(&ssg->zone_lock);
	INIT_LIST_HEAD(&ssg->dispatch);

	ret = ssg_blkcg_activate(q);
	if (ret) {
		pr_warn("ssg: failed to activate blkcg policy (%d)\n", ret);
		ssg->cg_active = false;
	} else {
		ssg->cg_active = true;
	}

	q->elevator = eq;
	return 0;
}

static int ssg_request_merge(struct request_queue *q, struct request **rq,
			     struct bio *bio)
{
	struct ssg_data *ssg = q->elevator->elevator_data;
	sector_t sector = bio_end_sector(bio);
	struct request *__rq;
	bool boosted;

	if (!ssg->front_merges)
		return ELEVATOR_NO_MERGE;

	rcu_read_lock();
	boosted = ssg_blkcg_check_boost(ssg_blkcg_lookup(q, bio));
	rcu_read_unlock();

	if (boosted)
		__rq = elv_rb_find(ssg_rb_root(ssg, RQ_TYPE_BOOST), sector);
	else
		__rq = elv_rb_find(ssg_rb_root(ssg, bio_data_dir(bio)), sector);

	if (!__rq)
		__rq = elv_rb_find(ssg_rb_root(ssg,
				boosted ? bio_data_dir(bio) : RQ_TYPE_BOOST),
				sector);

	if (__rq) {
		BUG_ON(sector != blk_rq_pos(__rq));

		if (elv_bio_merge_ok(__rq, bio)) {
			*rq = __rq;
			return ELEVATOR_FRONT_MERGE;
		}
	}

	return ELEVATOR_NO_MERGE;
}

static bool ssg_bio_merge(struct blk_mq_hw_ctx *hctx, struct bio *bio)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;
	struct request *free = NULL;
	bool ret;

	spin_lock(&ssg->lock);
	ret = blk_mq_sched_try_merge(q, bio, &free);
	spin_unlock(&ssg->lock);

	if (free)
		blk_mq_free_request(free);

	return ret;
}

static void ssg_insert_request(struct blk_mq_hw_ctx *hctx, struct request *rq,
			       bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;
	const int rq_type = ssg_rq_type(ssg, rq);

	blk_req_zone_write_unlock(rq);

	if (blk_mq_sched_try_insert_merge(q, rq))
		return;

	blk_mq_sched_request_inserted(rq);

	if (at_head || blk_rq_is_passthrough(rq)) {
		if (at_head)
			list_add(&rq->queuelist, &ssg->dispatch);
		else
			list_add_tail(&rq->queuelist, &ssg->dispatch);
	} else {
		ssg_add_rq_rb(ssg, rq, rq_type);

		if (rq_mergeable(rq)) {
			elv_rqhash_add(q, rq);
			if (!q->last_merge)
				q->last_merge = rq;
		}

		rq->fifo_time = jiffies + ssg->fifo_expire[rq_type];
		list_add_tail(&rq->queuelist, &ssg->fifo_list[rq_type]);
	}
}

static void ssg_insert_requests(struct blk_mq_hw_ctx *hctx,
				struct list_head *list, bool at_head)
{
	struct request_queue *q = hctx->queue;
	struct ssg_data *ssg = q->elevator->elevator_data;

	spin_lock(&ssg->lock);
	while (!list_empty(list)) {
		struct request *rq;

		rq = list_first_entry(list, struct request, queuelist);
		list_del_init(&rq->queuelist);
		ssg_insert_request(hctx, rq, at_head);
	}
	spin_unlock(&ssg->lock);
}

static void ssg_prepare_request(struct request *rq, struct bio *bio)
{
	struct ssg_data *ssg = rq->q->elevator->elevator_data;
	struct ssg_request_info *rqi;

	atomic_inc(&ssg->allocated_rqs);

	rqi = ssg_rq_info(ssg, rq);
	if (likely(rqi)) {
		struct blkcg_gq *blkg;

		rqi->tgid = task_tgid_nr(current->group_leader);
		rqi->rq_type = rq_data_dir(rq);
		rqi->blkg = NULL;

		rcu_read_lock();
		blkg = ssg_blkcg_lookup(rq->q, bio);
		if (blkg && blkg_try_get(blkg)) {
			rqi->blkg = blkg;
			ssg_blkcg_inc_rq(blkg);
			if (ssg_blkcg_check_boost(blkg))
				rqi->rq_type = RQ_TYPE_BOOST;
		}
		rcu_read_unlock();
	}

	if (ssg_op_is_async_write(rq->cmd_flags))
		atomic_inc(&ssg->async_write_rqs);
}

static void ssg_finish_request(struct request *rq)
{
	struct request_queue *q = rq->q;
	struct ssg_data *ssg = q->elevator->elevator_data;
	struct ssg_request_info *rqi;

	if (blk_queue_is_zoned(q)) {
		unsigned long flags;

		spin_lock_irqsave(&ssg->zone_lock, flags);
		blk_req_zone_write_unlock(rq);
		if (!list_empty(&ssg->fifo_list[RQ_TYPE_WRITE]) ||
		    !list_empty(&ssg->fifo_list[RQ_TYPE_BOOST])) {
			struct blk_mq_hw_ctx *hctx;

			hctx = blk_mq_map_queue(q, rq->mq_ctx->cpu);
			blk_mq_sched_mark_restart_hctx(hctx);
		}
		spin_unlock_irqrestore(&ssg->zone_lock, flags);
	}

	if (unlikely(!(rq->rq_flags & RQF_ELVPRIV)))
		return;

	atomic_dec(&ssg->allocated_rqs);

	rqi = ssg_rq_info(ssg, rq);
	if (likely(rqi)) {
		rqi->tgid = 0;
		rqi->rq_type = RQ_TYPE_UNKNOWN;
		if (rqi->blkg) {
			ssg_blkcg_dec_rq(rqi->blkg);
			blkg_put(rqi->blkg);
			rqi->blkg = NULL;
		}
	}

	if (ssg_op_is_async_write(rq->cmd_flags))
		atomic_dec(&ssg->async_write_rqs);
}

static bool ssg_has_work(struct blk_mq_hw_ctx *hctx)
{
	struct ssg_data *ssg = hctx->queue->elevator->elevator_data;

	return !list_empty_careful(&ssg->dispatch) ||
	       !list_empty_careful(&ssg->fifo_list[RQ_TYPE_READ]) ||
	       !list_empty_careful(&ssg->fifo_list[RQ_TYPE_WRITE]) ||
	       !list_empty_careful(&ssg->fifo_list[RQ_TYPE_BOOST]);
}

/*
 * sysfs parts below
 */
static ssize_t ssg_var_show(int var, char *page)
{
	return sprintf(page, "%d\n", var);
}

#define SHOW_FUNCTION(__FUNC, __VAR, __CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct ssg_data *ssg = e->elevator_data;			\
	int __data = __VAR;						\
	if (__CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return ssg_var_show(__data, (page));				\
}
SHOW_FUNCTION(ssg_read_expire_show, ssg->fifo_expire[RQ_TYPE_READ], 1);
SHOW_FUNCTION(ssg_write_expire_show, ssg->fifo_expire[RQ_TYPE_WRITE], 1);
SHOW_FUNCTION(ssg_boost_expire_show, ssg->fifo_expire[RQ_TYPE_BOOST], 1);
SHOW_FUNCTION(ssg_max_write_starvation_show, ssg->max_write_starvation, 0);
SHOW_FUNCTION(ssg_max_normal_starvation_show, ssg->max_normal_starvation, 0);
SHOW_FUNCTION(ssg_front_merges_show, ssg->front_merges, 0);
SHOW_FUNCTION(ssg_tgroup_shallow_depth_show, ssg->tgroup_shallow_depth, 0);
SHOW_FUNCTION(ssg_async_write_shallow_depth_show, ssg->async_write_shallow_depth, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page, size_t count)	\
{									\
	struct ssg_data *ssg = e->elevator_data;			\
	int __data = 0;							\
	if (kstrtoint(page, 10, &__data))				\
		return -EINVAL;						\
	if (__data < (MIN))						\
		__data = (MIN);						\
	else if (__data > (MAX))					\
		__data = (MAX);						\
	if (__CONV)							\
		*(__PTR) = msecs_to_jiffies(__data);			\
	else								\
		*(__PTR) = __data;					\
	return count;							\
}
STORE_FUNCTION(ssg_read_expire_store, &ssg->fifo_expire[RQ_TYPE_READ], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_write_expire_store, &ssg->fifo_expire[RQ_TYPE_WRITE], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_boost_expire_store, &ssg->fifo_expire[RQ_TYPE_BOOST], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_max_write_starvation_store, &ssg->max_write_starvation, 0, INT_MAX, 0);
STORE_FUNCTION(ssg_max_normal_starvation_store, &ssg->max_normal_starvation, 0, INT_MAX, 0);
STORE_FUNCTION(ssg_front_merges_store, &ssg->front_merges, 0, 1, 0);
#undef STORE_FUNCTION

#define SSG_ATTR(name) \
	__ATTR(name, 0644, ssg_##name##_show, ssg_##name##_store)

#define SSG_ATTR_RO(name) \
	__ATTR(name, 0444, ssg_##name##_show, NULL)

static struct elv_fs_entry ssg_attrs[] = {
	SSG_ATTR(read_expire),
	SSG_ATTR(write_expire),
	SSG_ATTR(boost_expire),
	SSG_ATTR(max_write_starvation),
	SSG_ATTR(max_normal_starvation),
	SSG_ATTR(front_merges),
	SSG_ATTR_RO(tgroup_shallow_depth),
	SSG_ATTR_RO(async_write_shallow_depth),
	__ATTR_NULL
};

#ifdef CONFIG_BLK_DEBUG_FS
#define SSG_DEBUGFS_DDIR_ATTRS(ddir, name)				\
static void *ssg_##name##_fifo_start(struct seq_file *m,		\
				     loff_t *pos)			\
	__acquires(&ssg->lock)						\
{									\
	struct request_queue *q = m->private;				\
	struct ssg_data *ssg = q->elevator->elevator_data;		\
									\
	spin_lock(&ssg->lock);						\
	return seq_list_start(&ssg->fifo_list[ddir], *pos);		\
}									\
									\
static void *ssg_##name##_fifo_next(struct seq_file *m, void *v,	\
				    loff_t *pos)			\
{									\
	struct request_queue *q = m->private;				\
	struct ssg_data *ssg = q->elevator->elevator_data;		\
									\
	return seq_list_next(v, &ssg->fifo_list[ddir], pos);		\
}									\
									\
static void ssg_##name##_fifo_stop(struct seq_file *m, void *v)		\
	__releases(&ssg->lock)						\
{									\
	struct request_queue *q = m->private;				\
	struct ssg_data *ssg = q->elevator->elevator_data;		\
									\
	spin_unlock(&ssg->lock);					\
}									\
									\
static const struct seq_operations ssg_##name##_fifo_seq_ops = {	\
	.start	= ssg_##name##_fifo_start,				\
	.next	= ssg_##name##_fifo_next,				\
	.stop	= ssg_##name##_fifo_stop,				\
	.show	= blk_mq_debugfs_rq_show,				\
};									\
									\
static int ssg_##name##_next_rq_show(void *data,			\
				     struct seq_file *m)		\
{									\
	struct request_queue *q = data;					\
	struct ssg_data *ssg = q->elevator->elevator_data;		\
	struct request *rq = ssg->next_rq[ddir];			\
									\
	if (rq)								\
		__blk_mq_debugfs_rq_show(m, rq);			\
	return 0;							\
}
SSG_DEBUGFS_DDIR_ATTRS(RQ_TYPE_READ, read)
SSG_DEBUGFS_DDIR_ATTRS(RQ_TYPE_WRITE, write)
SSG_DEBUGFS_DDIR_ATTRS(RQ_TYPE_BOOST, boost)
#undef SSG_DEBUGFS_DDIR_ATTRS

static int ssg_starved_writes_show(void *data, struct seq_file *m)
{
	struct request_queue *q = data;
	struct ssg_data *ssg = q->elevator->elevator_data;

	seq_printf(m, "%u\n", ssg->starved_writes);
	return 0;
}

static int ssg_starved_normal_show(void *data, struct seq_file *m)
{
	struct request_queue *q = data;
	struct ssg_data *ssg = q->elevator->elevator_data;

	seq_printf(m, "%u\n", ssg->starved_normal);
	return 0;
}

static void *ssg_dispatch_start(struct seq_file *m, loff_t *pos)
	__acquires(&ssg->lock)
{
	struct request_queue *q = m->private;
	struct ssg_data *ssg = q->elevator->elevator_data;

	spin_lock(&ssg->lock);
	return seq_list_start(&ssg->dispatch, *pos);
}

static void *ssg_dispatch_next(struct seq_file *m, void *v, loff_t *pos)
{
	struct request_queue *q = m->private;
	struct ssg_data *ssg = q->elevator->elevator_data;

	return seq_list_next(v, &ssg->dispatch, pos);
}

static void ssg_dispatch_stop(struct seq_file *m, void *v)
	__releases(&ssg->lock)
{
	struct request_queue *q = m->private;
	struct ssg_data *ssg = q->elevator->elevator_data;

	spin_unlock(&ssg->lock);
}

static const struct seq_operations ssg_dispatch_seq_ops = {
	.start	= ssg_dispatch_start,
	.next	= ssg_dispatch_next,
	.stop	= ssg_dispatch_stop,
	.show	= blk_mq_debugfs_rq_show,
};

#define SSG_IOSCHED_QUEUE_DDIR_ATTRS(name)						\
	{#name "_fifo_list", 0400, .seq_ops = &ssg_##name##_fifo_seq_ops},	\
	{#name "_next_rq", 0400, ssg_##name##_next_rq_show}
static const struct blk_mq_debugfs_attr ssg_queue_debugfs_attrs[] = {
	SSG_IOSCHED_QUEUE_DDIR_ATTRS(read),
	SSG_IOSCHED_QUEUE_DDIR_ATTRS(write),
	SSG_IOSCHED_QUEUE_DDIR_ATTRS(boost),
	{"starved_writes", 0400, ssg_starved_writes_show},
	{"starved_normal", 0400, ssg_starved_normal_show},
	{"dispatch", 0400, .seq_ops = &ssg_dispatch_seq_ops},
	{},
};
#undef SSG_IOSCHED_QUEUE_DDIR_ATTRS
#endif

static struct elevator_type ssg_iosched = {
	.ops.mq = {
		.insert_requests	= ssg_insert_requests,
		.dispatch_request	= ssg_dispatch_request,
		.prepare_request	= ssg_prepare_request,
		.finish_request		= ssg_finish_request,
		.next_request		= elv_rb_latter_request,
		.former_request		= elv_rb_former_request,
		.bio_merge		= ssg_bio_merge,
		.request_merge		= ssg_request_merge,
		.requests_merged	= ssg_merged_requests,
		.request_merged		= ssg_request_merged,
		.has_work		= ssg_has_work,
		.limit_depth		= ssg_limit_depth,
		.depth_updated		= ssg_depth_updated,
		.init_hctx		= ssg_init_hctx,
		.init_sched		= ssg_init_queue,
		.exit_sched		= ssg_exit_queue,
	},
	.uses_mq		= true,
#ifdef CONFIG_BLK_DEBUG_FS
	.queue_debugfs_attrs	= ssg_queue_debugfs_attrs,
#endif
	.elevator_attrs		= ssg_attrs,
	.elevator_name		= "ssg",
	.elevator_alias		= "ssg",
	.elevator_owner		= THIS_MODULE,
};
MODULE_ALIAS("ssg");

static int __init ssg_iosched_init(void)
{
	int ret;

	ret = elv_register(&ssg_iosched);
	if (ret)
		return ret;

	ret = ssg_blkcg_init();
	if (ret) {
		elv_unregister(&ssg_iosched);
		return ret;
	}

	return 0;
}

static void __exit ssg_iosched_exit(void)
{
	ssg_blkcg_exit();
	elv_unregister(&ssg_iosched);
}

module_init(ssg_iosched_init);
module_exit(ssg_iosched_exit);

MODULE_AUTHOR("Jisoo Oh");
MODULE_DESCRIPTION("SamSung Generic (SSG) blk-mq I/O scheduler");
MODULE_LICENSE("GPL");
