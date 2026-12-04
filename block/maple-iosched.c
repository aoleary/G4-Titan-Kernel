/*
 * Maple I/O Scheduler
 * Based on Zen and SIO.
 *
 * Copyright (C) 2016 Joe Maples <joe@frap129.org>
 *           (C) 2012 Brandon Berhent <bbedward@gmail.com
 *           (C) 2012 Miguel Boton <mboton@gmail.com>
 *
 * Maple is a FIFO scheduler with separate read / sync-write / async-write
 * queues, tuned for interactive (UI) workloads on flash storage:
 *
 *  - Reads are always served first. Every read is "sync" in the block
 *    layer, so one read queue is all that is needed.
 *  - Writes are split into sync writes (fsync, journal, metadata) and async
 *    writes (background writeback). Sync writes are served first, because
 *    something is usually blocked waiting on them; async writeback is served
 *    last.
 *  - Writes are protected from starvation in two ways: a read-streak limit
 *    (writes_starved) and per-queue deadlines that are checked every
 *    fifo_batch dispatches.
 *  - While the screen is off the starvation limit drops to
 *    suspend_starved_limit so pending writes get flushed sooner.
 */
#include <linux/blkdev.h>
#include <linux/elevator.h>
#include <linux/bio.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/state_notifier.h>

/* Request classes, in the order they are served when nothing is starved */
enum {
	MAPLE_READ,		/* all reads */
	MAPLE_SYNC_WRITE,	/* sync, metadata and prio writes */
	MAPLE_ASYNC_WRITE,	/* background writeback, discards */
	MAPLE_NR_CLASSES
};

/* Tunable defaults. Times are in ms and converted to jiffies at init. */
#define DEF_SYNC_READ_EXPIRE		200	/* soft deadline for reads */
#define DEF_SYNC_WRITE_EXPIRE		500	/* soft deadline for sync writes */
#define DEF_ASYNC_WRITE_EXPIRE		800	/* soft deadline for async writes */
#define DEF_FIFO_BATCH			8	/* dispatches between deadline checks */
#define DEF_WRITES_STARVED		3	/* max reads served ahead of pending writes */
#define DEF_SUSPEND_STARVED_LIMIT	1	/* same, while the screen is off */

static const int write_first_order[MAPLE_NR_CLASSES] = {
	MAPLE_SYNC_WRITE, MAPLE_ASYNC_WRITE, MAPLE_READ
};
static const int read_first_order[MAPLE_NR_CLASSES] = {
	MAPLE_READ, MAPLE_SYNC_WRITE, MAPLE_ASYNC_WRITE
};

/* Elevator data */
struct maple_data {
	/* Request queues, one per class */
	struct list_head fifo_list[MAPLE_NR_CLASSES];

	/* Attributes */
	unsigned int batched;
	unsigned int starved;

	/* Settings (fifo_expire is in jiffies) */
	int fifo_expire[MAPLE_NR_CLASSES];
	int fifo_batch;
	int writes_starved;
	int suspend_starved_limit;
};

static inline struct maple_data *
maple_get_data(struct request_queue *q)
{
	return q->elevator->elevator_data;
}

static inline int maple_class(struct request *rq)
{
	if (!rq_data_dir(rq))
		return MAPLE_READ;
	if (rq_is_sync(rq) || (rq->cmd_flags & (REQ_META | REQ_PRIO)))
		return MAPLE_SYNC_WRITE;
	return MAPLE_ASYNC_WRITE;
}

static void
maple_merged_requests(struct request_queue *q, struct request *rq,
		      struct request *next)
{
	/*
	 * If next expires before rq, assign its expire time to rq and move
	 * it into next's position (next will be deleted) in the fifo.
	 * Only done within one queue so a request never changes list.
	 */
	if (!list_empty(&rq->queuelist) && !list_empty(&next->queuelist) &&
	    maple_class(rq) == maple_class(next) &&
	    time_before(rq_fifo_time(next), rq_fifo_time(rq))) {
		list_move(&rq->queuelist, &next->queuelist);
		rq_set_fifo_time(rq, rq_fifo_time(next));
	}

	/* Delete next request */
	rq_fifo_clear(next);
}

static void
maple_add_request(struct request_queue *q, struct request *rq)
{
	struct maple_data *mdata = maple_get_data(q);
	const int cls = maple_class(rq);

	rq_set_fifo_time(rq, jiffies + mdata->fifo_expire[cls]);
	list_add_tail(&rq->queuelist, &mdata->fifo_list[cls]);
}

/* Head of a queue if its deadline has passed, else NULL */
static struct request *
maple_expired_request(struct maple_data *mdata, int cls)
{
	struct list_head *list = &mdata->fifo_list[cls];
	struct request *rq;

	if (list_empty(list))
		return NULL;

	rq = rq_entry_fifo(list->next);
	if (time_after_eq(jiffies, rq_fifo_time(rq)))
		return rq;

	return NULL;
}

/* Oldest expired request of the two write queues */
static struct request *
maple_expired_write(struct maple_data *mdata)
{
	struct request *sw = maple_expired_request(mdata, MAPLE_SYNC_WRITE);
	struct request *aw = maple_expired_request(mdata, MAPLE_ASYNC_WRITE);

	if (sw && aw)
		return time_before(rq_fifo_time(aw), rq_fifo_time(sw)) ? aw : sw;

	return sw ? sw : aw;
}

static inline unsigned int
maple_starvation_limit(struct maple_data *mdata)
{
	if (state_suspended)
		return mdata->suspend_starved_limit;

	return mdata->writes_starved;
}

static inline void
maple_dispatch_request(struct maple_data *mdata, struct request *rq)
{
	/*
	 * Remove the request from the fifo list
	 * and dispatch it.
	 */
	rq_fifo_clear(rq);
	elv_dispatch_add_tail(rq->q, rq);

	if (rq_data_dir(rq)) {
		mdata->starved = 0;
	} else {
		if (!list_empty(&mdata->fifo_list[MAPLE_SYNC_WRITE]) ||
		    !list_empty(&mdata->fifo_list[MAPLE_ASYNC_WRITE]))
			mdata->starved++;
	}
}

static int maple_dispatch_requests(struct request_queue *q, int force)
{
	struct maple_data *mdata = maple_get_data(q);
	struct request *rq = NULL;
	const bool force_write = mdata->starved >= maple_starvation_limit(mdata);
	int i;

	/* Every fifo_batch dispatches, honour expired deadlines */
	if (mdata->batched >= (unsigned int)mdata->fifo_batch) {
		mdata->batched = 0;

		if (force_write) {
			rq = maple_expired_write(mdata);
			if (!rq)
				rq = maple_expired_request(mdata, MAPLE_READ);
		} else {
			rq = maple_expired_request(mdata, MAPLE_READ);
			if (!rq)
				rq = maple_expired_write(mdata);
		}
	}

	if (!rq) {
		const int *order = force_write ? write_first_order :
						 read_first_order;

		for (i = 0; i < MAPLE_NR_CLASSES; i++) {
			struct list_head *list = &mdata->fifo_list[order[i]];

			if (!list_empty(list)) {
				rq = rq_entry_fifo(list->next);
				break;
			}
		}
		if (!rq)
			return 0;

		mdata->batched++;
	}

	maple_dispatch_request(mdata, rq);
	return 1;
}

static struct request *
maple_former_request(struct request_queue *q, struct request *rq)
{
	struct maple_data *mdata = maple_get_data(q);
	const int cls = maple_class(rq);

	if (rq->queuelist.prev == &mdata->fifo_list[cls])
		return NULL;

	/* Return former request */
	return list_entry(rq->queuelist.prev, struct request, queuelist);
}

static struct request *
maple_latter_request(struct request_queue *q, struct request *rq)
{
	struct maple_data *mdata = maple_get_data(q);
	const int cls = maple_class(rq);

	if (rq->queuelist.next == &mdata->fifo_list[cls])
		return NULL;

	/* Return latter request */
	return list_entry(rq->queuelist.next, struct request, queuelist);
}

static int maple_init_queue(struct request_queue *q, struct elevator_type *e)
{
	struct maple_data *mdata;
	struct elevator_queue *eq;
	int i;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	/* Allocate zeroed structure (starved/batched start at 0) */
	mdata = kzalloc_node(sizeof(*mdata), GFP_KERNEL, q->node);
	if (!mdata) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}
	eq->elevator_data = mdata;

	/* Initialize fifo lists */
	for (i = 0; i < MAPLE_NR_CLASSES; i++)
		INIT_LIST_HEAD(&mdata->fifo_list[i]);

	/* Initialize settings */
	mdata->fifo_expire[MAPLE_READ] = msecs_to_jiffies(DEF_SYNC_READ_EXPIRE);
	mdata->fifo_expire[MAPLE_SYNC_WRITE] = msecs_to_jiffies(DEF_SYNC_WRITE_EXPIRE);
	mdata->fifo_expire[MAPLE_ASYNC_WRITE] = msecs_to_jiffies(DEF_ASYNC_WRITE_EXPIRE);
	mdata->fifo_batch = DEF_FIFO_BATCH;
	mdata->writes_starved = DEF_WRITES_STARVED;
	mdata->suspend_starved_limit = DEF_SUSPEND_STARVED_LIMIT;

	spin_lock_irq(q->queue_lock);
	q->elevator = eq;
	spin_unlock_irq(q->queue_lock);
	return 0;
}

static void
maple_exit_queue(struct elevator_queue *e)
{
	struct maple_data *mdata = e->elevator_data;

	/* Free structure */
	kfree(mdata);
}

/*
 * sysfs code
 */

#define SHOW_FUNCTION(__FUNC, __VAR, __CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct maple_data *mdata = e->elevator_data;			\
	int __data = __VAR;						\
	if (__CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return sprintf(page, "%d\n", __data);				\
}
SHOW_FUNCTION(maple_sync_read_expire_show, mdata->fifo_expire[MAPLE_READ], 1);
SHOW_FUNCTION(maple_sync_write_expire_show, mdata->fifo_expire[MAPLE_SYNC_WRITE], 1);
SHOW_FUNCTION(maple_async_write_expire_show, mdata->fifo_expire[MAPLE_ASYNC_WRITE], 1);
SHOW_FUNCTION(maple_fifo_batch_show, mdata->fifo_batch, 0);
SHOW_FUNCTION(maple_writes_starved_show, mdata->writes_starved, 0);
SHOW_FUNCTION(maple_suspend_starved_limit_show, mdata->suspend_starved_limit, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page, size_t count)	\
{									\
	struct maple_data *mdata = e->elevator_data;			\
	int __data;							\
	int ret = kstrtoint(page, 10, &__data);				\
	if (ret)							\
		return ret;						\
	__data = clamp(__data, (int)(MIN), (int)(MAX));			\
	if (__CONV)							\
		*(__PTR) = msecs_to_jiffies(__data);			\
	else								\
		*(__PTR) = __data;					\
	return count;							\
}
STORE_FUNCTION(maple_sync_read_expire_store, &mdata->fifo_expire[MAPLE_READ], 1, 5000, 1);
STORE_FUNCTION(maple_sync_write_expire_store, &mdata->fifo_expire[MAPLE_SYNC_WRITE], 1, 5000, 1);
STORE_FUNCTION(maple_async_write_expire_store, &mdata->fifo_expire[MAPLE_ASYNC_WRITE], 1, 5000, 1);
STORE_FUNCTION(maple_fifo_batch_store, &mdata->fifo_batch, 1, 64, 0);
STORE_FUNCTION(maple_writes_starved_store, &mdata->writes_starved, 1, 16, 0);
STORE_FUNCTION(maple_suspend_starved_limit_store, &mdata->suspend_starved_limit, 1, 8, 0);
#undef STORE_FUNCTION

#define DD_ATTR(name) \
	__ATTR(name, S_IRUGO|S_IWUSR, maple_##name##_show, \
				      maple_##name##_store)

static struct elv_fs_entry maple_attrs[] = {
	DD_ATTR(sync_read_expire),
	DD_ATTR(sync_write_expire),
	DD_ATTR(async_write_expire),
	DD_ATTR(fifo_batch),
	DD_ATTR(writes_starved),
	DD_ATTR(suspend_starved_limit),
	__ATTR_NULL
};

static struct elevator_type iosched_maple = {
	.ops = {
		.elevator_merge_req_fn		= maple_merged_requests,
		.elevator_dispatch_fn		= maple_dispatch_requests,
		.elevator_add_req_fn		= maple_add_request,
		.elevator_former_req_fn		= maple_former_request,
		.elevator_latter_req_fn		= maple_latter_request,
		.elevator_init_fn		= maple_init_queue,
		.elevator_exit_fn		= maple_exit_queue,
	},

	.elevator_attrs = maple_attrs,
	.elevator_name = "maple",
	.elevator_owner = THIS_MODULE,
};

static int __init maple_init(void)
{
	/* Register elevator */
	elv_register(&iosched_maple);

	return 0;
}

static void __exit maple_exit(void)
{
	/* Unregister elevator */
	elv_unregister(&iosched_maple);
}

module_init(maple_init);
module_exit(maple_exit);

MODULE_AUTHOR("Joe Maples");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Maple I/O Scheduler");
MODULE_VERSION("1.1");

