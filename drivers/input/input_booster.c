// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Input Booster driver adapted cleanly for Linux 4.19 (SM8250 4:3:1)
 *
 * Exposes /sys/class/input_booster/{enable_event,debug_level,ib_mode_state,sendevent}
 * and per-device sysfs attrs (head, tail, level) under touch/multitouch/etc.,
 * driving cpufreq_limit, devfreq DDR floor, sched_set_boost, and PM_QOS LPM.
 */

#define pr_fmt(fmt) "input_booster: " fmt

#include <linux/bitops.h>
#include <linux/cpufreq_limit.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/input_booster.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define IB_RES_CPU	0
#define IB_RES_DDR	1
#define IB_RES_HMP	2
#define IB_RES_LPM	3
#define IB_MAX_RES	4

#define IB_MAX_SLOTS	10
#define IB_DDR_DEV_NAME	"soc:qcom,cpu-llcc-ddr-bw"

enum ib_event_state {
	IB_PRESS = 0,
	IB_RELEASE,
};

struct ib_device_cfg {
	const char *label;
	u32 type;
	u32 head_time_ms;
	u32 tail_time_ms;
	u32 level;
	u32 head_vals[IB_MAX_RES];
	u32 tail_vals[IB_MAX_RES];
	struct delayed_work head_work;
	struct delayed_work tail_work;
	struct work_struct trigger_work;
	spinlock_t pending_lock;
	enum ib_event_state pending_state;
	bool has_pending;
	bool active;
	struct mutex lock;
};

static struct class *ib_class;
static struct workqueue_struct *ib_wq;
static struct pm_qos_request ib_lpm_qos_req;
static bool ib_lpm_qos_added;

static unsigned int ib_enable_event = 1;
static unsigned int ib_debug_level;
static unsigned int ib_mode_state;
static int ib_sendevent;
static int ib_cur_hmp_boost;
static bool ib_touch_down;
static int ib_mt_slots;
static unsigned long ib_slot_mask;

static struct ib_device_cfg ib_devices[IB_MAX_DEVICE];
static u32 ib_active_vals[IB_MAX_DEVICE][IB_MAX_RES];
static bool ib_active_mask[IB_MAX_DEVICE];
static DEFINE_MUTEX(ib_hw_lock);
static DEFINE_SPINLOCK(ib_input_lock);

/* Defined in kernel/sched/boost.c when CONFIG_SCHED_WALT=y */
extern int sched_set_boost(int type);

static unsigned long ib_ddr_mhz_to_bw(u32 val)
{
	if (!val)
		return 0;
	/* SM8250 ddr_bw_opp_table encodes BW in MB/s (~3.814x DDR MHz) */
	if (val <= 3500)
		return div_u64((u64)val * 3815ULL, 1000ULL);
	return val;
}

static void ib_apply_hmp_locked(int boost)
{
	int arg;

	if (ib_cur_hmp_boost == boost)
		return;

	arg = boost ? boost : -ib_cur_hmp_boost;
	ib_cur_hmp_boost = boost;
	if (IS_ENABLED(CONFIG_SCHED_WALT))
		sched_set_boost(arg);
}

static void ib_apply_resources_locked(const u32 *vals)
{
	u32 cpu_freq = vals[IB_RES_CPU];
	u32 ddr_val = vals[IB_RES_DDR];
	u32 hmp_val = vals[IB_RES_HMP];
	u32 lpm_val = vals[IB_RES_LPM];

	set_freq_limit(DVFS_TOUCH_ID, cpu_freq ? (int)cpu_freq : -1);
	devfreq_set_ib_min_freq(IB_DDR_DEV_NAME, ib_ddr_mhz_to_bw(ddr_val));
	ib_apply_hmp_locked((int)hmp_val);

	if (ib_lpm_qos_added) {
		if (lpm_val)
			pm_qos_update_request(&ib_lpm_qos_req, (s32)lpm_val);
		else
			pm_qos_update_request(&ib_lpm_qos_req, PM_QOS_DEFAULT_VALUE);
	}
}

static void ib_update_device_resources(enum ib_device_type type, const u32 *vals)
{
	u32 agg[IB_MAX_RES] = { 0 };
	int i, r;

	if (type >= IB_MAX_DEVICE)
		return;

	mutex_lock(&ib_hw_lock);
	if (vals) {
		ib_active_mask[type] = true;
		for (r = 0; r < IB_MAX_RES; r++)
			ib_active_vals[type][r] = vals[r];
	} else {
		ib_active_mask[type] = false;
		memset(ib_active_vals[type], 0, sizeof(ib_active_vals[type]));
	}

	for (i = 0; i < IB_MAX_DEVICE; i++) {
		if (!ib_active_mask[i])
			continue;
		for (r = 0; r < IB_MAX_RES; r++) {
			if (ib_active_vals[i][r] > agg[r])
				agg[r] = ib_active_vals[i][r];
		}
	}
	ib_apply_resources_locked(agg);
	mutex_unlock(&ib_hw_lock);
}

static void ib_head_work_fn(struct work_struct *work)
{
	struct ib_device_cfg *cfg =
		container_of(to_delayed_work(work), struct ib_device_cfg, head_work);

	mutex_lock(&cfg->lock);
	if (cfg->active && cfg->tail_time_ms > 0) {
		ib_update_device_resources(cfg->type, cfg->tail_vals);
		queue_delayed_work(ib_wq, &cfg->tail_work,
				   msecs_to_jiffies(cfg->tail_time_ms));
	} else {
		cfg->active = false;
		ib_update_device_resources(cfg->type, NULL);
	}
	mutex_unlock(&cfg->lock);
}

static void ib_tail_work_fn(struct work_struct *work)
{
	struct ib_device_cfg *cfg =
		container_of(to_delayed_work(work), struct ib_device_cfg, tail_work);

	mutex_lock(&cfg->lock);
	cfg->active = false;
	ib_update_device_resources(cfg->type, NULL);
	mutex_unlock(&cfg->lock);
}

static void ib_trigger_device(enum ib_device_type type, enum ib_event_state state)
{
	struct ib_device_cfg *cfg;

	if (!READ_ONCE(ib_enable_event) || READ_ONCE(ib_mode_state) == 1 ||
	    type >= IB_MAX_DEVICE)
		return;

	cfg = &ib_devices[type];
	if (!cfg->label || !READ_ONCE(cfg->level))
		return;

	if (state == IB_PRESS) {
		cancel_delayed_work(&cfg->head_work);
		cancel_delayed_work(&cfg->tail_work);

		mutex_lock(&cfg->lock);
		if (!READ_ONCE(ib_enable_event) || READ_ONCE(ib_mode_state) == 1) {
			cfg->active = false;
			ib_update_device_resources(cfg->type, NULL);
			mutex_unlock(&cfg->lock);
			return;
		}
		cfg->active = true;
		if (cfg->head_time_ms > 0) {
			ib_update_device_resources(cfg->type, cfg->head_vals);
			queue_delayed_work(ib_wq, &cfg->head_work,
					   msecs_to_jiffies(cfg->head_time_ms));
		} else if (cfg->tail_time_ms > 0) {
			ib_update_device_resources(cfg->type, cfg->tail_vals);
			queue_delayed_work(ib_wq, &cfg->tail_work,
					   msecs_to_jiffies(cfg->tail_time_ms));
		} else {
			cfg->active = false;
		}
		mutex_unlock(&cfg->lock);
	} else {
		cancel_delayed_work(&cfg->head_work);
		cancel_delayed_work(&cfg->tail_work);
		mutex_lock(&cfg->lock);
		if (cfg->active && cfg->tail_time_ms > 0 &&
		    READ_ONCE(ib_enable_event) && READ_ONCE(ib_mode_state) != 1) {
			ib_update_device_resources(cfg->type, cfg->tail_vals);
			queue_delayed_work(ib_wq, &cfg->tail_work,
					   msecs_to_jiffies(cfg->tail_time_ms));
		} else {
			cfg->active = false;
			ib_update_device_resources(cfg->type, NULL);
		}
		mutex_unlock(&cfg->lock);
	}
}

static void ib_trigger_work_fn(struct work_struct *work)
{
	struct ib_device_cfg *cfg =
		container_of(work, struct ib_device_cfg, trigger_work);
	enum ib_event_state state;
	unsigned long flags;
	bool run;

	spin_lock_irqsave(&cfg->pending_lock, flags);
	run = cfg->has_pending;
	state = cfg->pending_state;
	cfg->has_pending = false;
	spin_unlock_irqrestore(&cfg->pending_lock, flags);

	if (run)
		ib_trigger_device(cfg->type, state);
}

static void ib_schedule_trigger(enum ib_device_type type,
				enum ib_event_state state)
{
	struct ib_device_cfg *cfg;
	unsigned long flags;

	if (!READ_ONCE(ib_enable_event) || READ_ONCE(ib_mode_state) == 1 ||
	    type >= IB_MAX_DEVICE || !ib_wq)
		return;

	cfg = &ib_devices[type];
	if (!cfg->label || !READ_ONCE(cfg->level))
		return;

	spin_lock_irqsave(&cfg->pending_lock, flags);
	cfg->pending_state = state;
	cfg->has_pending = true;
	spin_unlock_irqrestore(&cfg->pending_lock, flags);

	queue_work(ib_wq, &cfg->trigger_work);
}

static void ib_cancel_and_release_all(void)
{
	static const u32 zero_vals[IB_MAX_RES] = { 0 };
	int i;

	for (i = 0; i < IB_MAX_DEVICE; i++) {
		cancel_work_sync(&ib_devices[i].trigger_work);
		cancel_delayed_work_sync(&ib_devices[i].head_work);
		cancel_delayed_work_sync(&ib_devices[i].tail_work);
		mutex_lock(&ib_devices[i].lock);
		ib_devices[i].active = false;
		mutex_unlock(&ib_devices[i].lock);
	}
	mutex_lock(&ib_hw_lock);
	memset(ib_active_mask, 0, sizeof(ib_active_mask));
	memset(ib_active_vals, 0, sizeof(ib_active_vals));
	ib_apply_resources_locked(zero_vals);
	mutex_unlock(&ib_hw_lock);
}

static void ib_input_event(struct input_handle *handle,
			   unsigned int type, unsigned int code, int value)
{
	unsigned long flags;

	if (!READ_ONCE(ib_enable_event) || READ_ONCE(ib_mode_state) == 1)
		return;

	if (type == EV_ABS) {
		if (code == ABS_MT_SLOT && value >= 0 && value < IB_MAX_SLOTS) {
			spin_lock_irqsave(&ib_input_lock, flags);
			ib_mt_slots = value;
			spin_unlock_irqrestore(&ib_input_lock, flags);
		} else if (code == ABS_MT_TRACKING_ID) {
			int prev_cnt, curr_cnt;
			bool mt_press = false, mt_rel = false;
			bool touch_press = false, touch_rel = false;

			spin_lock_irqsave(&ib_input_lock, flags);
			prev_cnt = hweight_long(ib_slot_mask);
			if (value >= 0)
				__set_bit(ib_mt_slots, &ib_slot_mask);
			else
				__clear_bit(ib_mt_slots, &ib_slot_mask);
			curr_cnt = hweight_long(ib_slot_mask);

			if (curr_cnt >= 2 && prev_cnt < 2)
				mt_press = true;
			else if (curr_cnt < 2 && prev_cnt >= 2)
				mt_rel = true;

			if (!ib_slot_mask && ib_touch_down) {
				ib_touch_down = false;
				touch_rel = true;
			} else if (ib_slot_mask && !ib_touch_down) {
				ib_touch_down = true;
				touch_press = true;
			}
			spin_unlock_irqrestore(&ib_input_lock, flags);

			if (mt_press)
				ib_schedule_trigger(IB_MULTITOUCH, IB_PRESS);
			else if (mt_rel)
				ib_schedule_trigger(IB_MULTITOUCH, IB_RELEASE);

			if (touch_rel)
				ib_schedule_trigger(IB_TOUCH, IB_RELEASE);
			else if (touch_press)
				ib_schedule_trigger(IB_TOUCH, IB_PRESS);
		} else if (code == ABS_DISTANCE && value > 0) {
			ib_schedule_trigger(IB_HOVER, IB_PRESS);
		}
	} else if (type == EV_KEY) {
		if (code == BTN_TOUCH) {
			bool down = value != 0;
			bool touch_press = false, touch_rel = false;

			spin_lock_irqsave(&ib_input_lock, flags);
			if (down && !ib_touch_down) {
				ib_touch_down = true;
				touch_press = true;
			} else if (!down && ib_touch_down) {
				ib_touch_down = false;
				ib_slot_mask = 0;
				touch_rel = true;
			}
			spin_unlock_irqrestore(&ib_input_lock, flags);

			if (touch_press)
				ib_schedule_trigger(IB_TOUCH, IB_PRESS);
			else if (touch_rel)
				ib_schedule_trigger(IB_TOUCH, IB_RELEASE);
		} else if (code == BTN_LEFT || code == BTN_RIGHT || code == BTN_MIDDLE) {
			ib_schedule_trigger(IB_MOUSE, value ? IB_PRESS : IB_RELEASE);
		} else if (value == 1) {
			if (code == KEY_VOLUMEDOWN || code == KEY_VOLUMEUP ||
			    code == KEY_POWER || code == KEY_HOME ||
			    code == KEY_BACK)
				ib_schedule_trigger(IB_KEY, IB_PRESS);
			else
				ib_schedule_trigger(IB_KEYBOARD, IB_PRESS);
		}
	} else if (type == EV_REL && code == REL_WHEEL && value != 0) {
		ib_schedule_trigger(IB_MOUSE_WHEEL, IB_PRESS);
	}
}

static int ib_input_connect(struct input_handler *handler,
			    struct input_dev *dev,
			    const struct input_device_id *id)
{
	struct input_handle *handle;
	int err;

	if (dev->name && !strcmp(dev->name, "sec_touchpad"))
		return -ENODEV;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "input_booster";

	err = input_register_handle(handle);
	if (err)
		goto err_free;

	err = input_open_device(handle);
	if (err)
		goto err_unreg;

	return 0;

err_unreg:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return err;
}

static void ib_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id ib_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_REL) },
	},
	{ },
};

static struct input_handler ib_input_handler = {
	.event = ib_input_event,
	.connect = ib_input_connect,
	.disconnect = ib_input_disconnect,
	.name = "input_booster",
	.id_table = ib_ids,
};

/* Class sysfs attributes */
static ssize_t enable_event_show(struct class *c, struct class_attribute *attr, char *buf)
{
	return sprintf(buf, "%u\n", ib_enable_event);
}

static ssize_t enable_event_store(struct class *c, struct class_attribute *attr,
				  const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	WRITE_ONCE(ib_enable_event, !!val);
	if (!val)
		ib_cancel_and_release_all();
	return count;
}

static ssize_t debug_level_show(struct class *c, struct class_attribute *attr, char *buf)
{
	return sprintf(buf, "%u\n", ib_debug_level);
}

static ssize_t debug_level_store(struct class *c, struct class_attribute *attr,
				 const char *buf, size_t count)
{
	if (kstrtouint(buf, 10, &ib_debug_level))
		return -EINVAL;
	return count;
}

static ssize_t ib_mode_state_show(struct class *c, struct class_attribute *attr, char *buf)
{
	return sprintf(buf, "%u\n", ib_mode_state);
}

static ssize_t ib_mode_state_store(struct class *c, struct class_attribute *attr,
				   const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	WRITE_ONCE(ib_mode_state, val);
	if (val == 1)
		ib_cancel_and_release_all();
	return count;
}

static ssize_t sendevent_show(struct class *c, struct class_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", ib_sendevent);
}

static ssize_t sendevent_store(struct class *c, struct class_attribute *attr,
			       const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;
	ib_sendevent = val;
	return count;
}

static CLASS_ATTR_RW(enable_event);
static CLASS_ATTR_RW(debug_level);
static CLASS_ATTR_RW(ib_mode_state);
static CLASS_ATTR_RW(sendevent);

/* Per-device attributes: head, tail, level */
static ssize_t head_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u %u %u %u %u\n",
			 cfg->head_time_ms,
			 cfg->head_vals[IB_RES_CPU], cfg->head_vals[IB_RES_DDR],
			 cfg->head_vals[IB_RES_HMP], cfg->head_vals[IB_RES_LPM]);
}

static ssize_t head_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);
	int vals[5] = { 0 };
	int n = 0, pos = 0, off;

	while (n < 5 && sscanf(buf + pos, "%d%n", &vals[n], &off) == 1) {
		n++;
		pos += off;
	}
	if (!n)
		return -EINVAL;

	mutex_lock(&cfg->lock);
	if (vals[0] >= 0)
		cfg->head_time_ms = vals[0];
	if (n >= 2 && vals[1] >= 0)
		cfg->head_vals[IB_RES_CPU] = vals[1];
	if (n >= 3 && vals[2] >= 0)
		cfg->head_vals[IB_RES_DDR] = vals[2];
	if (n >= 4 && vals[3] >= 0)
		cfg->head_vals[IB_RES_HMP] = vals[3];
	if (n >= 5 && vals[4] >= 0)
		cfg->head_vals[IB_RES_LPM] = vals[4];
	mutex_unlock(&cfg->lock);

	return count;
}

static ssize_t tail_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "%u %u %u %u %u\n",
			 cfg->tail_time_ms,
			 cfg->tail_vals[IB_RES_CPU], cfg->tail_vals[IB_RES_DDR],
			 cfg->tail_vals[IB_RES_HMP], cfg->tail_vals[IB_RES_LPM]);
}

static ssize_t tail_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);
	int vals[5] = { 0 };
	int n = 0, pos = 0, off;

	while (n < 5 && sscanf(buf + pos, "%d%n", &vals[n], &off) == 1) {
		n++;
		pos += off;
	}
	if (!n)
		return -EINVAL;

	mutex_lock(&cfg->lock);
	if (vals[0] >= 0)
		cfg->tail_time_ms = vals[0];
	if (n >= 2 && vals[1] >= 0)
		cfg->tail_vals[IB_RES_CPU] = vals[1];
	if (n >= 3 && vals[2] >= 0)
		cfg->tail_vals[IB_RES_DDR] = vals[2];
	if (n >= 4 && vals[3] >= 0)
		cfg->tail_vals[IB_RES_HMP] = vals[3];
	if (n >= 5 && vals[4] >= 0)
		cfg->tail_vals[IB_RES_LPM] = vals[4];
	mutex_unlock(&cfg->lock);

	return count;
}

static ssize_t level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);

	return sprintf(buf, "%u\n", cfg->level);
}

static ssize_t level_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ib_device_cfg *cfg = dev_get_drvdata(dev);
	unsigned int val;

	if (kstrtouint(buf, 10, &val))
		return -EINVAL;
	cfg->level = val;
	return count;
}

static DEVICE_ATTR_RW(head);
static DEVICE_ATTR_RW(tail);
static DEVICE_ATTR_RW(level);

static struct attribute *ib_dev_attrs[] = {
	&dev_attr_head.attr,
	&dev_attr_tail.attr,
	&dev_attr_level.attr,
	NULL,
};

static const struct attribute_group ib_dev_attr_group = {
	.attrs = ib_dev_attrs,
};

static void __init ib_init_defaults(void)
{
	struct {
		enum ib_device_type type;
		const char *label;
		u32 head_ms;
		u32 tail_ms;
		u32 cpu_h, cpu_t, ddr_h, ddr_t, hmp_h, hmp_t, lpm_h, lpm_t;
	} defs[] = {
		{ IB_KEY,         "key",         500, 0,   1171200, 0,       0,    0,    2, 0, 0, 0 },
		{ IB_TOUCHKEY,    "touchkey",    1,   500, 1171200, 0,       0,    0,    2, 0, 0, 0 },
		{ IB_TOUCH,       "touch",       200, 300, 1171200, 998400,  1017, 1017, 2, 2, 5, 5 },
		{ IB_MULTITOUCH,  "multitouch",  200, 800, 1977600, 1363200, 0,    0,    2, 2, 0, 0 },
		{ IB_KEYBOARD,    "keyboard",    130, 130, 1171200, 1171200, 0,    0,    0, 0, 0, 0 },
		{ IB_MOUSE,       "mouse",       200, 300, 1171200, 508800,  0,    0,    2, 0, 0, 0 },
		{ IB_MOUSE_WHEEL, "mouse_wheel", 100, 200, 1171200, 508800,  0,    0,    0, 0, 0, 0 },
		{ IB_HOVER,       "hover",       200, 300, 1171200, 0,       0,    0,    0, 0, 0, 0 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(defs); i++) {
		struct ib_device_cfg *cfg = &ib_devices[defs[i].type];

		cfg->label = defs[i].label;
		cfg->type = defs[i].type;
		cfg->level = 1;
		cfg->head_time_ms = defs[i].head_ms;
		cfg->tail_time_ms = defs[i].tail_ms;
		cfg->head_vals[IB_RES_CPU] = defs[i].cpu_h;
		cfg->tail_vals[IB_RES_CPU] = defs[i].cpu_t;
		cfg->head_vals[IB_RES_DDR] = defs[i].ddr_h;
		cfg->tail_vals[IB_RES_DDR] = defs[i].ddr_t;
		cfg->head_vals[IB_RES_HMP] = defs[i].hmp_h;
		cfg->tail_vals[IB_RES_HMP] = defs[i].hmp_t;
		cfg->head_vals[IB_RES_LPM] = defs[i].lpm_h;
		cfg->tail_vals[IB_RES_LPM] = defs[i].lpm_t;
	}
}

static void __init ib_parse_dt_overrides(void)
{
	struct device_node *root, *mode_np, *key_np, *res_root, *res_np;

	root = of_find_compatible_node(NULL, NULL, "input_booster");
	if (!root)
		return;

	for_each_child_of_node(root, mode_np) {
		const char *mode_str = NULL;

		if (of_property_read_string(mode_np, "booster,mode", &mode_str) ||
		    !mode_str || strcmp(mode_str, "0") != 0)
			continue;

		for_each_child_of_node(mode_np, key_np) {
			u32 type = IB_MAX_DEVICE;
			struct ib_device_cfg *cfg;

			if (of_property_read_u32(key_np, "input_booster,type", &type) ||
			    type >= IB_MAX_DEVICE)
				continue;

			cfg = &ib_devices[type];
			of_property_read_u32(key_np, "input_booster,head_time",
					     &cfg->head_time_ms);
			of_property_read_u32(key_np, "input_booster,tail_time",
					     &cfg->tail_time_ms);

			res_root = of_find_compatible_node(key_np, NULL, "resource");
			if (!res_root)
				continue;

			for_each_child_of_node(res_root, res_np) {
				const char *id_str = NULL;
				u32 res_id = IB_MAX_RES;
				u32 vals[2] = { 0, 0 };

				if (of_property_read_string(res_np, "resource,id", &id_str) ||
				    !id_str || kstrtou32(id_str, 10, &res_id) ||
				    res_id >= IB_MAX_RES)
					continue;
				if (!of_property_read_u32_array(res_np, "resource,value", vals, 2)) {
					cfg->head_vals[res_id] = vals[0];
					cfg->tail_vals[res_id] = vals[1];
				}
			}
			of_node_put(res_root);
		}
	}
	of_node_put(root);
}

static int __init input_booster_init(void)
{
	int i, ret;

	ib_init_defaults();
	ib_parse_dt_overrides();

	ib_wq = alloc_workqueue("ib_unbound_high_wq", WQ_UNBOUND | WQ_HIGHPRI, 0);
	if (!ib_wq)
		return -ENOMEM;

	pm_qos_add_request(&ib_lpm_qos_req, PM_QOS_CPU_DMA_LATENCY,
			   PM_QOS_DEFAULT_VALUE);
	ib_lpm_qos_added = true;

	ib_class = class_create(THIS_MODULE, "input_booster");
	if (IS_ERR(ib_class)) {
		ret = PTR_ERR(ib_class);
		ib_class = NULL;
		goto err_wq;
	}

	if (class_create_file(ib_class, &class_attr_enable_event) ||
	    class_create_file(ib_class, &class_attr_debug_level) ||
	    class_create_file(ib_class, &class_attr_ib_mode_state) ||
	    class_create_file(ib_class, &class_attr_sendevent))
		pr_warn("failed creating some class attrs\n");

	for (i = 0; i < IB_MAX_DEVICE; i++) {
		struct ib_device_cfg *cfg = &ib_devices[i];
		struct device *dev;

		cfg->type = i;
		mutex_init(&cfg->lock);
		spin_lock_init(&cfg->pending_lock);
		INIT_WORK(&cfg->trigger_work, ib_trigger_work_fn);
		INIT_DELAYED_WORK(&cfg->head_work, ib_head_work_fn);
		INIT_DELAYED_WORK(&cfg->tail_work, ib_tail_work_fn);

		if (!cfg->label)
			continue;

		dev = device_create(ib_class, NULL, 0, cfg, "%s", cfg->label);
		if (!IS_ERR(dev)) {
			if (sysfs_create_group(&dev->kobj, &ib_dev_attr_group))
				pr_warn("failed sysfs group for %s\n", cfg->label);
		}
	}

	ret = input_register_handler(&ib_input_handler);
	if (ret) {
		pr_err("input_register_handler failed: %d\n", ret);
		goto err_class;
	}

	pr_info("initialized for SM8250 4:3:1\n");
	return 0;

err_class:
	class_destroy(ib_class);
err_wq:
	if (ib_lpm_qos_added) {
		pm_qos_remove_request(&ib_lpm_qos_req);
		ib_lpm_qos_added = false;
	}
	destroy_workqueue(ib_wq);
	return ret;
}
late_initcall(input_booster_init);
