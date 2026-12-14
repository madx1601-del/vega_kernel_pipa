// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/usb/notify/usb_notify_layer.c
 *
 * Samsung USB notification & port control compatibility layer
 * (/sys/class/usb_notify/usb_control/*, /sys/class/host_notify/usb_otg/*,
 * /proc/usblog).
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/usb/ch9.h>
#include <linux/usb_notify.h>

#define USBLOG_BUF_SIZE	8192

struct usb_notify_state {
	struct class *notify_class;
	struct device *notify_dev;
	struct class *host_class;
	struct device *host_dev;
	struct otg_notify *o_notify;
	struct mutex lock;

	bool usb_data_enabled;
	bool host_disabled;
	bool client_disabled;
	bool lpm_charging_type_done;
	bool usb_sl;
	int booster;
	char mode_str[16];
	char max_speed_str[32];
	int max_speed;
	char hw_param[256];
	char whitelist[512];
	char cards[256];
	char disable_str[32];

	void (*ctrl_cb)(void *ctx, bool data_en, bool host_blocked,
			bool client_blocked);
	void *ctrl_ctx;
};

static struct usb_notify_state notify_state = {
	.lock = __MUTEX_INITIALIZER(notify_state.lock),
	.usb_data_enabled = true,
	.mode_str = "NONE",
	.max_speed_str = "super-speed",
	.max_speed = USB_SPEED_SUPER,
	.disable_str = "OFF",
};

static DEFINE_SPINLOCK(usblog_lock);
static char usblog_buf[USBLOG_BUF_SIZE];
static size_t usblog_len;

static void usblog_append(const char *fmt, ...)
{
	char line[192];
	va_list args;
	unsigned long flags;
	int n;

	va_start(args, fmt);
	n = vscnprintf(line, sizeof(line), fmt, args);
	va_end(args);
	if (n <= 0)
		return;

	spin_lock_irqsave(&usblog_lock, flags);
	if (usblog_len + n >= USBLOG_BUF_SIZE) {
		size_t drop = (usblog_len + n) - (USBLOG_BUF_SIZE - 1);
		if (drop < usblog_len)
			memmove(usblog_buf, usblog_buf + drop, usblog_len - drop);
		else
			drop = usblog_len;
		usblog_len -= drop;
	}
	memcpy(usblog_buf + usblog_len, line, n);
	usblog_len += n;
	usblog_buf[usblog_len] = '\0';
	spin_unlock_irqrestore(&usblog_lock, flags);
}

static void notify_dwc3_update_locked(void)
{
	if (notify_state.ctrl_cb)
		notify_state.ctrl_cb(notify_state.ctrl_ctx,
				     notify_state.usb_data_enabled,
				     notify_state.host_disabled,
				     notify_state.client_disabled);
}

struct otg_notify *get_otg_notify(void)
{
	return notify_state.o_notify;
}
EXPORT_SYMBOL_GPL(get_otg_notify);

int set_otg_notify(struct otg_notify *n)
{
	mutex_lock(&notify_state.lock);
	notify_state.o_notify = n;
	mutex_unlock(&notify_state.lock);
	usblog_append("set_otg_notify %pS\n", n);
	return 0;
}
EXPORT_SYMBOL_GPL(set_otg_notify);

void put_otg_notify(struct otg_notify *n)
{
	mutex_lock(&notify_state.lock);
	if (notify_state.o_notify == n)
		notify_state.o_notify = NULL;
	mutex_unlock(&notify_state.lock);
}
EXPORT_SYMBOL_GPL(put_otg_notify);

int send_otg_notify(struct otg_notify *n, int event, int enable)
{
	usblog_append("otg_notify event=%d enable=%d\n", event, enable);
	return 0;
}
EXPORT_SYMBOL_GPL(send_otg_notify);

int is_blocked(struct otg_notify *n, int type)
{
	int blocked = 0;

	mutex_lock(&notify_state.lock);
	if (type == NOTIFY_BLOCK_TYPE_HOST)
		blocked = !notify_state.usb_data_enabled || notify_state.host_disabled;
	else if (type == NOTIFY_BLOCK_TYPE_CLIENT)
		blocked = !notify_state.usb_data_enabled || notify_state.client_disabled;
	else if (type == NOTIFY_BLOCK_TYPE_ALL)
		blocked = !notify_state.usb_data_enabled ||
			  (notify_state.host_disabled && notify_state.client_disabled);
	mutex_unlock(&notify_state.lock);

	return blocked;
}
EXPORT_SYMBOL_GPL(is_blocked);

bool sec_usb_notify_data_enabled(void)
{
	return READ_ONCE(notify_state.usb_data_enabled) &&
	       !READ_ONCE(notify_state.client_disabled);
}
EXPORT_SYMBOL_GPL(sec_usb_notify_data_enabled);

int sec_usb_notify_max_speed(void)
{
	return READ_ONCE(notify_state.max_speed);
}
EXPORT_SYMBOL_GPL(sec_usb_notify_max_speed);

void sec_usb_notify_register_ctrl(void (*cb)(void *ctx, bool data_en,
						 bool host_blocked,
						 bool client_blocked),
				  void *ctx)
{
	mutex_lock(&notify_state.lock);
	notify_state.ctrl_cb = cb;
	notify_state.ctrl_ctx = ctx;
	mutex_unlock(&notify_state.lock);
}
EXPORT_SYMBOL_GPL(sec_usb_notify_register_ctrl);

static ssize_t disable_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.disable_str);
	mutex_unlock(&notify_state.lock);
	return ret;
}

static ssize_t disable_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t size)
{
	char val[32];

	strlcpy(val, buf, sizeof(val));
	strim(val);

	mutex_lock(&notify_state.lock);
	strlcpy(notify_state.disable_str, val, sizeof(notify_state.disable_str));
	if (!strcmp(val, "ON_ALL") || !strcmp(val, "1") || !strcmp(val, "ALL")) {
		notify_state.host_disabled = true;
		notify_state.client_disabled = true;
	} else if (!strcmp(val, "ON_HOST") || !strcmp(val, "HOST")) {
		notify_state.host_disabled = true;
		notify_state.client_disabled = false;
	} else if (!strcmp(val, "ON_CLIENT") || !strcmp(val, "CLIENT")) {
		notify_state.host_disabled = false;
		notify_state.client_disabled = true;
	} else {
		notify_state.host_disabled = false;
		notify_state.client_disabled = false;
		strlcpy(notify_state.disable_str, "OFF",
			sizeof(notify_state.disable_str));
	}
	notify_dwc3_update_locked();
	mutex_unlock(&notify_state.lock);

	usblog_append("disable=%s\n", notify_state.disable_str);
	return size;
}
static DEVICE_ATTR_RW(disable);

static ssize_t usb_data_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(notify_state.usb_data_enabled) ? 1 : 0);
}

static ssize_t usb_data_enabled_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t size)
{
	int enable = 0;

	if (kstrtoint(buf, 0, &enable))
		return -EINVAL;

	mutex_lock(&notify_state.lock);
	notify_state.usb_data_enabled = (enable != 0);
	notify_dwc3_update_locked();
	mutex_unlock(&notify_state.lock);

	usblog_append("usb_data_enabled=%d\n", enable != 0 ? 1 : 0);
	return size;
}
static DEVICE_ATTR_RW(usb_data_enabled);

static ssize_t usb_maximum_speed_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.max_speed_str);
	mutex_unlock(&notify_state.lock);
	return ret;
}

static ssize_t usb_maximum_speed_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	char val[32];

	strlcpy(val, buf, sizeof(val));
	strim(val);

	mutex_lock(&notify_state.lock);
	strlcpy(notify_state.max_speed_str, val, sizeof(notify_state.max_speed_str));
	if (strstr(val, "super-speed-plus"))
		notify_state.max_speed = USB_SPEED_SUPER_PLUS;
	else if (strstr(val, "super-speed"))
		notify_state.max_speed = USB_SPEED_SUPER;
	else if (strstr(val, "high-speed"))
		notify_state.max_speed = USB_SPEED_HIGH;
	else if (strstr(val, "full-speed"))
		notify_state.max_speed = USB_SPEED_FULL;
	mutex_unlock(&notify_state.lock);

	usblog_append("max_speed=%s\n", val);
	return size;
}
static DEVICE_ATTR_RW(usb_maximum_speed);

static ssize_t hw_param_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.hw_param);
	mutex_unlock(&notify_state.lock);
	return ret;
}

static ssize_t hw_param_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t size)
{
	mutex_lock(&notify_state.lock);
	strlcpy(notify_state.hw_param, buf, sizeof(notify_state.hw_param));
	strim(notify_state.hw_param);
	mutex_unlock(&notify_state.lock);
	return size;
}
static DEVICE_ATTR_RW(hw_param);

static ssize_t usb_hw_param_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return hw_param_show(dev, attr, buf);
}

static ssize_t usb_hw_param_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t size)
{
	return hw_param_store(dev, attr, buf, size);
}
static DEVICE_ATTR_RW(usb_hw_param);

static ssize_t whitelist_for_mdm_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.whitelist);
	mutex_unlock(&notify_state.lock);
	return ret;
}

static ssize_t whitelist_for_mdm_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	mutex_lock(&notify_state.lock);
	strlcpy(notify_state.whitelist, buf, sizeof(notify_state.whitelist));
	strim(notify_state.whitelist);
	mutex_unlock(&notify_state.lock);
	return size;
}
static DEVICE_ATTR_RW(whitelist_for_mdm);

static ssize_t lpm_charging_type_done_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(notify_state.lpm_charging_type_done) ? 1 : 0);
}
static DEVICE_ATTR_RO(lpm_charging_type_done);

static ssize_t usb_sl_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(notify_state.usb_sl) ? 1 : 0);
}

static ssize_t usb_sl_store(struct device *dev,
			    struct device_attribute *attr,
			    const char *buf, size_t size)
{
	int val = 0;

	if (!kstrtoint(buf, 0, &val))
		WRITE_ONCE(notify_state.usb_sl, val != 0);
	return size;
}
static DEVICE_ATTR_RW(usb_sl);

static ssize_t usb_request_action_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "0\n");
}

static ssize_t usb_request_action_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t size)
{
	return size;
}
static DEVICE_ATTR_RW(usb_request_action);

static ssize_t cards_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.cards);
	mutex_unlock(&notify_state.lock);
	return ret;
}
static DEVICE_ATTR_RO(cards);

static ssize_t gadget_speed_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "super-speed\n");
}
static DEVICE_ATTR_RO(gadget_speed);

static ssize_t otg_speed_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "super-speed\n");
}
static DEVICE_ATTR_RO(otg_speed);

static ssize_t support_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "1\n");
}
static DEVICE_ATTR_RO(support);

static struct attribute *usb_notify_attrs[] = {
	&dev_attr_disable.attr,
	&dev_attr_usb_data_enabled.attr,
	&dev_attr_usb_maximum_speed.attr,
	&dev_attr_usb_hw_param.attr,
	&dev_attr_hw_param.attr,
	&dev_attr_whitelist_for_mdm.attr,
	&dev_attr_lpm_charging_type_done.attr,
	&dev_attr_usb_sl.attr,
	&dev_attr_usb_request_action.attr,
	&dev_attr_cards.attr,
	&dev_attr_gadget_speed.attr,
	&dev_attr_otg_speed.attr,
	&dev_attr_support.attr,
	NULL,
};

static const struct attribute_group usb_notify_attr_grp = {
	.attrs = usb_notify_attrs,
};

static ssize_t mode_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	ssize_t ret;

	mutex_lock(&notify_state.lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", notify_state.mode_str);
	mutex_unlock(&notify_state.lock);
	return ret;
}

static ssize_t mode_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t size)
{
	mutex_lock(&notify_state.lock);
	strlcpy(notify_state.mode_str, buf, sizeof(notify_state.mode_str));
	strim(notify_state.mode_str);
	mutex_unlock(&notify_state.lock);
	return size;
}
static DEVICE_ATTR_RW(mode);

static ssize_t booster_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(notify_state.booster));
}

static ssize_t booster_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t size)
{
	int val = 0;

	if (!kstrtoint(buf, 0, &val))
		WRITE_ONCE(notify_state.booster, val);
	return size;
}
static DEVICE_ATTR_RW(booster);

static struct attribute *host_notify_attrs[] = {
	&dev_attr_mode.attr,
	&dev_attr_booster.attr,
	NULL,
};

static const struct attribute_group host_notify_attr_grp = {
	.attrs = host_notify_attrs,
};

static int usblog_proc_show(struct seq_file *m, void *v)
{
	unsigned long flags;
	char *copy;
	size_t len;

	copy = kmalloc(USBLOG_BUF_SIZE, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	spin_lock_irqsave(&usblog_lock, flags);
	len = usblog_len;
	memcpy(copy, usblog_buf, len);
	spin_unlock_irqrestore(&usblog_lock, flags);

	seq_write(m, copy, len);
	kfree(copy);
	return 0;
}

static int usblog_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, usblog_proc_show, NULL);
}

static const struct proc_ops usblog_proc_fops = {
	.proc_open	= usblog_proc_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init usb_notify_layer_init(void)
{
	int ret;

	notify_state.notify_class = class_create(THIS_MODULE, "usb_notify");
	if (IS_ERR(notify_state.notify_class))
		return PTR_ERR(notify_state.notify_class);

	notify_state.notify_dev = device_create(notify_state.notify_class,
						NULL, MKDEV(0, 0), NULL,
						"usb_control");
	if (IS_ERR(notify_state.notify_dev)) {
		ret = PTR_ERR(notify_state.notify_dev);
		goto err_notify_class;
	}

	ret = sysfs_create_group(&notify_state.notify_dev->kobj,
				 &usb_notify_attr_grp);
	if (ret)
		goto err_notify_dev;

	notify_state.host_class = class_create(THIS_MODULE, "host_notify");
	if (IS_ERR(notify_state.host_class)) {
		ret = PTR_ERR(notify_state.host_class);
		goto err_notify_grp;
	}

	notify_state.host_dev = device_create(notify_state.host_class,
					      NULL, MKDEV(0, 0), NULL,
					      "usb_otg");
	if (IS_ERR(notify_state.host_dev)) {
		ret = PTR_ERR(notify_state.host_dev);
		goto err_host_class;
	}

	ret = sysfs_create_group(&notify_state.host_dev->kobj,
				 &host_notify_attr_grp);
	if (ret)
		goto err_host_dev;

	proc_create("usblog", 0444, NULL, &usblog_proc_fops);
	usblog_append("usb_notify_layer initialized\n");
	return 0;

err_host_dev:
	device_destroy(notify_state.host_class, MKDEV(0, 0));
err_host_class:
	class_destroy(notify_state.host_class);
err_notify_grp:
	sysfs_remove_group(&notify_state.notify_dev->kobj, &usb_notify_attr_grp);
err_notify_dev:
	device_destroy(notify_state.notify_class, MKDEV(0, 0));
err_notify_class:
	class_destroy(notify_state.notify_class);
	return ret;
}
subsys_initcall(usb_notify_layer_init);

static void __exit usb_notify_layer_exit(void)
{
	remove_proc_entry("usblog", NULL);
	if (notify_state.host_dev) {
		sysfs_remove_group(&notify_state.host_dev->kobj,
				   &host_notify_attr_grp);
		device_destroy(notify_state.host_class, MKDEV(0, 0));
		class_destroy(notify_state.host_class);
	}
	if (notify_state.notify_dev) {
		sysfs_remove_group(&notify_state.notify_dev->kobj,
				   &usb_notify_attr_grp);
		device_destroy(notify_state.notify_class, MKDEV(0, 0));
		class_destroy(notify_state.notify_class);
	}
}
module_exit(usb_notify_layer_exit);

MODULE_DESCRIPTION("Samsung USB Notification Layer");
MODULE_LICENSE("GPL");
