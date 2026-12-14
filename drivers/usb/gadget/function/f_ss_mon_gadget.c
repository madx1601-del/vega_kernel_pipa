// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/usb/gadget/function/f_ss_mon_gadget.c
 *
 * Samsung USB Monitor Gadget (ss_mon.*) & /dev/usb_mtp_gadget
 */

#include <linux/configfs.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/usb/ch9.h>
#include <linux/usb/composite.h>
#include <linux/usb_notify.h>
#include <linux/workqueue.h>

#define MAX_INST_NAME_LEN	40

struct ss_monitor_instance {
	struct usb_function_instance func_inst;
	struct usb_function func;
	const char *name;
	bool bound;
	int usb_current;
	struct work_struct vbus_work;
};

static DEFINE_MUTEX(ss_mon_lock);
static int ss_mon_inst_refcnt;
static bool ss_mon_mtpg_registered;
static char ss_mon_guid[128];

static int mtpg_open(struct inode *ip, struct file *fp)
{
	return 0;
}

static int mtpg_release(struct inode *ip, struct file *fp)
{
	return 0;
}

static const struct file_operations mtpg_fops = {
	.owner		= THIS_MODULE,
	.open		= mtpg_open,
	.release	= mtpg_release,
};

static struct miscdevice mtpg_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "usb_mtp_gadget",
	.fops	= &mtpg_fops,
};

static ssize_t guid_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	ssize_t ret;

	mutex_lock(&ss_mon_lock);
	ret = scnprintf(buf, PAGE_SIZE, "%s\n", ss_mon_guid);
	mutex_unlock(&ss_mon_lock);
	return ret;
}

static ssize_t guid_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t size)
{
	mutex_lock(&ss_mon_lock);
	strlcpy(ss_mon_guid, buf, sizeof(ss_mon_guid));
	strim(ss_mon_guid);
	mutex_unlock(&ss_mon_lock);
	return size;
}
static DEVICE_ATTR_RW(guid);

static void ss_mon_vbus_work_fn(struct work_struct *work)
{
	struct ss_monitor_instance *inst =
		container_of(work, struct ss_monitor_instance, vbus_work);
	struct otg_notify *o_notify = get_otg_notify();

	if (o_notify) {
		if (inst->usb_current == 1)
			send_otg_notify(o_notify, NOTIFY_EVENT_VBUS_POWER, 1);
		else if (inst->usb_current == 100)
			send_otg_notify(o_notify, NOTIFY_EVENT_PREPARE_VBUS_POWER, 1);
	}
}

static int ss_monitor_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct ss_monitor_instance *inst =
		container_of(f, struct ss_monitor_instance, func);

	inst->bound = true;
	return 0;
}

static void ss_monitor_unbind(struct usb_configuration *c,
			      struct usb_function *f)
{
	struct ss_monitor_instance *inst =
		container_of(f, struct ss_monitor_instance, func);

	inst->bound = false;
	cancel_work_sync(&inst->vbus_work);
}

static int ss_monitor_set_alt(struct usb_function *f, unsigned int intf,
			      unsigned int alt)
{
	return 0;
}

static void ss_monitor_disable(struct usb_function *f)
{
}

static void ss_monitor_suspend(struct usb_function *f)
{
	struct ss_monitor_instance *inst =
		container_of(f, struct ss_monitor_instance, func);

	inst->usb_current = 1;
	schedule_work(&inst->vbus_work);
}

static void ss_monitor_resume(struct usb_function *f)
{
	struct ss_monitor_instance *inst =
		container_of(f, struct ss_monitor_instance, func);

	inst->usb_current = 500;
	schedule_work(&inst->vbus_work);
}

static void ss_monitor_free(struct usb_function *f)
{
}

static void ss_monitor_attr_release(struct config_item *item)
{
	struct ss_monitor_instance *inst =
		container_of(to_config_group(item),
			     struct ss_monitor_instance, func_inst.group);

	usb_put_function_instance(&inst->func_inst);
}

static struct configfs_item_operations ss_monitor_item_ops = {
	.release = ss_monitor_attr_release,
};

static struct config_item_type ss_monitor_func_type = {
	.ct_item_ops	= &ss_monitor_item_ops,
	.ct_owner	= THIS_MODULE,
};

static int ss_monitor_set_inst_name(struct usb_function_instance *fi,
				    const char *name)
{
	struct ss_monitor_instance *inst =
		container_of(fi, struct ss_monitor_instance, func_inst);
	char *ptr;

	if (strlen(name) + 1 > MAX_INST_NAME_LEN)
		return -ENAMETOOLONG;

	ptr = kstrdup(name, GFP_KERNEL);
	if (!ptr)
		return -ENOMEM;

	inst->name = ptr;
	return 0;
}

static void ss_monitor_free_inst(struct usb_function_instance *fi)
{
	struct ss_monitor_instance *inst =
		container_of(fi, struct ss_monitor_instance, func_inst);

	cancel_work_sync(&inst->vbus_work);

	mutex_lock(&ss_mon_lock);
	if (ss_mon_inst_refcnt > 0 && --ss_mon_inst_refcnt == 0 &&
	    ss_mon_mtpg_registered) {
		if (mtpg_device.this_device)
			device_remove_file(mtpg_device.this_device,
					   &dev_attr_guid);
		misc_deregister(&mtpg_device);
		ss_mon_mtpg_registered = false;
	}
	mutex_unlock(&ss_mon_lock);

	kfree(inst->name);
	kfree(inst);
}

static struct usb_function_instance *ss_mon_alloc_inst(void)
{
	struct ss_monitor_instance *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return ERR_PTR(-ENOMEM);

	INIT_WORK(&inst->vbus_work, ss_mon_vbus_work_fn);

	mutex_lock(&ss_mon_lock);
	if (!ss_mon_mtpg_registered) {
		ret = misc_register(&mtpg_device);
		if (ret == 0) {
			if (mtpg_device.this_device)
				device_create_file(mtpg_device.this_device,
						   &dev_attr_guid);
			ss_mon_mtpg_registered = true;
		}
	}
	ss_mon_inst_refcnt++;
	mutex_unlock(&ss_mon_lock);

	inst->func_inst.set_inst_name = ss_monitor_set_inst_name;
	inst->func_inst.free_func_inst = ss_monitor_free_inst;
	config_group_init_type_name(&inst->func_inst.group, "",
				    &ss_monitor_func_type);

	return &inst->func_inst;
}

static struct usb_function *ss_mon_alloc(struct usb_function_instance *fi)
{
	struct ss_monitor_instance *inst =
		container_of(fi, struct ss_monitor_instance, func_inst);

	inst->func.name = "ss_mon";
	inst->func.bind = ss_monitor_bind;
	inst->func.unbind = ss_monitor_unbind;
	inst->func.set_alt = ss_monitor_set_alt;
	inst->func.disable = ss_monitor_disable;
	inst->func.suspend = ss_monitor_suspend;
	inst->func.resume = ss_monitor_resume;
	inst->func.free_func = ss_monitor_free;

	return &inst->func;
}

DECLARE_USB_FUNCTION_INIT(ss_mon, ss_mon_alloc_inst, ss_mon_alloc);

MODULE_DESCRIPTION("Samsung USB Monitor Function Driver");
MODULE_LICENSE("GPL");
