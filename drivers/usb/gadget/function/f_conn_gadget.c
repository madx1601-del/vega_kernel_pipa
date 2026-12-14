// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/usb/gadget/function/f_conn_gadget.c
 *
 * Samsung SideSync / DeX-on-PC USB Gadget function (conn_gadget)
 * exposing /dev/android_ssusbcon and
 * /sys/class/android_usb/f_conn_gadget/bInterfaceProtocol.
 */

#include <linux/configfs.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/usb.h>
#include <linux/usb/ch9.h>
#include <linux/usb/composite.h>
#include <linux/wait.h>

#define MAX_INST_NAME_LEN		40
#define CONN_GADGET_BULK_BUFFER_SIZE	16384
#define CONN_GADGET_TX_REQ_MAX		4

#define CONN_GADGET_IOCTL_BIND_STATUS_NONBLOCK	_IOR('s', 2, int)
#define CONN_GADGET_IOCTL_BIND_STATUS_BLOCK	_IOR('s', 1, int)
#define CONN_GADGET_IOCTL_SUPPORT_LIST		_IOR('s', 0, int[4])

extern struct device *create_function_device(char *name);

struct conn_gadget_dev {
	struct usb_function function;
	struct usb_composite_dev *cdev;
	spinlock_t lock;

	struct usb_ep *ep_in;
	struct usb_ep *ep_out;

	int online;
	int error;
	int read_aborted;

	atomic_t read_excl;
	atomic_t write_excl;
	atomic_t open_excl;

	struct list_head tx_idle;
	wait_queue_head_t read_wq;
	wait_queue_head_t write_wq;
	wait_queue_head_t unbind_wq;
	wait_queue_head_t ioctl_wq;

	struct usb_request *rx_req;
	int rx_done;
	int prev_bind_status;
	int ioctl_waiting;

	u8 interface_protocol;
	struct device *sysfs_dev;
};

struct conn_gadget_instance {
	struct usb_function_instance func_inst;
	const char *name;
	struct conn_gadget_dev *dev;
};

static struct conn_gadget_dev *_conn_gadget_dev;

static struct usb_interface_descriptor conn_gadget_interface_desc = {
	.bLength		= USB_DT_INTERFACE_SIZE,
	.bDescriptorType	= USB_DT_INTERFACE,
	.bInterfaceNumber	= 0,
	.bNumEndpoints		= 2,
	.bInterfaceClass	= USB_CLASS_VENDOR_SPEC,
	.bInterfaceSubClass	= 0x42,
	.bInterfaceProtocol	= 1,
};

static struct usb_endpoint_descriptor conn_gadget_superspeed_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor conn_gadget_superspeed_in_comp_desc = {
	.bLength		= sizeof(conn_gadget_superspeed_in_comp_desc),
	.bDescriptorType	= USB_DT_SS_ENDPOINT_COMP,
};

static struct usb_endpoint_descriptor conn_gadget_superspeed_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor conn_gadget_superspeed_out_comp_desc = {
	.bLength		= sizeof(conn_gadget_superspeed_out_comp_desc),
	.bDescriptorType	= USB_DT_SS_ENDPOINT_COMP,
};

static struct usb_endpoint_descriptor conn_gadget_highspeed_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(512),
};

static struct usb_endpoint_descriptor conn_gadget_highspeed_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(512),
};

static struct usb_endpoint_descriptor conn_gadget_fullspeed_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
};

static struct usb_endpoint_descriptor conn_gadget_fullspeed_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
};

static struct usb_descriptor_header *fs_conn_gadget_descs[] = {
	(struct usb_descriptor_header *)&conn_gadget_interface_desc,
	(struct usb_descriptor_header *)&conn_gadget_fullspeed_in_desc,
	(struct usb_descriptor_header *)&conn_gadget_fullspeed_out_desc,
	NULL,
};

static struct usb_descriptor_header *hs_conn_gadget_descs[] = {
	(struct usb_descriptor_header *)&conn_gadget_interface_desc,
	(struct usb_descriptor_header *)&conn_gadget_highspeed_in_desc,
	(struct usb_descriptor_header *)&conn_gadget_highspeed_out_desc,
	NULL,
};

static struct usb_descriptor_header *ss_conn_gadget_descs[] = {
	(struct usb_descriptor_header *)&conn_gadget_interface_desc,
	(struct usb_descriptor_header *)&conn_gadget_superspeed_in_desc,
	(struct usb_descriptor_header *)&conn_gadget_superspeed_in_comp_desc,
	(struct usb_descriptor_header *)&conn_gadget_superspeed_out_desc,
	(struct usb_descriptor_header *)&conn_gadget_superspeed_out_comp_desc,
	NULL,
};

static struct usb_request *conn_gadget_request_new(struct usb_ep *ep,
						   int buffer_size)
{
	struct usb_request *req = usb_ep_alloc_request(ep, GFP_KERNEL);

	if (!req)
		return NULL;
	req->buf = kmalloc(buffer_size, GFP_KERNEL);
	if (!req->buf) {
		usb_ep_free_request(ep, req);
		return NULL;
	}
	return req;
}

static void conn_gadget_request_free(struct usb_request *req, struct usb_ep *ep)
{
	if (req) {
		kfree(req->buf);
		usb_ep_free_request(ep, req);
	}
}

static void conn_gadget_req_put(struct conn_gadget_dev *dev,
				struct list_head *head,
				struct usb_request *req)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->lock, flags);
	list_add_tail(&req->list, head);
	spin_unlock_irqrestore(&dev->lock, flags);
}

static struct usb_request *conn_gadget_req_get(struct conn_gadget_dev *dev,
					       struct list_head *head)
{
	unsigned long flags;
	struct usb_request *req = NULL;

	spin_lock_irqsave(&dev->lock, flags);
	if (!list_empty(head)) {
		req = list_first_entry(head, struct usb_request, list);
		list_del(&req->list);
	}
	spin_unlock_irqrestore(&dev->lock, flags);
	return req;
}

static void conn_gadget_complete_in(struct usb_ep *ep, struct usb_request *req)
{
	struct conn_gadget_dev *dev = _conn_gadget_dev;

	if (!dev)
		return;
	if (req->status != 0)
		dev->error = 1;
	conn_gadget_req_put(dev, &dev->tx_idle, req);
	wake_up(&dev->write_wq);
}

static void conn_gadget_complete_out(struct usb_ep *ep, struct usb_request *req)
{
	struct conn_gadget_dev *dev = _conn_gadget_dev;

	if (!dev)
		return;
	dev->rx_done = 1;
	if (req->status != 0 && req->status != -ECONNRESET)
		dev->error = 1;
	wake_up(&dev->read_wq);
}

static ssize_t conn_gadget_read(struct file *fp, char __user *buf,
				size_t count, loff_t *pos)
{
	struct conn_gadget_dev *dev = fp->private_data;
	struct usb_request *req;
	int r = count, xfer, ret;

	if (!dev)
		return -ENODEV;
	if (count > CONN_GADGET_BULK_BUFFER_SIZE)
		return -EINVAL;
	if (atomic_xchg(&dev->read_excl, 1))
		return -EBUSY;

	ret = wait_event_interruptible(dev->read_wq,
				       (dev->online || dev->error));
	if (ret < 0) {
		r = ret;
		goto done;
	}
	if (dev->error || !dev->online) {
		r = -EIO;
		goto done;
	}

	req = dev->rx_req;
	req->length = count;
	dev->rx_done = 0;
	ret = usb_ep_queue(dev->ep_out, req, GFP_KERNEL);
	if (ret < 0) {
		dev->error = 1;
		r = -EIO;
		goto done;
	}

	ret = wait_event_interruptible(dev->read_wq,
				       (dev->rx_done || dev->read_aborted || !dev->online));
	if (ret < 0) {
		usb_ep_dequeue(dev->ep_out, req);
		r = ret;
		goto done;
	}
	if (!dev->rx_done || !dev->online || dev->read_aborted) {
		r = -EIO;
		goto done;
	}

	xfer = (req->actual < count) ? req->actual : count;
	if (copy_to_user(buf, req->buf, xfer))
		r = -EFAULT;
	else
		r = xfer;
done:
	atomic_set(&dev->read_excl, 0);
	return r;
}

static ssize_t conn_gadget_write(struct file *fp, const char __user *buf,
				 size_t count, loff_t *pos)
{
	struct conn_gadget_dev *dev = fp->private_data;
	struct usb_request *req = NULL;
	int r = count, xfer, ret;

	if (!dev)
		return -ENODEV;
	if (atomic_xchg(&dev->write_excl, 1))
		return -EBUSY;

	while (count > 0) {
		if (dev->error || !dev->online) {
			r = -EIO;
			break;
		}
		ret = wait_event_interruptible(dev->write_wq,
					       ((req = conn_gadget_req_get(dev, &dev->tx_idle)) != NULL ||
						dev->error || !dev->online));
		if (ret < 0) {
			r = ret;
			break;
		}
		if (!req) {
			r = -EIO;
			break;
		}

		xfer = (count > CONN_GADGET_BULK_BUFFER_SIZE) ?
		       CONN_GADGET_BULK_BUFFER_SIZE : count;
		if (copy_from_user(req->buf, buf, xfer)) {
			conn_gadget_req_put(dev, &dev->tx_idle, req);
			r = -EFAULT;
			break;
		}

		req->length = xfer;
		ret = usb_ep_queue(dev->ep_in, req, GFP_KERNEL);
		if (ret < 0) {
			conn_gadget_req_put(dev, &dev->tx_idle, req);
			dev->error = 1;
			r = -EIO;
			break;
		}

		buf += xfer;
		count -= xfer;
	}

	atomic_set(&dev->write_excl, 0);
	return r;
}

static unsigned int conn_gadget_poll(struct file *fp, poll_table *wait)
{
	struct conn_gadget_dev *dev = fp->private_data;
	unsigned int mask = 0;

	if (!dev)
		return POLLERR;

	poll_wait(fp, &dev->read_wq, wait);
	poll_wait(fp, &dev->write_wq, wait);

	if (dev->online)
		mask |= POLLOUT | POLLWRNORM;
	if (dev->rx_done)
		mask |= POLLIN | POLLRDNORM;
	return mask;
}

static long conn_gadget_ioctl(struct file *fp, unsigned int cmd,
			      unsigned long arg)
{
	struct conn_gadget_dev *dev = fp->private_data;
	const int list[4] = {
		CONN_GADGET_IOCTL_SUPPORT_LIST,
		CONN_GADGET_IOCTL_BIND_STATUS_BLOCK,
		CONN_GADGET_IOCTL_BIND_STATUS_NONBLOCK,
		0
	};
	int status;
	int ret;

	if (!dev)
		return -ENODEV;

	if (_IOC_TYPE(cmd) != 's' || _IOC_NR(cmd) > 2)
		return -EINVAL;

	switch (cmd) {
	case CONN_GADGET_IOCTL_SUPPORT_LIST:
		if (copy_to_user((void __user *)arg, list, sizeof(list)))
			return -EFAULT;
		return 0;

	case CONN_GADGET_IOCTL_BIND_STATUS_BLOCK:
		if (dev->ioctl_waiting)
			return -EBUSY;
		if (dev->prev_bind_status == dev->online) {
			dev->ioctl_waiting = 1;
			ret = wait_event_interruptible(dev->ioctl_wq,
						       dev->prev_bind_status != dev->online);
			dev->ioctl_waiting = 0;
			if (ret < 0)
				return ret;
		}
		dev->prev_bind_status = dev->online;
		status = dev->online ? 1 : 2;
		if (copy_to_user((void __user *)arg, &status, sizeof(status)))
			return -EFAULT;
		return 0;

	case CONN_GADGET_IOCTL_BIND_STATUS_NONBLOCK:
		status = dev->online ? 1 : 2;
		if (copy_to_user((void __user *)arg, &status, sizeof(status)))
			return -EFAULT;
		return 0;

	default:
		return -EINVAL;
	}
}

static int conn_gadget_open(struct inode *ip, struct file *fp)
{
	if (!_conn_gadget_dev)
		return -ENODEV;
	if (atomic_xchg(&_conn_gadget_dev->open_excl, 1))
		return -EBUSY;

	_conn_gadget_dev->error = 0;
	_conn_gadget_dev->read_aborted = 0;
	fp->private_data = _conn_gadget_dev;
	return 0;
}

static int conn_gadget_flush(struct file *fp, fl_owner_t id)
{
	struct conn_gadget_dev *dev = fp->private_data;

	if (dev) {
		dev->read_aborted = 1;
		wake_up_all(&dev->read_wq);
		wake_up_all(&dev->write_wq);
		wake_up_all(&dev->ioctl_wq);
	}
	return 0;
}

static int conn_gadget_release(struct inode *ip, struct file *fp)
{
	struct conn_gadget_dev *dev = fp->private_data;

	if (dev)
		atomic_set(&dev->open_excl, 0);
	return 0;
}

static const struct file_operations conn_gadget_fops = {
	.owner		= THIS_MODULE,
	.read		= conn_gadget_read,
	.write		= conn_gadget_write,
	.poll		= conn_gadget_poll,
	.unlocked_ioctl	= conn_gadget_ioctl,
	.compat_ioctl	= conn_gadget_ioctl,
	.open		= conn_gadget_open,
	.flush		= conn_gadget_flush,
	.release	= conn_gadget_release,
};

static struct miscdevice conn_gadget_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "android_ssusbcon",
	.fops	= &conn_gadget_fops,
};

static ssize_t bInterfaceProtocol_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct conn_gadget_dev *cdev = _conn_gadget_dev;
	u8 proto = cdev ? cdev->interface_protocol :
		   conn_gadget_interface_desc.bInterfaceProtocol;

	return scnprintf(buf, PAGE_SIZE, "%u\n", proto);
}

static ssize_t bInterfaceProtocol_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t size)
{
	unsigned int val = 0;

	if (kstrtouint(buf, 0, &val) || val < 1 || val > 3)
		return -EINVAL;

	conn_gadget_interface_desc.bInterfaceProtocol = (u8)val;
	if (_conn_gadget_dev)
		_conn_gadget_dev->interface_protocol = (u8)val;

	return size;
}
static DEVICE_ATTR_RW(bInterfaceProtocol);

static ssize_t usb_buffer_size_show(struct device *dev,
				    struct device_attribute *attr,
				    char *buf)
{
	/* ss_conn_daemon2 parses usb_buffer_size in KB (size * 1024 - 1) */
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 CONN_GADGET_BULK_BUFFER_SIZE / 1024);
}
static DEVICE_ATTR_RO(usb_buffer_size);

static ssize_t in_max_packet_size_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct conn_gadget_dev *cdev = _conn_gadget_dev;
	int maxp = (cdev && cdev->ep_in && cdev->ep_in->desc) ?
		   usb_endpoint_maxp(cdev->ep_in->desc) : 512;

	return scnprintf(buf, PAGE_SIZE, "%d\n", maxp);
}
static DEVICE_ATTR_RO(in_max_packet_size);

static ssize_t out_max_packet_size_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct conn_gadget_dev *cdev = _conn_gadget_dev;
	int maxp = (cdev && cdev->ep_out && cdev->ep_out->desc) ?
		   usb_endpoint_maxp(cdev->ep_out->desc) : 512;

	return scnprintf(buf, PAGE_SIZE, "%d\n", maxp);
}
static DEVICE_ATTR_RO(out_max_packet_size);

static struct attribute *conn_gadget_attrs[] = {
	&dev_attr_bInterfaceProtocol.attr,
	&dev_attr_usb_buffer_size.attr,
	&dev_attr_in_max_packet_size.attr,
	&dev_attr_out_max_packet_size.attr,
	NULL,
};

static const struct attribute_group conn_gadget_attr_group = {
	.attrs = conn_gadget_attrs,
};

static int conn_gadget_function_bind(struct usb_configuration *c,
				     struct usb_function *f)
{
	struct usb_composite_dev *cdev = c->cdev;
	struct conn_gadget_dev *dev =
		container_of(f, struct conn_gadget_dev, function);
	struct usb_ep *ep;
	struct usb_request *req;
	int id, i, ret;

	dev->cdev = cdev;
	id = usb_interface_id(c, f);
	if (id < 0)
		return id;

	conn_gadget_interface_desc.bInterfaceNumber = id;
	conn_gadget_interface_desc.bInterfaceProtocol = dev->interface_protocol;

	ep = usb_ep_autoconfig(cdev->gadget, &conn_gadget_fullspeed_in_desc);
	if (!ep)
		return -ENODEV;
	dev->ep_in = ep;

	ep = usb_ep_autoconfig(cdev->gadget, &conn_gadget_fullspeed_out_desc);
	if (!ep)
		return -ENODEV;
	dev->ep_out = ep;

	conn_gadget_highspeed_in_desc.bEndpointAddress =
		conn_gadget_fullspeed_in_desc.bEndpointAddress;
	conn_gadget_highspeed_out_desc.bEndpointAddress =
		conn_gadget_fullspeed_out_desc.bEndpointAddress;
	conn_gadget_superspeed_in_desc.bEndpointAddress =
		conn_gadget_fullspeed_in_desc.bEndpointAddress;
	conn_gadget_superspeed_out_desc.bEndpointAddress =
		conn_gadget_fullspeed_out_desc.bEndpointAddress;

	ret = usb_assign_descriptors(f, fs_conn_gadget_descs,
				     hs_conn_gadget_descs,
				     ss_conn_gadget_descs,
				     ss_conn_gadget_descs);
	if (ret)
		return ret;

	req = conn_gadget_request_new(dev->ep_out, CONN_GADGET_BULK_BUFFER_SIZE);
	if (!req) {
		usb_free_all_descriptors(f);
		return -ENOMEM;
	}
	req->complete = conn_gadget_complete_out;
	dev->rx_req = req;

	for (i = 0; i < CONN_GADGET_TX_REQ_MAX; i++) {
		req = conn_gadget_request_new(dev->ep_in,
					      CONN_GADGET_BULK_BUFFER_SIZE);
		if (!req)
			goto err_reqs;
		req->complete = conn_gadget_complete_in;
		conn_gadget_req_put(dev, &dev->tx_idle, req);
	}

	return 0;

err_reqs:
	while ((req = conn_gadget_req_get(dev, &dev->tx_idle)) != NULL)
		conn_gadget_request_free(req, dev->ep_in);
	conn_gadget_request_free(dev->rx_req, dev->ep_out);
	dev->rx_req = NULL;
	usb_free_all_descriptors(f);
	return -ENOMEM;
}

static void conn_gadget_function_unbind(struct usb_configuration *c,
					struct usb_function *f)
{
	struct conn_gadget_dev *dev =
		container_of(f, struct conn_gadget_dev, function);
	struct usb_request *req;

	dev->online = 0;
	dev->error = 1;
	wake_up_all(&dev->read_wq);
	wake_up_all(&dev->write_wq);
	wake_up_all(&dev->ioctl_wq);
	wake_up_all(&dev->unbind_wq);

	while ((req = conn_gadget_req_get(dev, &dev->tx_idle)) != NULL)
		conn_gadget_request_free(req, dev->ep_in);
	conn_gadget_request_free(dev->rx_req, dev->ep_out);
	dev->rx_req = NULL;
	usb_free_all_descriptors(f);
}

static int conn_gadget_function_set_alt(struct usb_function *f,
					unsigned int intf, unsigned int alt)
{
	struct conn_gadget_dev *dev =
		container_of(f, struct conn_gadget_dev, function);
	int ret;

	ret = config_ep_by_speed(dev->cdev->gadget, f, dev->ep_in);
	if (ret)
		return ret;
	ret = usb_ep_enable(dev->ep_in);
	if (ret)
		return ret;

	ret = config_ep_by_speed(dev->cdev->gadget, f, dev->ep_out);
	if (ret) {
		usb_ep_disable(dev->ep_in);
		return ret;
	}
	ret = usb_ep_enable(dev->ep_out);
	if (ret) {
		usb_ep_disable(dev->ep_in);
		return ret;
	}

	dev->online = 1;
	dev->error = 0;
	wake_up_all(&dev->read_wq);
	wake_up_all(&dev->write_wq);
	wake_up_all(&dev->ioctl_wq);
	return 0;
}

static void conn_gadget_function_disable(struct usb_function *f)
{
	struct conn_gadget_dev *dev =
		container_of(f, struct conn_gadget_dev, function);

	dev->online = 0;
	dev->error = 1;
	usb_ep_disable(dev->ep_in);
	usb_ep_disable(dev->ep_out);
	wake_up_all(&dev->read_wq);
	wake_up_all(&dev->write_wq);
	wake_up_all(&dev->ioctl_wq);
}

static void conn_gadget_attr_release(struct config_item *item)
{
	struct conn_gadget_instance *fi =
		container_of(to_config_group(item),
			     struct conn_gadget_instance, func_inst.group);

	usb_put_function_instance(&fi->func_inst);
}

static struct configfs_item_operations conn_gadget_item_ops = {
	.release = conn_gadget_attr_release,
};

static struct config_item_type conn_gadget_func_type = {
	.ct_item_ops	= &conn_gadget_item_ops,
	.ct_owner	= THIS_MODULE,
};

static int conn_gadget_set_inst_name(struct usb_function_instance *fi,
				     const char *name)
{
	struct conn_gadget_instance *ci =
		container_of(fi, struct conn_gadget_instance, func_inst);
	char *ptr;

	if (strlen(name) + 1 > MAX_INST_NAME_LEN)
		return -ENAMETOOLONG;

	ptr = kstrdup(name, GFP_KERNEL);
	if (!ptr)
		return -ENOMEM;

	ci->name = ptr;
	return 0;
}

static void conn_gadget_free_inst(struct usb_function_instance *fi)
{
	struct conn_gadget_instance *ci =
		container_of(fi, struct conn_gadget_instance, func_inst);
	struct conn_gadget_dev *dev = ci->dev;

	if (dev) {
		if (dev->sysfs_dev && !IS_ERR(dev->sysfs_dev)) {
			sysfs_remove_group(&dev->sysfs_dev->kobj,
					   &conn_gadget_attr_group);
			device_unregister(dev->sysfs_dev);
		}
		misc_deregister(&conn_gadget_device);
		if (_conn_gadget_dev == dev)
			_conn_gadget_dev = NULL;
		kfree(dev);
	}
	kfree(ci->name);
	kfree(ci);
}

static struct usb_function_instance *conn_gadget_alloc_inst(void)
{
	struct conn_gadget_instance *ci;
	struct conn_gadget_dev *dev;
	int ret;

	ci = kzalloc(sizeof(*ci), GFP_KERNEL);
	if (!ci)
		return ERR_PTR(-ENOMEM);

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev) {
		kfree(ci);
		return ERR_PTR(-ENOMEM);
	}

	spin_lock_init(&dev->lock);
	INIT_LIST_HEAD(&dev->tx_idle);
	init_waitqueue_head(&dev->read_wq);
	init_waitqueue_head(&dev->write_wq);
	init_waitqueue_head(&dev->unbind_wq);
	init_waitqueue_head(&dev->ioctl_wq);
	dev->interface_protocol = 1;

	ret = misc_register(&conn_gadget_device);
	if (ret) {
		kfree(dev);
		kfree(ci);
		return ERR_PTR(ret);
	}

	dev->sysfs_dev = create_function_device("f_conn_gadget");
	if (!IS_ERR_OR_NULL(dev->sysfs_dev)) {
		if (sysfs_create_group(&dev->sysfs_dev->kobj,
				       &conn_gadget_attr_group))
			pr_warn("conn_gadget: failed to create sysfs group\n");
	} else {
		dev->sysfs_dev = NULL;
	}

	_conn_gadget_dev = dev;
	ci->dev = dev;
	ci->func_inst.set_inst_name = conn_gadget_set_inst_name;
	ci->func_inst.free_func_inst = conn_gadget_free_inst;
	config_group_init_type_name(&ci->func_inst.group, "",
				    &conn_gadget_func_type);

	return &ci->func_inst;
}

static void conn_gadget_free(struct usb_function *f)
{
}

static struct usb_function *conn_gadget_alloc(struct usb_function_instance *fi)
{
	struct conn_gadget_instance *ci =
		container_of(fi, struct conn_gadget_instance, func_inst);
	struct conn_gadget_dev *dev = ci->dev;

	dev->function.name = "conn_gadget";
	dev->function.fs_descriptors = fs_conn_gadget_descs;
	dev->function.hs_descriptors = hs_conn_gadget_descs;
	dev->function.ss_descriptors = ss_conn_gadget_descs;
	dev->function.ssp_descriptors = ss_conn_gadget_descs;
	dev->function.bind = conn_gadget_function_bind;
	dev->function.unbind = conn_gadget_function_unbind;
	dev->function.set_alt = conn_gadget_function_set_alt;
	dev->function.disable = conn_gadget_function_disable;
	dev->function.free_func = conn_gadget_free;

	return &dev->function;
}

DECLARE_USB_FUNCTION_INIT(conn_gadget, conn_gadget_alloc_inst,
			  conn_gadget_alloc);

MODULE_DESCRIPTION("Samsung conn_gadget USB Function Driver");
MODULE_LICENSE("GPL");
