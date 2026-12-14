// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/usb/notify/usb_notifier_qcom.c
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/usb_notify.h>

static struct otg_notify qcom_otg_notify = {
	.is_wakelock		= 1,
	.is_host_wakelock	= 1,
	.auto_drive_vbus	= 1,
};

static int __init usb_notifier_qcom_init(void)
{
	return set_otg_notify(&qcom_otg_notify);
}
late_initcall(usb_notifier_qcom_init);

static void __exit usb_notifier_qcom_exit(void)
{
	put_otg_notify(&qcom_otg_notify);
}
module_exit(usb_notifier_qcom_exit);

MODULE_DESCRIPTION("Samsung QCOM USB Notifier Bridge");
MODULE_LICENSE("GPL");
