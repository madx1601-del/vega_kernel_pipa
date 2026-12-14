// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/rtc/sec_pon_alarm.c
 *
 * Samsung Power-On Alarm (/dev/power_on_alarm) compatibility driver
 * backed by the platform RTC (rtc0 / rtc-pm8xxx).
 */

#include <linux/alarmtimer.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/uaccess.h>

#define PON_ALARM_IOCTL_MASK	0xffffff0fU
#define PON_ALARM_SET_CMD	0x400e6107U
#define PON_ALARM_DATA_LEN	14

static DEFINE_MUTEX(pon_alarm_lock);
static unsigned char pon_alarm_triggered;
static char pon_alarm_last[PON_ALARM_DATA_LEN] = "0000000000000";

static int pon_alarm_parse_2d(const char *p)
{
	if (p[0] < '0' || p[0] > '9' || p[1] < '0' || p[1] > '9')
		return -EINVAL;
	return (p[0] - '0') * 10 + (p[1] - '0');
}

static int pon_alarm_set_rtc(const char *data)
{
	struct rtc_device *rtc;
	struct rtc_wkalrm alrm;
	struct rtc_time rtc_now;
	struct timespec64 real_now;
	int year, mon, day, hour, min, d1, d2;
	time64_t target_real, rtc_sec, delta, target_rtc;
	int mode;
	int ret;

	mode = (data[0] == '2') ? 2 : (data[0] == '1' ? 1 : 0);

	rtc = rtc_class_open(CONFIG_RTC_HCTOSYS_DEVICE);
	if (!rtc) {
		rtc = rtc_class_open("rtc0");
		if (!rtc)
			return -ENODEV;
	}

	memset(&alrm, 0, sizeof(alrm));
	if (!mode) {
		alrm.enabled = 0;
		ret = rtc_set_alarm(rtc, &alrm);
		goto out_close;
	}

	d1 = pon_alarm_parse_2d(data + 1);
	d2 = pon_alarm_parse_2d(data + 3);
	mon = pon_alarm_parse_2d(data + 5);
	day = pon_alarm_parse_2d(data + 7);
	hour = pon_alarm_parse_2d(data + 9);
	min = pon_alarm_parse_2d(data + 11);
	if (d1 < 0 || d2 < 0 || mon < 1 || mon > 12 ||
	    day < 1 || day > 31 || hour < 0 || hour > 23 ||
	    min < 0 || min > 59) {
		ret = -EINVAL;
		goto out_close;
	}

	year = d1 * 100 + d2;
	target_real = mktime64(year, mon, day, hour, min, 0);

	ret = rtc_read_time(rtc, &rtc_now);
	if (ret)
		goto out_close;

	ktime_get_real_ts64(&real_now);
	rtc_sec = rtc_tm_to_time64(&rtc_now);
	delta = real_now.tv_sec - rtc_sec;
	target_rtc = target_real - delta;
	if (target_rtc < 0)
		target_rtc = 0;

	rtc_time64_to_tm(target_rtc, &alrm.time);
	alrm.enabled = 1;
	ret = rtc_set_alarm(rtc, &alrm);

out_close:
	rtc_class_close(rtc);
	return ret;
}

static int pon_alarm_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int pon_alarm_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t pon_alarm_read(struct file *file, char __user *buf,
			      size_t count, loff_t *ppos)
{
	unsigned char val = pon_alarm_triggered ? '1' : '0';

	if (!count)
		return 0;
	if (copy_to_user(buf, &val, 1))
		return -EFAULT;
	return 1;
}

static long pon_alarm_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	char data[PON_ALARM_DATA_LEN];
	int ret = 0;

	if ((cmd & PON_ALARM_IOCTL_MASK) != PON_ALARM_SET_CMD)
		return -ENOTTY;

	if (copy_from_user(data, (void __user *)arg, PON_ALARM_DATA_LEN))
		return -EFAULT;

	data[PON_ALARM_DATA_LEN - 1] = '\0';

	mutex_lock(&pon_alarm_lock);
	strlcpy(pon_alarm_last, data, sizeof(pon_alarm_last));
	pon_alarm_triggered = (data[0] == '1' || data[0] == '2') ? 1 : 0;
	ret = pon_alarm_set_rtc(data);
	if (ret == -ENODEV)
		ret = 0;
	mutex_unlock(&pon_alarm_lock);

	return ret;
}

static const struct file_operations pon_alarm_fops = {
	.owner		= THIS_MODULE,
	.open		= pon_alarm_open,
	.release	= pon_alarm_release,
	.read		= pon_alarm_read,
	.unlocked_ioctl	= pon_alarm_ioctl,
	.compat_ioctl	= pon_alarm_ioctl,
};

static struct miscdevice pon_alarm_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "power_on_alarm",
	.fops	= &pon_alarm_fops,
};

static int __init sec_pon_alarm_init(void)
{
	return misc_register(&pon_alarm_device);
}
late_initcall(sec_pon_alarm_init);

static void __exit sec_pon_alarm_exit(void)
{
	misc_deregister(&pon_alarm_device);
}
module_exit(sec_pon_alarm_exit);

MODULE_DESCRIPTION("Samsung Power-On Alarm Driver");
MODULE_LICENSE("GPL");
