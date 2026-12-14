// SPDX-License-Identifier: GPL-2.0
/*
 * techpack/display/msm/dp/secdp_sysfs.c
 *
 * Samsung DeX DisplayPort sysfs compatibility (/sys/class/dp_sec/*)
 * bridged cleanly onto QCOM msm-dp-display.
 */

#ifdef CONFIG_SEC_DISPLAYPORT

#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <drm/drm_edid.h>

#include "dp_display.h"
#include "dp_panel.h"
#include "sde_edid_parser.h"

struct secdp_sysfs_state {
	struct class *dp_sec_class;
	struct device *dp_sec_dev;
	struct mutex lock;
	int dex_prev;
	int dex_curr;
	int dex_status;
	bool dex_adapter_skip;
	u8 hw_ver;
	u8 sw_ver_major;
	u8 sw_ver_minor;
	u32 dp_error_status;
	char err_data_buf[256];
};

static struct secdp_sysfs_state secdp_state = {
	.lock = __MUTEX_INITIALIZER(secdp_state.lock),
	.hw_ver = 0x10,
	.sw_ver_major = 0x01,
	.sw_ver_minor = 0x01,
	.err_data_buf = "no error\n",
};

void secdp_sysfs_record_error(int err)
{
	mutex_lock(&secdp_state.lock);
	secdp_state.dp_error_status = err ? (u32)err : 0;
	scnprintf(secdp_state.err_data_buf, sizeof(secdp_state.err_data_buf),
		  "dp error: %d\n", err);
	mutex_unlock(&secdp_state.lock);
}

static ssize_t dex_show(struct class *class, struct class_attribute *attr,
			char *buf)
{
	bool connected;
	int out;

	connected = dp_display_sec_is_connected();

	mutex_lock(&secdp_state.lock);
	if (!connected) {
		secdp_state.dex_prev = 0;
		secdp_state.dex_curr = 0;
		secdp_state.dex_status = 0;
	}
	out = secdp_state.dex_status;
	if (secdp_state.dex_status == 2)
		secdp_state.dex_status = secdp_state.dex_curr;
	mutex_unlock(&secdp_state.lock);

	return scnprintf(buf, PAGE_SIZE, "%d\n", out);
}

static ssize_t dex_store(struct class *class, struct class_attribute *attr,
			 const char *buf, size_t count)
{
	char tmp[64];
	char *p, *tok;
	unsigned int val = 0;
	bool need_hpd = false;

	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	p = strim(tmp);

	if (!strncmp(p, "SkipAdapterCheck,", 17)) {
		if (kstrtouint(p + 17, 0, &val))
			return -EINVAL;
		mutex_lock(&secdp_state.lock);
		secdp_state.dex_adapter_skip = (val != 0);
		mutex_unlock(&secdp_state.lock);
		return count;
	}

	if (!strncmp(p, "HMD,", 4))
		return count;

	tok = strsep(&p, ",");
	if (!tok || kstrtouint(tok, 0, &val))
		return -EINVAL;

	mutex_lock(&secdp_state.lock);
	secdp_state.dex_prev = secdp_state.dex_curr;
	secdp_state.dex_curr = (int)(val & 0xf);
	if (secdp_state.dex_curr != secdp_state.dex_prev &&
	    dp_display_sec_is_connected()) {
		secdp_state.dex_status = 2;
		need_hpd = true;
	} else {
		secdp_state.dex_status = secdp_state.dex_curr;
	}
	mutex_unlock(&secdp_state.lock);

	if (need_hpd)
		dp_display_sec_trigger_hpd_reconnect();

	return count;
}
static CLASS_ATTR_RW(dex);

static ssize_t dex_ver_show(struct class *class, struct class_attribute *attr,
			    char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%02X%02X\n",
			 secdp_state.sw_ver_major,
			 secdp_state.sw_ver_minor);
}
static CLASS_ATTR_RO(dex_ver);

static ssize_t monitor_info_show(struct class *class,
				 struct class_attribute *attr, char *buf)
{
	char vendor[4] = "SEC";
	u16 prod_code = 0;
	u32 serial = 0;

	if (dp_display_sec_get_monitor_info(vendor, &prod_code, &serial) < 0)
		return 0;

	return scnprintf(buf, PAGE_SIZE, "%s,0x%x,0x%x\n",
			 vendor, prod_code, serial);
}
static CLASS_ATTR_RO(monitor_info);

static ssize_t dp_error_info_show(struct class *class,
				  struct class_attribute *attr, char *buf)
{
	ssize_t ret = 0;

	mutex_lock(&secdp_state.lock);
	if (secdp_state.dp_error_status)
		ret = scnprintf(buf, PAGE_SIZE, "%s", secdp_state.err_data_buf);
	mutex_unlock(&secdp_state.lock);

	return ret;
}

static ssize_t dp_error_info_store(struct class *class,
				   struct class_attribute *attr,
				   const char *buf, size_t count)
{
	if (count > 0 && (buf[0] == 'c' || buf[0] == 'C')) {
		mutex_lock(&secdp_state.lock);
		secdp_state.dp_error_status = 0;
		mutex_unlock(&secdp_state.lock);
	}
	return count;
}
static CLASS_ATTR_RW(dp_error_info);

static ssize_t dp_sbu_sw_sel_show(struct class *class,
				  struct class_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "0\n");
}

static ssize_t dp_sbu_sw_sel_store(struct class *class,
				   struct class_attribute *attr,
				   const char *buf, size_t count)
{
	return count;
}
static CLASS_ATTR_RW(dp_sbu_sw_sel);

static struct attribute *secdp_class_attrs[] = {
	&class_attr_dex.attr,
	&class_attr_dex_ver.attr,
	&class_attr_monitor_info.attr,
	&class_attr_dp_error_info.attr,
	&class_attr_dp_sbu_sw_sel.attr,
	NULL,
};
ATTRIBUTE_GROUPS(secdp_class);

static struct class secdp_class = {
	.name		= "dp_sec",
	.owner		= THIS_MODULE,
	.class_groups	= secdp_class_groups,
};

int secdp_sysfs_init(void)
{
	int rc;

	if (secdp_state.dp_sec_class)
		return 0;

	rc = class_register(&secdp_class);
	if (rc) {
		pr_err("secdp_sysfs: class_register failed: %d\n", rc);
		return rc;
	}
	secdp_state.dp_sec_class = &secdp_class;
	return 0;
}

void secdp_sysfs_deinit(void)
{
	if (secdp_state.dp_sec_class) {
		class_unregister(&secdp_class);
		secdp_state.dp_sec_class = NULL;
	}
}

#endif /* CONFIG_SEC_DISPLAYPORT */
