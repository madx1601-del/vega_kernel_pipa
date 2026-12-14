/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_USB_NOTIFY_H__
#define __LINUX_USB_NOTIFY_H__

#include <linux/notifier.h>
#include <linux/types.h>

enum otg_notify_events {
	NOTIFY_EVENT_NONE = 0,
	NOTIFY_EVENT_VBUS = 1,
	NOTIFY_EVENT_HOST = 2,
	NOTIFY_EVENT_CHARGER = 3,
	NOTIFY_EVENT_SMARTDOCK_TA = 4,
	NOTIFY_EVENT_SMARTDOCK_USB = 5,
	NOTIFY_EVENT_AUDIODOCK = 6,
	NOTIFY_EVENT_LANHUB = 7,
	NOTIFY_EVENT_LANHUB_TA = 8,
	NOTIFY_EVENT_MMDOCK = 9,
	NOTIFY_EVENT_HMT = 10,
	NOTIFY_EVENT_GAMEPAD = 11,
	NOTIFY_EVENT_POGO = 12,
	NOTIFY_EVENT_HOST_RELOAD = 13,
	NOTIFY_EVENT_DRIVE_VBUS = 14,
	NOTIFY_EVENT_ALL_DISABLE = 15,
	NOTIFY_EVENT_HOST_DISABLE = 16,
	NOTIFY_EVENT_CLIENT_DISABLE = 17,
	NOTIFY_EVENT_MDM_ON_OFF = 18,
	NOTIFY_EVENT_OVERCURRENT = 20,
	NOTIFY_EVENT_SMSC_OVC = 21,
	NOTIFY_EVENT_SMTD_EXT_CURRENT = 22,
	NOTIFY_EVENT_CFC_RESET = 23,
	NOTIFY_EVENT_DR_SWAP = 24,
	NOTIFY_EVENT_VBUS_RESET = 32,
	NOTIFY_EVENT_VBUS_POWER = 33,
	NOTIFY_EVENT_PREPARE_VBUS_POWER = 34,
};

enum otg_notify_block_type {
	NOTIFY_BLOCK_TYPE_NONE = 0,
	NOTIFY_BLOCK_TYPE_HOST = 1,
	NOTIFY_BLOCK_TYPE_CLIENT = 2,
	NOTIFY_BLOCK_TYPE_ALL = 3,
};

struct otg_notify {
	int (*set_host)(bool enable);
	int (*set_peripheral)(bool enable);
	int (*vbus_drive)(bool enable);
	void (*set_ldo_onoff)(void *data, unsigned int onoff);
	int is_wakelock;
	int is_host_wakelock;
	int unsupport_host;
	int smsc_ovc_poll_sec;
	int auto_drive_vbus;
	int booting_delay_sec;
	int disable_control;
	int device_check_sec;
	int pre_peri_delay_us;
	int (*set_chg_current)(int state);
	void *o_data;
};

#ifdef CONFIG_USB_NOTIFY_LAYER
extern struct otg_notify *get_otg_notify(void);
extern int set_otg_notify(struct otg_notify *n);
extern void put_otg_notify(struct otg_notify *n);
extern int send_otg_notify(struct otg_notify *n, int event, int enable);
extern int is_blocked(struct otg_notify *n, int type);
extern bool sec_usb_notify_data_enabled(void);
extern int sec_usb_notify_max_speed(void);
extern void sec_usb_notify_register_ctrl(void (*cb)(void *ctx, bool data_en,
						    bool host_blocked,
						    bool client_blocked),
					 void *ctx);
#else
static inline struct otg_notify *get_otg_notify(void) { return NULL; }
static inline int set_otg_notify(struct otg_notify *n) { return 0; }
static inline void put_otg_notify(struct otg_notify *n) {}
static inline int send_otg_notify(struct otg_notify *n, int event, int enable)
{
	return 0;
}
static inline int is_blocked(struct otg_notify *n, int type) { return 0; }
static inline bool sec_usb_notify_data_enabled(void) { return true; }
static inline int sec_usb_notify_max_speed(void) { return 0; }
static inline void sec_usb_notify_register_ctrl(
	void (*cb)(void *ctx, bool data_en, bool host_blocked,
		   bool client_blocked),
	void *ctx) {}
#endif

#endif /* __LINUX_USB_NOTIFY_H__ */
