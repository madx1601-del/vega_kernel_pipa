/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_INPUT_BOOSTER_H
#define _LINUX_INPUT_BOOSTER_H

enum ib_device_type {
	IB_KEY = 0,
	IB_TOUCHKEY = 1,
	IB_TOUCH = 2,
	IB_MULTITOUCH = 3,
	IB_KEYBOARD = 4,
	IB_MOUSE = 5,
	IB_MOUSE_WHEEL = 6,
	IB_HOVER = 7,
	IB_MAX_DEVICE,
};

#endif /* _LINUX_INPUT_BOOSTER_H */
