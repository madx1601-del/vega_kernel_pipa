// SPDX-License-Identifier: GPL-2.0
/*
 * Virtual multi-touch touchpad input device for Samsung DeX ("sec_touchpad").
 *
 * Samsung's InputReader detects an internal (non-external) input device named
 * "sec_touchpad" and passes its /dev/input/eventX path to
 * InputDispatcher::setTouchpadPath(). When tablet-as-touchpad is active,
 * InputDispatcher::consumeVirtualTouchpadTouchscreenLocked() and
 * convertEventToTouchpad() write raw ABS_MT_* and BTN_TOOL_* evdev events
 * directly into that node.
 *
 * Copyright (C) 2026 Xiaomi Pad 6 (pipa) One UI 8 port
 */

#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/module.h>

#define SEC_TOUCHPAD_NAME	"sec_touchpad"
#define SEC_TOUCHPAD_PHYS	"sec_touchpad/input0"
#define SEC_TOUCHPAD_VENDOR	0x04e8
#define SEC_TOUCHPAD_PRODUCT	0x0001
#define SEC_TOUCHPAD_VERSION	0x0001

#define SEC_TOUCHPAD_MAX_SLOTS	10
#define SEC_TOUCHPAD_MAX_COORD	2879
#define SEC_TOUCHPAD_RES	12	/* ~309 DPI / 25.4 mm/in */

static struct input_dev *sec_touchpad_dev;

static int __init sec_touchpad_init(void)
{
	struct input_dev *dev;
	int err;

	dev = input_allocate_device();
	if (!dev)
		return -ENOMEM;

	dev->name = SEC_TOUCHPAD_NAME;
	dev->phys = SEC_TOUCHPAD_PHYS;
	dev->id.bustype = BUS_VIRTUAL;
	dev->id.vendor = SEC_TOUCHPAD_VENDOR;
	dev->id.product = SEC_TOUCHPAD_PRODUCT;
	dev->id.version = SEC_TOUCHPAD_VERSION;

	__set_bit(EV_SYN, dev->evbit);
	__set_bit(EV_KEY, dev->evbit);
	__set_bit(EV_ABS, dev->evbit);

	/*
	 * Square 0..2879 range avoids clipping in both portrait (1800x2880)
	 * and landscape (2880x1800) TouchpadActivity orientations while
	 * preserving real panel resolution (12 units/mm) for gesture scaling.
	 * Set MT X/Y params before input_mt_init_slots() so copy_abs()
	 * mirrors them (including resolution) onto ABS_X / ABS_Y.
	 */
	input_set_abs_params(dev, ABS_MT_POSITION_X, 0, SEC_TOUCHPAD_MAX_COORD,
			     0, 0);
	input_abs_set_res(dev, ABS_MT_POSITION_X, SEC_TOUCHPAD_RES);
	input_set_abs_params(dev, ABS_MT_POSITION_Y, 0, SEC_TOUCHPAD_MAX_COORD,
			     0, 0);
	input_abs_set_res(dev, ABS_MT_POSITION_Y, SEC_TOUCHPAD_RES);

	/*
	 * INPUT_MT_POINTER sets INPUT_PROP_POINTER, ABS_MT_SLOT (0..9),
	 * ABS_MT_TRACKING_ID, BTN_TOUCH, BTN_TOOL_FINGER, BTN_TOOL_DOUBLETAP,
	 * BTN_TOOL_TRIPLETAP, BTN_TOOL_QUADTAP, and BTN_TOOL_QUINTTAP (0x148).
	 */
	err = input_mt_init_slots(dev, SEC_TOUCHPAD_MAX_SLOTS, INPUT_MT_POINTER);
	if (err) {
		pr_err("sec_touchpad: failed to init MT slots: %d\n", err);
		goto err_free_dev;
	}

	err = input_register_device(dev);
	if (err) {
		pr_err("sec_touchpad: failed to register input device: %d\n",
		       err);
		goto err_destroy_slots;
	}

	sec_touchpad_dev = dev;
	pr_info("sec_touchpad: registered virtual touchpad (0..%d, res=%d, slots=%d)\n",
		SEC_TOUCHPAD_MAX_COORD, SEC_TOUCHPAD_RES,
		SEC_TOUCHPAD_MAX_SLOTS);
	return 0;

err_destroy_slots:
	input_mt_destroy_slots(dev);
err_free_dev:
	input_free_device(dev);
	return err;
}

static void __exit sec_touchpad_exit(void)
{
	if (sec_touchpad_dev) {
		input_unregister_device(sec_touchpad_dev);
		sec_touchpad_dev = NULL;
	}
}

module_init(sec_touchpad_init);
module_exit(sec_touchpad_exit);

MODULE_DESCRIPTION("Virtual touchpad input device for Samsung DeX");
MODULE_LICENSE("GPL v2");
