// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *  HID driver for the Xiaomi Mi Pad 5 keyboard.
 *
 *  Copyright (c) 2024 Sebastiano Barezzi <seba@sebaubuntu.dev>
 */

/**
 * This driver is needed to support the Xiaomi Mi Pad 5 keyboard due to their engineering mess.
 * The keyboard controller is in the tablet, and the keyboard connects through pogo pins.
 * The controllers appears as a USB HID device, but without being aware of its presence.
 * The driver, thanks to the original Xiaomi driver needed for power juice, will add and remove the
 * Linux input device when the keyboard is connected and disconnected.
 */

#include <linux/hid.h>
#include <linux/input.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/usb.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/input/usbkbd-xiaomi.h>

#include "../hid-ids.h"

#define NANOSIC_CTRL		2
#define NANOSIC_EVENTS		3
#define NANOSIC_REPORT_LEN	64
#define NANOSIC_ATTEMPTS	4

struct xiaomi_priv {
	struct list_head list;
	struct hid_device *hdev;
	u8 ifnum;
	u8 failures;
	bool enabled;
};

/* The tablet has one internal 8031 bridge with four USB interfaces. */
static LIST_HEAD(instances);
static DEFINE_MUTEX(instances_lock);
static struct hid_device *ctrl;

/* Reports arrive in interrupt context, including during an output report. */
static DEFINE_SPINLOCK(state_lock);
static bool powered;
static bool connected;
static bool have_state;
static bool refresh_pending;
static bool awaiting_reply;
static unsigned int attempts;

static void xiaomi_query(struct work_struct *work);
static void xiaomi_update_inputs(struct work_struct *work);
static DECLARE_DELAYED_WORK(query_work, xiaomi_query);
static DECLARE_DELAYED_WORK(input_work, xiaomi_update_inputs);

static void xiaomi_request_query(unsigned int delay)
{
	unsigned long flags;

	spin_lock_irqsave(&state_lock, flags);
	if (powered) {
		refresh_pending = true;
		awaiting_reply = false;
		attempts = NANOSIC_ATTEMPTS;
		mod_delayed_work(system_freezable_wq, &query_work, msecs_to_jiffies(delay));
	}
	spin_unlock_irqrestore(&state_lock, flags);
}

void xiaomi_keyboard_request_state_query(void)
{
	xiaomi_request_query(50);
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_request_state_query);

bool xiaomi_keyboard_is_pogo_connected(void)
{
	unsigned long flags;
	bool state;

	spin_lock_irqsave(&state_lock, flags);
	state = connected;
	spin_unlock_irqrestore(&state_lock, flags);

	return state;
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_is_pogo_connected);

static int xiaomi_send_query(struct hid_device *hdev)
{
	static const u8 query[] = { 0x4e, 0x31, 0x80, 0x38, 0xa1, 0x01, 0x01, 0xda };
	struct usb_interface *intf = to_usb_interface(hdev->dev.parent);
	struct usb_device *udev = interface_to_usbdev(intf);
	struct usb_endpoint_descriptor *ep;
	int ret, actual;
	u8 *buf;

	ret = usb_find_int_out_endpoint(intf->cur_altsetting, &ep);
	if (ret)
		return ret;
	buf = kzalloc(NANOSIC_REPORT_LEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, query, sizeof(query));
	ret = hid_hw_power(hdev, PM_HINT_FULLON);
	if (!ret) {
		/* Bound the wait under instances_lock, including on lid close. */
		ret = usb_interrupt_msg(udev, usb_sndintpipe(udev, usb_endpoint_num(ep)),
					buf, NANOSIC_REPORT_LEN, &actual, 150);
		hid_hw_power(hdev, PM_HINT_NORMAL);
		if (!ret && actual != NANOSIC_REPORT_LEN)
			ret = -EIO;
	}
	kfree(buf);
	return ret;
}

static void xiaomi_query(struct work_struct *work)
{
	unsigned long flags;
	int ret;

	guard(mutex)(&instances_lock);
	spin_lock_irqsave(&state_lock, flags);
	if (!powered)
		goto unlock;

	if (!attempts) {
		/* A silent bridge must not permanently disable a working keyboard. */
		if (!have_state) {
			connected = true;
			mod_delayed_work(system_freezable_wq, &input_work, 0);
		}
		goto unlock;
	}
	attempts--;
	refresh_pending = false;
	awaiting_reply = !!ctrl;
	spin_unlock_irqrestore(&state_lock, flags);

	if (ctrl) {
		ret = xiaomi_send_query(ctrl);
		if (ret)
			hid_dbg(ctrl, "pogo query failed: %d\n", ret);
	}

	spin_lock_irqsave(&state_lock, flags);
	if (attempts || !have_state)
		queue_delayed_work(system_freezable_wq, &query_work, msecs_to_jiffies(400));
unlock:
	spin_unlock_irqrestore(&state_lock, flags);
}

static int xiaomi_raw_event(struct hid_device *hdev, struct hid_report *report,
			    u8 *data, int size)
{
	struct xiaomi_priv *priv = hid_get_drvdata(hdev);
	unsigned long flags;
	bool attached, confirm = false;
	u8 status;

	if (priv->ifnum < NANOSIC_CTRL)
		return priv->enabled ? 0 : -ENODEV;
	if (report->type != HID_INPUT_REPORT ||
	    size < 10 || data[2] != 0x38 || data[4] != 0xa2)
		return 0;
	if (!(data[0] == 0x24 && data[3] == 0x80) && data[0] != 0x26)
		return 0;

	status = data[9];
	if ((size >= 19 && data[18] == 1) || !(status & BIT(1)) ||
	    (status & 0x63) == 0x43)
		attached = false;
	else if ((status & 0x63) == 0x23)
		attached = true;
	else
		return 0;

	spin_lock_irqsave(&state_lock, flags);
	if (powered) {
		/* An unsolicited 0x26 event supersedes the previous query. */
		if (data[0] == 0x24 && !awaiting_reply && have_state) {
			confirm = connected != attached && !refresh_pending;
			goto unlock;
		}
		awaiting_reply = false;
		have_state = true;
		/* A reply in flight cannot satisfy an IRQ we haven't queried yet. */
		if (!refresh_pending)
			attempts = 0;
		if (connected != attached) {
			connected = attached;
			mod_delayed_work(system_freezable_wq, &input_work, 0);
		}
	}
unlock:
	spin_unlock_irqrestore(&state_lock, flags);
	if (confirm)
		xiaomi_keyboard_request_state_query();
	return 0;
}

/* Keep the transport and HID report ordering alive for the USB lifetime. */
static void xiaomi_toggle_input(struct xiaomi_priv *priv, bool enable)
{
	struct hid_device *hdev = priv->hdev;
	struct hid_report *report;
	unsigned int i;

	if (enable) {
		/* A modifier held across unplug must produce a fresh key press. */
		list_for_each_entry(report, &hdev->report_enum[HID_INPUT_REPORT].report_list,
				    list) {
			for (i = 0; i < report->maxfield; i++) {
				struct hid_field *field = report->field[i];

				memset(field->value, 0,
				       sizeof(*field->value) * field->report_count);
			}
		}
		if (hidinput_connect(hdev, 0)) {
			if (++priv->failures < NANOSIC_ATTEMPTS)
				mod_delayed_work(system_freezable_wq, &input_work,
						 msecs_to_jiffies(250));
			else
				hid_err(hdev, "cannot register keyboard input\n");
			return;
		}
		hdev->claimed |= HID_CLAIMED_INPUT;
	} else {
		hdev->claimed &= ~HID_CLAIMED_INPUT;
		hidinput_disconnect(hdev);
	}

	priv->failures = 0;
	priv->enabled = enable;
}

static void xiaomi_apply_inputs(void)
{
	struct xiaomi_priv *instance;
	unsigned long flags;
	bool enable;

	lockdep_assert_held(&instances_lock);
	spin_lock_irqsave(&state_lock, flags);
	enable = powered && connected;
	spin_unlock_irqrestore(&state_lock, flags);

	list_for_each_entry(instance, &instances, list) {
		struct hid_device *hdev = instance->hdev;

		if (!enable)
			instance->failures = 0;
		if (instance->ifnum >= NANOSIC_CTRL || enable == instance->enabled ||
		    instance->failures >= NANOSIC_ATTEMPTS)
			continue;
		/* Remove takes this semaphore before instances_lock. Never wait. */
		if (down_trylock(&hdev->driver_input_lock)) {
			mod_delayed_work(system_freezable_wq, &input_work, msecs_to_jiffies(20));
			continue;
		}
		xiaomi_toggle_input(instance, enable);
		up(&hdev->driver_input_lock);
	}
}

static void xiaomi_update_inputs(struct work_struct *work)
{
	guard(mutex)(&instances_lock);
	xiaomi_apply_inputs();
}

/* Accessories and lid policy own bridge power, independently of attachment. */
void xiaomi_keyboard_connection_change(bool on)
{
	unsigned long flags;

	guard(mutex)(&instances_lock);
	spin_lock_irqsave(&state_lock, flags);
	powered = on;
	if (!on) {
		connected = false;
		have_state = false;
		refresh_pending = false;
		awaiting_reply = false;
		attempts = 0;
	}
	spin_unlock_irqrestore(&state_lock, flags);

	if (on)
		xiaomi_request_query(150);
	else
		cancel_delayed_work(&query_work);
	xiaomi_apply_inputs();
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_connection_change);

static int xiaomi_input_configured(struct hid_device *hdev,
				   struct hid_input *hi)
{
	struct input_dev *input = hi->input;

	// Drop EV_REL, the keyboard doesn't have a touchpad
	__clear_bit(EV_REL, input->evbit);

	return 0;
}

static int xiaomi_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	struct usb_interface *intf;
	struct xiaomi_priv *priv;
	int ret;

	if (!hid_is_usb(hdev)) {
		ret = -EINVAL;
		goto err_1;
	}

	priv = kzalloc(sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		ret = -ENOMEM;
		goto err_1;
	}

	priv->hdev = hdev;
	intf = to_usb_interface(hdev->dev.parent);
	priv->ifnum = intf->cur_altsetting->desc.bInterfaceNumber;
	if (priv->ifnum > NANOSIC_EVENTS) {
		ret = -ENODEV;
		goto err_2;
	}

	hid_set_drvdata(hdev, priv);

	ret = hid_parse(hdev);
	if (ret) {
		hid_err(hdev, "hid_parse failed\n");
		goto err_2;
	}

	ret = hid_hw_start(hdev, HID_CONNECT_HIDRAW);
	if (ret)
		goto err_2;
	if (priv->ifnum >= NANOSIC_CTRL) {
		ret = hid_hw_open(hdev);
		if (ret) {
			hid_hw_stop(hdev);
			goto err_2;
		}
	}

	mutex_lock(&instances_lock);
	list_add(&priv->list, &instances);
	if (priv->ifnum == NANOSIC_CTRL)
		ctrl = hdev;
	xiaomi_request_query(150);
	mod_delayed_work(system_freezable_wq, &input_work, 0);
	mutex_unlock(&instances_lock);

	return 0;

err_2:
	hid_set_drvdata(hdev, NULL);
	kfree(priv);
err_1:
	return ret;
}

static void xiaomi_remove(struct hid_device *hdev)
{
	struct xiaomi_priv *priv = hid_get_drvdata(hdev);
	unsigned long flags;

	mutex_lock(&instances_lock);
	list_del(&priv->list);
	if (ctrl == hdev || list_empty(&instances)) {
		ctrl = NULL;
		spin_lock_irqsave(&state_lock, flags);
		/* Losing IF2 alone says nothing about the physical attachment. */
		if (list_empty(&instances)) {
			have_state = false;
			connected = false;
		}
		attempts = 0;
		refresh_pending = false;
		awaiting_reply = false;
		spin_unlock_irqrestore(&state_lock, flags);
		cancel_delayed_work(&query_work);
		if (!list_empty(&instances)) {
			xiaomi_request_query(150);
			mod_delayed_work(system_freezable_wq, &input_work, 0);
		}
	}
	mutex_unlock(&instances_lock);

	if (priv->ifnum >= NANOSIC_CTRL)
		hid_hw_close(hdev);
	hid_hw_stop(hdev);
	hid_set_drvdata(hdev, NULL);
	kfree(priv);
}

static const struct hid_device_id xiaomi_keyboard[] = {
	{
		HID_USB_DEVICE(USB_VENDOR_ID_NANO_IC, 0x3FFC),
	},
	{}
};
MODULE_DEVICE_TABLE(hid, xiaomi_keyboard);

static struct hid_driver hid_xiaomi_keyboard = {
	.name = "hid-xiaomi-keyboard",
	.id_table = xiaomi_keyboard,
	.probe = xiaomi_probe,
	.remove = xiaomi_remove,
	.raw_event = xiaomi_raw_event,
	.input_configured = xiaomi_input_configured,
};

static int __init xiaomi_keyboard_init(void)
{
	return hid_register_driver(&hid_xiaomi_keyboard);
}
module_init(xiaomi_keyboard_init);

static void __exit xiaomi_keyboard_exit(void)
{
	hid_unregister_driver(&hid_xiaomi_keyboard);
	cancel_delayed_work_sync(&query_work);
	cancel_delayed_work_sync(&input_work);
}
module_exit(xiaomi_keyboard_exit);

MODULE_AUTHOR("Sebastiano Barezzi <seba@sebaubuntu.dev>");
MODULE_DESCRIPTION("Xiaomi Mi Pad 5 keyboard HID driver");
MODULE_LICENSE("GPL");
