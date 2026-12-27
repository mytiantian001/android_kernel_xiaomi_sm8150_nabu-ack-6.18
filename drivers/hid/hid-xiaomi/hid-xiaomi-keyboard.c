// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * HID driver for the Xiaomi Mi Pad 5 keyboard (Nanosic 8031 USB-pogo bridge).
 * Copyright (c) 2024 Sebastiano Barezzi <seba@sebaubuntu.dev>
 */

#include <linux/hid.h>
#include <linux/input.h>
#include <linux/jiffies.h>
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

#define NANOSIC_REPORT_LEN	64
#define NANOSIC_IF_KBD		0
#define NANOSIC_IF_AUX		1
#define NANOSIC_IF_CTRL		2
#define NANOSIC_QUERY_DELAY_MS	150
#define NANOSIC_IRQ_DEBOUNCE_MS	50
#define NANOSIC_RETRY_DELAY_MS	400
#define NANOSIC_MAX_RETRIES	3

struct xiaomi_priv {
	struct list_head list;
	struct hid_device *hdev;
	u8 ifnum;
	bool is_input_if;
	bool is_ctrl_if;
	bool enabled;
};

static LIST_HEAD(instances);
static DEFINE_MUTEX(instances_lock);
static DEFINE_SPINLOCK(state_lock);

static struct hid_device *ctrl_hdev;
static bool mcu_powered;
static bool pogo_connected;
static bool state_synced;
static int query_retries;

static const u8 cmd_get_connect_state[8] = {
	0x4e, 0x31, 0x80, 0x38, 0xa1, 0x01, 0x01, 0xda,
};

static void xiaomi_toggle_work_fn(struct work_struct *work);
static void xiaomi_query_work_fn(struct work_struct *work);
static DECLARE_WORK(toggle_work, xiaomi_toggle_work_fn);
static DECLARE_DELAYED_WORK(query_work, xiaomi_query_work_fn);

static bool xiaomi_should_enable_inputs(void)
{
	unsigned long flags;
	bool enable;

	spin_lock_irqsave(&state_lock, flags);
	enable = mcu_powered && pogo_connected;
	spin_unlock_irqrestore(&state_lock, flags);
	return enable;
}

static void xiaomi_safe_toggle(struct hid_device *hdev, bool enable)
{
	struct xiaomi_priv *priv = hid_get_drvdata(hdev);

	if (!priv->is_input_if || priv->enabled == enable)
		return;

	if (enable) {
		if (hid_hw_start(hdev, HID_CONNECT_DEFAULT)) {
			hid_err(hdev, "hid_hw_start failed\n");
			return;
		}
	} else {
		hid_hw_stop(hdev);
	}
	priv->enabled = enable;
}

static void xiaomi_toggle_work_fn(struct work_struct *work)
{
	struct xiaomi_priv *instance;
	bool enable = xiaomi_should_enable_inputs();

	mutex_lock(&instances_lock);
	list_for_each_entry(instance, &instances, list) {
		if (instance->is_input_if)
			xiaomi_safe_toggle(instance->hdev, enable);
	}
	mutex_unlock(&instances_lock);
}

static void xiaomi_query_work_fn(struct work_struct *work)
{
	u8 *buf;
	int ret;
	unsigned long flags;
	bool need_retry = false;

	buf = kzalloc(NANOSIC_REPORT_LEN, GFP_KERNEL);
	if (!buf)
		return;
	memcpy(buf, cmd_get_connect_state, sizeof(cmd_get_connect_state));

	mutex_lock(&instances_lock);
	if (ctrl_hdev && mcu_powered) {
		ret = hid_hw_output_report(ctrl_hdev, buf, NANOSIC_REPORT_LEN);
		if (ret < 0)
			hid_warn(ctrl_hdev, "connect state query failed: %d\n", ret);
	}
	mutex_unlock(&instances_lock);
	kfree(buf);

	spin_lock_irqsave(&state_lock, flags);
	if (mcu_powered && !state_synced && query_retries < NANOSIC_MAX_RETRIES) {
		query_retries++;
		need_retry = true;
	}
	spin_unlock_irqrestore(&state_lock, flags);

	if (need_retry)
		schedule_delayed_work(&query_work,
				      msecs_to_jiffies(NANOSIC_RETRY_DELAY_MS));
}

void xiaomi_keyboard_connection_change(bool powered)
{
	struct xiaomi_priv *instance;
	unsigned long flags;
	bool has_ctrl;

	spin_lock_irqsave(&state_lock, flags);
	mcu_powered = powered;
	if (!powered) {
		pogo_connected = false;
		state_synced = false;
		query_retries = 0;
	}
	spin_unlock_irqrestore(&state_lock, flags);

	mutex_lock(&instances_lock);
	has_ctrl = (ctrl_hdev != NULL);
	if (!powered) {
		list_for_each_entry(instance, &instances, list) {
			if (instance->is_input_if)
				xiaomi_safe_toggle(instance->hdev, false);
		}
	}
	mutex_unlock(&instances_lock);

	if (powered && has_ctrl)
		mod_delayed_work(system_wq, &query_work,
				 msecs_to_jiffies(NANOSIC_QUERY_DELAY_MS));
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_connection_change);

void xiaomi_keyboard_request_state_query(void)
{
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&state_lock, flags);
	active = mcu_powered;
	spin_unlock_irqrestore(&state_lock, flags);

	if (active)
		mod_delayed_work(system_wq, &query_work,
				 msecs_to_jiffies(NANOSIC_IRQ_DEBOUNCE_MS));
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_request_state_query);

bool xiaomi_keyboard_is_pogo_connected(void)
{
	return xiaomi_should_enable_inputs();
}
EXPORT_SYMBOL_GPL(xiaomi_keyboard_is_pogo_connected);

static int xiaomi_raw_event(struct hid_device *hdev, struct hid_report *report,
			    u8 *data, int size)
{
	struct xiaomi_priv *priv = hid_get_drvdata(hdev);
	unsigned long flags;
	bool is_query_rsp, is_async_evt;
	bool overcharged, valid = false, new_conn = false;
	bool changed, first_sync;
	u8 st;

	if (!priv || priv->is_input_if || size < 10 || data[4] != 0xa2)
		return 0;

	is_query_rsp = (data[0] == 0x24 && data[2] == 0x38 && data[3] == 0x80);
	is_async_evt = (data[0] == 0x26 && data[2] == 0x38);
	if (!is_query_rsp && !is_async_evt)
		return 0;

	st = data[9];
	overcharged = (size >= 19 && data[18] == 0x01);

	if (overcharged || (st & 0x03) == 0x00 || (st & 0x03) == 0x01 ||
	    (st & 0x63) == 0x43) {
		valid = true;
		new_conn = false;
	} else if ((st & 0x63) == 0x23) {
		valid = true;
		new_conn = true;
	}

	if (!valid)
		return 0;

	spin_lock_irqsave(&state_lock, flags);
	first_sync = !state_synced;
	state_synced = true;
	changed = (pogo_connected != new_conn);
	pogo_connected = new_conn;
	spin_unlock_irqrestore(&state_lock, flags);

	if (changed || first_sync) {
		hid_info(hdev, "pogo keyboard %s (if%u state=0x%02x%s)\n",
			 new_conn ? "connected" : "disconnected",
			 priv->ifnum, st, overcharged ? ", overcharged" : "");
		schedule_work(&toggle_work);
	}
	return 0;
}

static int xiaomi_input_configured(struct hid_device *hdev,
				   struct hid_input *hi)
{
	__clear_bit(EV_REL, hi->input->evbit);
	return 0;
}

static int xiaomi_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	struct usb_interface *intf;
	struct xiaomi_priv *priv;
	unsigned long flags;
	u8 ifnum;
	int ret;

	if (!hid_is_usb(hdev))
		return -EINVAL;

	intf = to_usb_interface(hdev->dev.parent);
	ifnum = intf->cur_altsetting->desc.bInterfaceNumber;

	priv = kzalloc(sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->hdev = hdev;
	priv->ifnum = ifnum;
	priv->is_input_if = (ifnum == NANOSIC_IF_KBD || ifnum == NANOSIC_IF_AUX);
	priv->is_ctrl_if = (ifnum == NANOSIC_IF_CTRL);
	hid_set_drvdata(hdev, priv);

	ret = hid_parse(hdev);
	if (ret)
		goto err_free;

	if (!priv->is_input_if) {
		ret = hid_hw_start(hdev, HID_CONNECT_HIDRAW);
		if (ret)
			goto err_free;
		ret = hid_hw_open(hdev);
		if (ret) {
			hid_hw_stop(hdev);
			goto err_free;
		}
		priv->enabled = true;
	}

	mutex_lock(&instances_lock);
	list_add(&priv->list, &instances);
	if (priv->is_ctrl_if) {
		ctrl_hdev = hdev;
		spin_lock_irqsave(&state_lock, flags);
		mcu_powered = true;
		state_synced = false;
		query_retries = 0;
		spin_unlock_irqrestore(&state_lock, flags);
	} else if (priv->is_input_if) {
		xiaomi_safe_toggle(hdev, xiaomi_should_enable_inputs());
	}
	mutex_unlock(&instances_lock);

	if (priv->is_ctrl_if)
		mod_delayed_work(system_wq, &query_work,
				 msecs_to_jiffies(NANOSIC_QUERY_DELAY_MS));
	return 0;

err_free:
	kfree(priv);
	return ret;
}

static void xiaomi_remove(struct hid_device *hdev)
{
	struct xiaomi_priv *priv = hid_get_drvdata(hdev);
	bool was_ctrl = false;

	mutex_lock(&instances_lock);
	list_del(&priv->list);
	if (priv->is_ctrl_if && ctrl_hdev == hdev) {
		ctrl_hdev = NULL;
		was_ctrl = true;
	}
	if (priv->is_input_if)
		xiaomi_safe_toggle(hdev, false);
	mutex_unlock(&instances_lock);

	if (was_ctrl)
		cancel_delayed_work_sync(&query_work);

	if (!priv->is_input_if && priv->enabled) {
		hid_hw_close(hdev);
		hid_hw_stop(hdev);
		priv->enabled = false;
	}
	kfree(priv);
}

static const struct hid_device_id xiaomi_keyboard[] = {
	{ HID_USB_DEVICE(USB_VENDOR_ID_NANO_IC, 0x3FFC) },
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

static int __init xiaomi_keyboard_hid_init(void)
{
	return hid_register_driver(&hid_xiaomi_keyboard);
}

static void __exit xiaomi_keyboard_hid_exit(void)
{
	hid_unregister_driver(&hid_xiaomi_keyboard);
	cancel_delayed_work_sync(&query_work);
	cancel_work_sync(&toggle_work);
}

module_init(xiaomi_keyboard_hid_init);
module_exit(xiaomi_keyboard_hid_exit);

MODULE_AUTHOR("Sebastiano Barezzi <seba@sebaubuntu.dev>");
MODULE_DESCRIPTION("Xiaomi Mi Pad 5 keyboard HID driver");
MODULE_LICENSE("GPL");
