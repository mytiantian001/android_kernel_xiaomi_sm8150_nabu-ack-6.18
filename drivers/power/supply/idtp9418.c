// SPDX-License-Identifier: GPL-2.0
// Simplified IDTP9418 driver for reverse charging and I2C communication
// Supports touch pen charging

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/gpio/consumer.h>
#include <linux/regmap.h>
#include <linux/power_supply.h>
#include <linux/pinctrl/consumer.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/wait.h>
#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/hrtimer.h>
#include <linux/irq.h>
#include <linux/pm.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include "idtp9418.h"

#define IDTP9418_CUTOFF_RETRIES 3
#define IDTP9418_CUTOFF_RETRY_MS 100

struct idtp9418_event {
	__u8 soc;
	__u8 is_charging;
	__u8 is_attached;
	__u8 charge_limit;
	__u8 pen_mac[MAC_LEN];
	__u8 state;
};

struct idtp9418_device_info {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;

	struct hrtimer watchdog;

	/* Also held by open /dev/idtp9418 files across driver unbind. */
	struct kref ref;
	struct miscdevice miscdev;
	DECLARE_KFIFO(kfifo, u8, IDTP_KFIFO_SIZE);
	wait_queue_head_t wait_queue;

	/* Protect the snapshot, IRQ admission and event FIFO, including in IRQs. */
	spinlock_t lock;
	struct idtp9418_charge charge;
	bool have_event;
	bool removing;
	bool suspended;
	bool resume_tx;
	bool changed_in_sleep;
	int hall_irq[2];
	unsigned long wake_irqs;

	/* Serialize I2C and changes of TX attempt. GPIO cutoff never waits for I2C. */
	struct workqueue_struct *wq;
	struct delayed_work irq_work;
	struct delayed_work hall_irq_work;
	struct delayed_work charge_monitor_work;
	/* GPIO-only recovery must also run when I2C is stalled. */
	struct delayed_work cutoff_work;
	struct work_struct mi_uevent_work;
	unsigned int cutoff_retries;
	bool cutoff_failed;
	unsigned long report_after;
	unsigned int hall;
	bool irq_pending;
	u32 receiver_epoch;
	u32 irq_epoch;

	struct gpio_desc *irq_gpiod;
	struct gpio_desc *hall3_gpiod;
	struct gpio_desc *hall4_gpiod;
	struct gpio_desc *reverse_gpiod;
	struct gpio_desc *reverse_boost_en_gpiod;

	bool is_reverse_mode;
	bool charge_monitor_first;
	u8 pen_mac[MAC_LEN];
};

static enum power_supply_property idtp9418_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_SCOPE,
};

static const struct regmap_config i2c_idtp9418_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xFFFF,
};

static void idtp9418_push_event(struct idtp9418_device_info *di, u8 state)
{
	struct idtp9418_event evt;

	lockdep_assert_held(&di->lock);
	evt.soc = di->charge.soc < 0 ? 0xff : di->charge.soc;
	evt.is_charging = di->charge.tx == IDTP9418_TX_ON;
	evt.is_attached = !!di->charge.session;
	evt.charge_limit = di->charge.limit;
	memcpy(evt.pen_mac, di->pen_mac, MAC_LEN);
	evt.state = state;

	if (kfifo_avail(&di->kfifo) < sizeof(evt))
		kfifo_skip_count(&di->kfifo, sizeof(evt));
	kfifo_in(&di->kfifo, (u8 *)&evt, sizeof(evt));
	di->have_event = true;

	wake_up(&di->wait_queue);
}

static void idtp9418_free(struct kref *ref)
{
	kfree(container_of(ref, struct idtp9418_device_info, ref));
}

static void idtp9418_put(void *data)
{
	struct idtp9418_device_info *di = data;

	kref_put(&di->ref, idtp9418_free);
}

static int idtp9418_kfifo_open(struct inode *inode, struct file *filp)
{
	struct idtp9418_device_info *di =
		container_of(filp->private_data, struct idtp9418_device_info, miscdev);

	kref_get(&di->ref);
	filp->private_data = di;
	return 0;
}

static int idtp9418_kfifo_release(struct inode *inode, struct file *filp)
{
	idtp9418_put(filp->private_data);
	return 0;
}

static ssize_t idtp9418_kfifo_read(struct file *filp, char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct idtp9418_device_info *di = filp->private_data;
	struct idtp9418_event evt;
	int ret;

	if (count < sizeof(evt))
		return -EINVAL;

	scoped_guard(spinlock_irq, &di->lock) {
		if (di->removing)
			return -ENODEV;
		if (kfifo_is_empty(&di->kfifo) && (filp->f_flags & O_NONBLOCK))
			return -EAGAIN;
		ret = wait_event_interruptible_lock_irq(di->wait_queue,
				di->removing || !kfifo_is_empty(&di->kfifo), di->lock);
		if (ret)
			return ret;
		if (di->removing)
			return -ENODEV;
		if (kfifo_out(&di->kfifo, (u8 *)&evt, sizeof(evt)) != sizeof(evt))
			return -EIO;
	}

	if (copy_to_user(buf, &evt, sizeof(evt)))
		return -EFAULT;

	return sizeof(evt);
}

static const struct file_operations idtp9418_fops = {
	.owner = THIS_MODULE,
	.open = idtp9418_kfifo_open,
	.release = idtp9418_kfifo_release,
	.read = idtp9418_kfifo_read,
};

static int idtp9418_read(struct idtp9418_device_info *di, u16 reg, u8 *val)
{
	unsigned int temp;
	int rc;

	rc = regmap_read(di->regmap, reg, &temp);
	if (rc >= 0)
		*val = (u8)temp;
	return rc;
}

static int idtp9418_write(struct idtp9418_device_info *di, u16 reg, u8 val)
{
	int rc;

	rc = regmap_write(di->regmap, reg, val);
	if (rc < 0)
		dev_err(di->dev, "idtp9418 write error: %d\n", rc);
	return rc;
}

static int idtp9418_read_buffer(struct idtp9418_device_info *di, u16 reg,
				u8 *buf, u32 size)
{
	int rc;

	rc = regmap_bulk_read(di->regmap, reg, buf, size);
	if (rc < 0)
		dev_err(di->dev, "read buf error at 0x%04x: %d\n", reg, rc);
	return rc;
}

static int idtp9418_write_buffer(struct idtp9418_device_info *di, u16 reg,
				 u8 *buf, u32 size)
{
	int rc;

	rc = regmap_bulk_write(di->regmap, reg, buf, size);
	if (rc < 0)
		dev_err(di->dev, "write buf error at 0x%04x: %d\n", reg, rc);
	return rc;
}

static int idtp9418_clear_irq(struct idtp9418_device_info *di, u8 *buf)
{
	int ret = idtp9418_write_buffer(di, REG_SYS_INT_CLR, buf, 4);

	return ret ?: idtp9418_write(di, REG_TX_CMD, TX_FOD_EN | TX_CLRINT);
}

static void idtp9418_retry_cutoff(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	if (!di->cutoff_failed || di->suspended || di->removing ||
	    di->cutoff_retries >= IDTP9418_CUTOFF_RETRIES)
		return;

	if (schedule_delayed_work(&di->cutoff_work, msecs_to_jiffies(IDTP9418_CUTOFF_RETRY_MS)))
		pm_wakeup_event(di->dev, 1000);
}

static int idtp9418_set_reverse_gpio(struct idtp9418_device_info *di, bool enable)
{
	int ret, boost;

	lockdep_assert_held(&di->lock);
	if (enable) {
		if (di->cutoff_failed)
			return -EIO;
		ret = gpiod_set_value(di->reverse_gpiod, true);
		boost = ret ? 0 : gpiod_set_value(di->reverse_boost_en_gpiod, true);
	} else {
		if (!di->is_reverse_mode)
			return 0;
		/* Retry a failed cutoff once, even on watchdog and shutdown paths. */
		for (int i = 0; i < 2; i++) {
			boost = gpiod_set_value(di->reverse_boost_en_gpiod, false);
			ret = gpiod_set_value(di->reverse_gpiod, false);
			if (!ret && !boost)
				break;
		}
		di->cutoff_failed = ret || boost;
		if (di->cutoff_failed)
			idtp9418_retry_cutoff(di);
		else
			di->cutoff_retries = 0;
	}
	di->is_reverse_mode = enable || ret || boost;
	if (ret || boost)
		dev_err_ratelimited(di->dev, "Cannot set reverse GPIOs: %d, %d\n", ret, boost);
	return ret ?: boost;
}

static bool idtp9418_online(struct idtp9418_device_info *di)
{
	guard(spinlock_irqsave)(&di->lock);
	return di->charge.tx == IDTP9418_TX_ON;
}

static void idtp9418_mi_uevent_work(struct work_struct *work)
{
	struct idtp9418_device_info *di =
		container_of(work, struct idtp9418_device_info, mi_uevent_work);
	char b0[32], b1[48], b2[48], b3[48], b4[48], b5[32], b6[32];
	char *envp[8] = { b0, b1, b2, b3, b4, b5, b6, NULL };
	u64 ble_mac = 0;
	bool attached, charging;
	int raw_soc, soc, cap;

	if (!di || !di->psy)
		return;
	scoped_guard(spinlock_irqsave, &di->lock) {
		if (di->removing || di->suspended)
			return;
		attached = !!di->charge.session;
		charging = di->charge.tx == IDTP9418_TX_ON;
		raw_soc = di->charge.soc;
		memcpy(&ble_mac, di->pen_mac, MAC_LEN);
	}
	soc = (attached && raw_soc >= 0) ? raw_soc : 255;
	cap = (attached && raw_soc >= 0) ? raw_soc : 0;
	scnprintf(b0, sizeof(b0), "POWER_SUPPLY_NAME=%s", IDT_DRIVER_NAME);
	scnprintf(b1, sizeof(b1), "POWER_SUPPLY_PEN_MAC=%llx", (unsigned long long)ble_mac);
	scnprintf(b2, sizeof(b2), "POWER_SUPPLY_REVERSE_PEN_SOC=%d", soc);
	scnprintf(b3, sizeof(b3), "POWER_SUPPLY_REVERSE_CHG_STATE=%d", charging ? 1 : 0);
	scnprintf(b4, sizeof(b4), "POWER_SUPPLY_REVERSE_PEN_CHG_STATE=%d", charging ? 1 : 0);
	scnprintf(b5, sizeof(b5), "POWER_SUPPLY_ONLINE=%d", charging ? 1 : 0);
	scnprintf(b6, sizeof(b6), "POWER_SUPPLY_CAPACITY=%d", cap);
	kobject_uevent_env(&di->psy->dev.kobj, KOBJ_CHANGE, envp);
}

static void idtp9418_changed(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	/* power_supply_changed() takes a separate wake lock. Defer PM changes. */
	if (di->suspended) {
		di->changed_in_sleep = true;
	} else {
		power_supply_changed(di->psy);
		schedule_work(&di->mi_uevent_work);
	}
}

static void idtp9418_relax(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	if (di->cutoff_failed && di->cutoff_retries < IDTP9418_CUTOFF_RETRIES)
		return;
	if (!idtp9418_tx_active(&di->charge) && !delayed_work_pending(&di->hall_irq_work))
		pm_relax(di->dev);
}

static void idtp9418_cutoff_work(struct work_struct *work)
{
	struct idtp9418_device_info *di = container_of(to_delayed_work(work),
						       struct idtp9418_device_info, cutoff_work);

	guard(spinlock_irqsave)(&di->lock);
	if (di->removing || di->suspended || !di->cutoff_failed)
		return;

	di->cutoff_retries++;
	if (idtp9418_set_reverse_gpio(di, false) &&
	    di->cutoff_retries == IDTP9418_CUTOFF_RETRIES)
		dev_crit_ratelimited(di->dev, "Reverse power cutoff failed; blocking TX and sleep\n");
	idtp9418_relax(di);
}

/*
 * The 85% stop is enforced by software. Keep the AP available only while
 * supervising TX. A stalled worker cannot extend the timer or the wake hold.
 * No periodic RTC wakeups: both outputs must be off before system sleep.
 */
static void idtp9418_arm(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	pm_wakeup_event(di->dev, IDTP9418_SUPERVISION_MS + 1000);
	hrtimer_start(&di->watchdog, idtp9418_deadline(&di->charge), HRTIMER_MODE_ABS);
}

/*
 * Called only on the ordered queue, with IRQ admission already closed.
 * No other I2C worker can be running. Drain the timer and I2C work before
 * admitting another TX attempt. GPIO recovery checks cutoff_failed under
 * the lock so it cannot switch off a later, healthy attempt.
 */
static int idtp9418_stop_hardware(struct idtp9418_device_info *di)
{
	int ret;

	scoped_guard(spinlock_irqsave, &di->lock) {
		ret = idtp9418_set_reverse_gpio(di, false);
		di->irq_pending = false;
	}
	hrtimer_cancel(&di->watchdog);
	cancel_delayed_work(&di->irq_work);
	cancel_delayed_work(&di->charge_monitor_work);
	return ret;
}

static void idtp9418_cutoff(struct idtp9418_device_info *di)
{
	enum idtp9418_tx_state previous;

	lockdep_assert_held(&di->lock);
	previous = di->charge.tx;
	idtp9418_set_reverse_gpio(di, false);
	idtp9418_tx_off(&di->charge);
	di->resume_tx = false;
	/* Detach has its own record. A watchdog can also interrupt startup. */
	if (di->charge.session) {
		if (previous == IDTP9418_TX_STARTING)
			idtp9418_push_event(di, IDTP9418_STATE_ATTACHING);
		else if (previous == IDTP9418_TX_ON)
			idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
	}
	idtp9418_changed(di);
	idtp9418_relax(di);
}

/* Also check before accepting I2C results: they may race an expired timer. */
static bool idtp9418_expired(struct idtp9418_device_info *di, ktime_t now)
{
	lockdep_assert_held(&di->lock);
	if (!idtp9418_tx_active(&di->charge) || now < idtp9418_deadline(&di->charge))
		return false;

	idtp9418_cutoff(di);
	dev_warn_ratelimited(di->dev, "Reverse charging timed out\n");
	return true;
}

static enum hrtimer_restart idtp9418_watchdog(struct hrtimer *timer)
{
	struct idtp9418_device_info *di = container_of(timer, struct idtp9418_device_info,
						       watchdog);

	guard(spinlock_irqsave)(&di->lock);
	/* A newer arm may have overtaken the callback while it waited for lock. */
	idtp9418_expired(di, ktime_get_boottime());
	return HRTIMER_NORESTART;
}

static void idtp9418_reverse_stop(struct idtp9418_device_info *di)
{
	scoped_guard(spinlock_irqsave, &di->lock)
		idtp9418_cutoff(di);
	idtp9418_stop_hardware(di);
}

static int idt_set_reverse_fod(struct idtp9418_device_info *di, int mw)
{
	u8 mw_l = mw & 0xff;
	u8 mw_h = mw >> 8;

	return idtp9418_write(di, REG_FOD_LOW, mw_l) ?:
	       idtp9418_write(di, REG_FOD_HIGH, mw_h);
}

static int idt_get_reverse_soc(struct idtp9418_device_info *di)
{
	u8 soc;
	int ret;

	ret = idtp9418_read(di, REG_CHG_STATUS, &soc);
	if (ret < 0)
		return ret;
	if (soc > 100 && soc != 0xff) {
		dev_err(di->dev, "soc illegal: %d\n", soc);
		return -ENODATA;
	}
	return soc;
}

static bool idtp9418_reverse_charge_enable(struct idtp9418_device_info *di)
{
	int ret;
	u8 mode = 0;

	usleep_range(1000, 2000);
	scoped_guard(spinlock_irqsave, &di->lock) {
		if (di->charge.tx != IDTP9418_TX_STARTING)
			return false;
	}
	if (idt_set_reverse_fod(di, REVERSE_FOD))
		return false;
	for (int i = 0; i < 3; i++) {
		scoped_guard(spinlock_irqsave, &di->lock) {
			if (di->charge.tx != IDTP9418_TX_STARTING)
				return false;
		}
		ret = idtp9418_write(di, REG_TX_CMD, TX_EN | TX_FOD_EN);
		if (ret < 0)
			continue;
		ret = idtp9418_read(di, REG_TX_DATA, &mode);
		if (!ret && (mode & BIT(0)))
			return true;
	}
	dev_err_ratelimited(di->dev, "reverse charging failed start: last error %d, mode %#x\n",
			    ret, mode);
	return false;
}

static bool idtp9418_check_hall(struct idtp9418_device_info *di, bool edge);

static void idtp9418_charge_monitor_work(struct work_struct *work)
{
	struct idtp9418_device_info *di = container_of(
		work, struct idtp9418_device_info, charge_monitor_work.work);
	struct idtp9418_charge *c = &di->charge;
	unsigned long read_start;
	int soc, previous;
	bool settled;

	if (!idtp9418_online(di))
		return;
	read_start = jiffies;
	soc = idt_get_reverse_soc(di);

	scoped_guard(spinlock_irqsave, &di->lock) {
		ktime_t now = ktime_get_boottime();

		/* A Hall IRQ or the watchdog may have invalidated TX during I2C. */
		if (c->tx != IDTP9418_TX_ON || idtp9418_expired(di, now) ||
		    !idtp9418_check_hall(di, false))
			return;
		/*
		 * A pending fault or a receiver renegotiation makes the reason
		 * for a stop ambiguous. Still enforce the raw threshold on time.
		 */
		settled = c->got_addr && time_after_eq(read_start, di->report_after) &&
			  !di->irq_pending && gpiod_get_value(di->irq_gpiod) == 1;
		previous = c->soc;
		idtp9418_sample_soc(c, soc, settled);
		if (c->tx == IDTP9418_TX_ON) {
			/* A stale control fallback must never renew supervision. */
			if (c->soc >= 0) {
				c->supervision = ktime_add_ms(now, IDTP9418_SUPERVISION_MS);
				idtp9418_arm(di);
			}
			if (previous != c->soc)
				idtp9418_changed(di);
			if (di->charge_monitor_first)
				idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
			di->charge_monitor_first = false;
			queue_delayed_work(di->wq, &di->charge_monitor_work,
					   msecs_to_jiffies(CHARGE_MONITOR_INTERVAL_MS));
			return;
		}
		/* Publish a limit stop only after both outputs were deasserted. */
		if (idtp9418_set_reverse_gpio(di, false))
			idtp9418_tx_off(c);
		idtp9418_changed(di);
		idtp9418_relax(di);
		idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
	}
	idtp9418_stop_hardware(di);
}

/* Only communication timeouts permit a new handshake on the same TX attempt. */
static bool idtp9418_ept_fault(struct idtp9418_device_info *di)
{
	u8 buf[2];
	u16 cause;

	if (idtp9418_read_buffer(di, REG_EPT_TYPE, buf, sizeof(buf)) < 0)
		return true;

	cause = get_unaligned_le16(buf);
	dev_dbg(di->dev, "TX EPT cause: %#x\n", cause);
	return !cause || (cause & ~(EPT_CEP_TIMEOUT | EPT_RPP_TIMEOUT));
}

static void idtp9418_detach(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	if (!di->charge.session)
		return;

	di->charge.session = 0;
	idtp9418_cutoff(di);
	/* A wake IRQ can report removal before resume, with no Hall work. */
	idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
}

/* Either low means docked. Only two confirmed high levels end a session. */
static bool idtp9418_check_hall(struct idtp9418_device_info *di, bool edge)
{
	int hall3, hall4;
	unsigned int hall;

	lockdep_assert_held(&di->lock);
	hall3 = gpiod_get_value(di->hall3_gpiod);
	hall4 = gpiod_get_value(di->hall4_gpiod);
	if (hall3 < 0 || hall4 < 0) {
		idtp9418_cutoff(di);
		return false;
	}
	hall = (!hall3 ? BIT(0) : 0) | (!hall4 ? BIT(1) : 0);
	if (di->charge.session && hall &&
	    ((edge && hall == di->hall) || !(hall & di->hall))) {
		/*
		 * A wake IRQ can cover both removal and replacement. Discard
		 * old receiver evidence; this alone must not restart a full TX.
		 */
		di->receiver_epoch++;
		idtp9418_forget_receiver(&di->charge);
		memset(di->pen_mac, 0, MAC_LEN);
		di->resume_tx = false;
		idtp9418_changed(di);
	}
	di->hall = hall;
	if (!hall) {
		idtp9418_detach(di);
		/* Legacy readers also expect an initial undocked record. */
		if (!di->have_event)
			idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
	}
	return !!hall;
}

static void idtp9418_queue_irq(struct idtp9418_device_info *di)
{
	lockdep_assert_held(&di->lock);
	if (!di->irq_pending)
		di->irq_epoch = di->receiver_epoch;
	di->irq_pending = true;
	queue_delayed_work(di->wq, &di->irq_work, msecs_to_jiffies(10));
}

static void idtp9418_hall_irq_work(struct work_struct *work)
{
	struct idtp9418_device_info *di = container_of(
		work, struct idtp9418_device_info, hall_irq_work.work);
	struct idtp9418_charge *c = &di->charge;
	bool attached, started;
	int ret;

	scoped_guard(spinlock_irqsave, &di->lock) {
		if (di->removing || di->suspended)
			goto out;
		attached = idtp9418_check_hall(di, false);
		if (attached && (c->tx != IDTP9418_TX_OFF || (c->session && !di->resume_tx)))
			goto out;
	}

	/* Includes a detach/re-attach coalesced into one delayed Hall work. */
	ret = idtp9418_stop_hardware(di);
	if (!attached) {
		dev_info(di->dev, "Pen detached! Turning off reverse charging...\n");
		goto out;
	}

	scoped_guard(spinlock_irqsave, &di->lock) {
		if (di->removing || di->suspended || !idtp9418_check_hall(di, false) ||
		    (c->session && !di->resume_tx))
			goto out;
		di->resume_tx = false;
		if (!idtp9418_begin_attempt(c, ktime_get_boottime()))
			goto out;
		memset(di->pen_mac, 0, MAC_LEN);
		idtp9418_arm(di);
		if (!ret)
			ret = idtp9418_set_reverse_gpio(di, true);
		idtp9418_changed(di);
	}

	dev_info(di->dev, "Pen attached! Starting reverse wireless charging...\n");
	di->charge_monitor_first = true;
	started = !ret && idtp9418_reverse_charge_enable(di);
	scoped_guard(spinlock_irqsave, &di->lock) {
		ktime_t now = ktime_get_boottime();

		if (c->tx != IDTP9418_TX_STARTING || idtp9418_expired(di, now)) {
			started = false;
		} else if (!started) {
			/* TX_EN may have succeeded despite a failed mode read. */
			idtp9418_cutoff(di);
		} else {
			c->tx = IDTP9418_TX_ON;
			c->handshake = ktime_add_ms(now, REVERSE_DPING_CHECK_DELAY_MS);
			idtp9418_arm(di);
			if (gpiod_get_value(di->irq_gpiod) != 1)
				idtp9418_queue_irq(di);
			idtp9418_changed(di);
			idtp9418_push_event(di, IDTP9418_STATE_ATTACHING);
		}
	}
	if (!started)
		idtp9418_stop_hardware(di);
out:
	scoped_guard(spinlock_irqsave, &di->lock)
		idtp9418_relax(di);
}

static irqreturn_t idtp9418_irq_handler(int irq, void *dev_id)
{
	struct idtp9418_device_info *di = dev_id;

	guard(spinlock_irqsave)(&di->lock);
	if (di->removing || di->suspended || !idtp9418_tx_active(&di->charge))
		return IRQ_HANDLED;

	idtp9418_queue_irq(di);
	return IRQ_HANDLED;
}

static irqreturn_t idtp9418_hall_irq_handler(int irq, void *dev_id)
{
	struct idtp9418_device_info *di = dev_id;

	guard(spinlock_irqsave)(&di->lock);
	if (di->removing)
		return IRQ_HANDLED;

	/* Latch a physical removal even if a redock beats the 10 ms worker. */
	idtp9418_check_hall(di, true);
	pm_wakeup_event(di->dev, 1000);
	if (!di->suspended)
		mod_delayed_work(di->wq, &di->hall_irq_work, msecs_to_jiffies(10));
	return IRQ_HANDLED;
}

static void idtp9418_irq_work(struct work_struct *work)
{
	struct idtp9418_device_info *di =
		container_of(work, struct idtp9418_device_info, irq_work.work);
	struct idtp9418_charge *c = &di->charge;
	u8 int_buf[4], verify[4], mac[MAC_LEN] = {};
	u32 int_val, pending, epoch;
	bool timeout;
	int ret;

	scoped_guard(spinlock_irqsave, &di->lock) {
		epoch = di->irq_epoch;
		di->irq_pending = false;
		if (c->tx != IDTP9418_TX_ON)
			return;
	}
	ret = gpiod_get_value(di->irq_gpiod);
	if (ret < 0)
		goto fault;
	if (ret)
		return;

	if (idtp9418_read_buffer(di, REG_SYS_INT, int_buf, 4) < 0)
		goto fault;

	int_val = get_unaligned_le32(int_buf);
	/* Cut both outputs on this unconditional stop before any further I2C. */
	if (int_val & INT_GET_DPING)
		goto dping;
	if ((int_val & INT_EPT_TYPE) && idtp9418_ept_fault(di))
		goto fault;
	dev_dbg(di->dev, "TX interrupts: %#x\n", int_val);
	if (idtp9418_clear_irq(di, int_buf))
		goto fault;
	fsleep(5000);
	if (idtp9418_read_buffer(di, REG_SYS_INT, verify, 4) < 0)
		goto fault;
	pending = get_unaligned_le32(verify);
	if (pending & INT_GET_DPING)
		goto dping;
	/* A fault may have arrived during ACK, even after a benign timeout. */
	if ((pending & INT_EPT_TYPE) && idtp9418_ept_fault(di))
		goto fault;
	if (int_val && pending == int_val) {
		/* Do not acknowledge a new fault that arrived after our read. */
		if (idtp9418_clear_irq(di, int_buf))
			goto fault;
		fsleep(5000);
	}

	if (!idtp9418_online(di))
		return;

	timeout = (int_val | pending) & INT_EPT_TYPE;
	if (!timeout && (int_val & INT_GET_BLE_ADDR) &&
	    idtp9418_read_buffer(di, REG_MAC_ADDR, mac, MAC_LEN))
		memset(mac, 0, MAC_LEN);

	scoped_guard(spinlock_irqsave, &di->lock) {
		ktime_t now = ktime_get_boottime();
		unsigned long settle = jiffies + msecs_to_jiffies(RECEIVER_SETTLE_MS);
		bool had_addr = c->got_addr;
		int previous = c->soc;

		if (c->tx != IDTP9418_TX_ON || idtp9418_expired(di, now) ||
		    !idtp9418_check_hall(di, false))
			return;

		/*
		 * An address always starts raw cutoff checks. An ambiguous Hall
		 * edge invalidates only the evidence, never the physical check
		 * or the deadline for a reset or a new ping.
		 */
		if (int_val & INT_GET_BLE_ADDR)
			queue_delayed_work(di->wq, &di->charge_monitor_work,
					   msecs_to_jiffies(RECEIVER_SETTLE_MS));
		if (epoch != di->receiver_epoch)
			int_val &= INT_INIT_TX | INT_START_DPING;

		/*
		 * The two receiver packets are charger interrupts. Neither a
		 * Bluetooth connection nor the value of the MAC is required.
		 */
		idtp9418_handshake(c, int_val, now);
		if (int_val & INT_GET_BLE_ADDR) {
			memcpy(di->pen_mac, mac, MAC_LEN);
			/* Renegotiation must not postpone an outstanding cutoff check. */
			if (!had_addr || (int_val & (INT_INIT_TX | INT_START_DPING)))
				di->report_after = settle;
		}
		if (timeout)
			idtp9418_forget_receiver(c);
		if (previous != c->soc)
			idtp9418_changed(di);
		idtp9418_arm(di);

		/* The falling-edge IRQ cannot signal another event while low. */
		if (gpiod_get_value(di->irq_gpiod) != 1)
			idtp9418_queue_irq(di);
	}
	return;

dping:
	idtp9418_reverse_stop(di);
	dev_info(di->dev, "TRX get dping, stopping reverse charging\n");
	return;

fault:
	/* Unreadable interrupt state may be an overcurrent or thermal fault. */
	idtp9418_reverse_stop(di);
}

static int idtp9418_pinctrl_init(struct idtp9418_device_info *di)
{
	struct pinctrl *pinctrl = devm_pinctrl_get(di->dev);
	struct pinctrl_state *pins_active;

	if (IS_ERR(pinctrl)) {
		dev_err(di->dev, "failed to get pinctrl\n");
		return PTR_ERR(pinctrl);
	}
	pins_active = pinctrl_lookup_state(pinctrl, "idt_active");
	if (IS_ERR(pins_active)) {
		dev_err(di->dev, "failed to get active pinctrl state\n");
		return PTR_ERR(pins_active);
	}
	return pinctrl_select_state(pinctrl, pins_active);
}

static int idtp9418_parse_dt(struct idtp9418_device_info *di)
{
	di->irq_gpiod = devm_gpiod_get(di->dev, "idt,irq", GPIOD_IN);
	if (IS_ERR(di->irq_gpiod)) {
		dev_err(di->dev, "get irq gpio failed: %ld\n",
			PTR_ERR(di->irq_gpiod));
		return PTR_ERR(di->irq_gpiod);
	}

	di->hall3_gpiod =
		devm_gpiod_get(di->dev, "idt,hall3", GPIOD_IN);
	if (IS_ERR(di->hall3_gpiod))
		return dev_err_probe(di->dev, PTR_ERR(di->hall3_gpiod),
				     "get hall3 gpio failed\n");

	di->hall4_gpiod =
		devm_gpiod_get(di->dev, "idt,hall4", GPIOD_IN);
	if (IS_ERR(di->hall4_gpiod))
		return dev_err_probe(di->dev, PTR_ERR(di->hall4_gpiod),
				     "get hall4 gpio failed\n");

	di->reverse_gpiod =
		devm_gpiod_get(di->dev, "idt,reverse-enable", GPIOD_OUT_LOW);
	if (IS_ERR(di->reverse_gpiod)) {
		dev_err(di->dev, "get reverse gpio failed: %ld\n",
			PTR_ERR(di->reverse_gpiod));
		return PTR_ERR(di->reverse_gpiod);
	}

	di->reverse_boost_en_gpiod = devm_gpiod_get(
		di->dev, "idt,reverse-boost-enable", GPIOD_OUT_LOW);
	if (IS_ERR(di->reverse_boost_en_gpiod)) {
		dev_err(di->dev, "get reverse_boost_enable gpio failed: %ld\n",
			PTR_ERR(di->reverse_boost_en_gpiod));
		return PTR_ERR(di->reverse_boost_en_gpiod);
	}

	/* All five Nabu pins are TLMM lines. Never wait for a bus in a cutoff. */
	if (gpiod_cansleep(di->hall3_gpiod) || gpiod_cansleep(di->hall4_gpiod) ||
	    gpiod_cansleep(di->irq_gpiod) || gpiod_cansleep(di->reverse_gpiod) ||
	    gpiod_cansleep(di->reverse_boost_en_gpiod))
		return dev_err_probe(di->dev, -EINVAL, "GPIOs must be IRQ-safe\n");

	return 0;
}

static int idtp9418_irq_request(struct idtp9418_device_info *di)
{
	int irq = gpiod_to_irq(di->irq_gpiod);
	int ret;

	if (irq < 0) {
		dev_err(di->dev, "gpiod_to_irq failed: %d\n", irq);
		return irq;
	}
	ret = devm_request_irq(di->dev, irq, idtp9418_irq_handler,
			       IRQF_TRIGGER_FALLING, IDT_DRIVER_NAME, di);
	if (ret < 0) {
		dev_err(di->dev, "request irq failed: %d\n", ret);
		return ret;
	}
	return 0;
}

static int idtp9418_hall_gpio_request(struct idtp9418_device_info *di,
				      struct gpio_desc *gpiod, const char *name, int index)
{
	int irq = gpiod_to_irq(gpiod);
	int ret;

	if (irq < 0)
		return irq;
	ret = devm_request_irq(di->dev, irq, idtp9418_hall_irq_handler,
			       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, name,
			       di);
	if (ret < 0)
		return ret;
	di->hall_irq[index] = irq;
	return 0;
}

static int idtp9418_hall_irq_request(struct idtp9418_device_info *di)
{
	int ret;

	ret = idtp9418_hall_gpio_request(di, di->hall3_gpiod, "idtp_hall3", 0);
	if (ret < 0)
		return ret;
	return idtp9418_hall_gpio_request(di, di->hall4_gpiod, "idtp_hall4", 1);
}

static int idtp9418_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(psy);
	struct idtp9418_charge *c = &di->charge;

	guard(spinlock_irqsave)(&di->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = !!c->session;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (!c->session)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		else if (idtp9418_charging(c))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (c->soc < 0)
			return -ENODATA;
		val->intval = c->soc;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = c->limit;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = c->tx == IDTP9418_TX_ON;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_DEVICE;
		return 0;
	default:
		return -EINVAL;
	}
}

static ssize_t pen_charge_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(to_power_supply(dev));
	struct idtp9418_charge *c = &di->charge;

	guard(spinlock_irqsave)(&di->lock);
	return sysfs_emit(buf, "1 %llu %d %d\n", c->session,
			  idtp9418_pen_charging(c), idtp9418_pen_percent(c));
}
static DEVICE_ATTR_RO(pen_charge);

static ssize_t pen_mac_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(to_power_supply(dev));
	u64 ble_mac = 0;

	scoped_guard(spinlock_irqsave, &di->lock)
		memcpy(&ble_mac, di->pen_mac, MAC_LEN);
	return sysfs_emit(buf, "%llx\n", (unsigned long long)ble_mac);
}
static DEVICE_ATTR_RO(pen_mac);

static ssize_t reverse_pen_soc_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(to_power_supply(dev));
	int soc;

	scoped_guard(spinlock_irqsave, &di->lock)
		soc = (di->charge.session && di->charge.soc >= 0) ? di->charge.soc : 255;
	return sysfs_emit(buf, "%d\n", soc);
}
static DEVICE_ATTR_RO(reverse_pen_soc);

static ssize_t reverse_chg_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(to_power_supply(dev));
	bool charging;

	scoped_guard(spinlock_irqsave, &di->lock)
		charging = di->charge.tx == IDTP9418_TX_ON;
	return sysfs_emit(buf, "%d\n", charging ? 1 : 0);
}
static DEVICE_ATTR_RO(reverse_chg_state);

static ssize_t reverse_pen_chg_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(to_power_supply(dev));
	bool charging;

	scoped_guard(spinlock_irqsave, &di->lock)
		charging = di->charge.tx == IDTP9418_TX_ON;
	return sysfs_emit(buf, "%d\n", charging ? 1 : 0);
}
static DEVICE_ATTR_RO(reverse_pen_chg_state);

static struct attribute *idtp9418_attrs[] = {
	&dev_attr_pen_charge.attr,
	&dev_attr_pen_mac.attr,
	&dev_attr_reverse_pen_soc.attr,
	&dev_attr_reverse_chg_state.attr,
	&dev_attr_reverse_pen_chg_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(idtp9418);

static int idtp9418_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static int idtp9418_set_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	struct idtp9418_device_info *di = power_supply_get_drvdata(psy);

	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD) {
		if (val->intval < 0 || val->intval > 95)
			return -EINVAL;
		scoped_guard(spinlock_irqsave, &di->lock) {
			if (di->removing)
				return -ENODEV;
			if (di->charge.limit == val->intval)
				return 0;
			di->charge.limit = val->intval;
			/* The attribute can be live before probe assigns di->psy. */
			if (di->suspended)
				di->changed_in_sleep = true;
			else
				power_supply_changed(psy);
		}
		dev_info(di->dev, "Charge limit set to %d%%\n", val->intval);
		return 0;
	}
	return -EINVAL;
}

/* Admission is already closed. Do not hold the IRQ lock while draining. */
static void idtp9418_drain(struct idtp9418_device_info *di)
{
	cancel_delayed_work_sync(&di->cutoff_work);
	cancel_work_sync(&di->mi_uevent_work);
	cancel_delayed_work_sync(&di->hall_irq_work);
	cancel_delayed_work_sync(&di->irq_work);
	cancel_delayed_work_sync(&di->charge_monitor_work);
	hrtimer_cancel(&di->watchdog);
}

static void idtp9418_hall_wake(struct idtp9418_device_info *di, bool enable)
{
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(di->hall_irq); i++) {
		if (test_bit(i, &di->wake_irqs) == enable)
			continue;
		ret = enable ? enable_irq_wake(di->hall_irq[i]) :
			       disable_irq_wake(di->hall_irq[i]);
		if (ret) {
			/* TX is off. A missed edge is reconciled on the next wake. */
			dev_warn_ratelimited(di->dev, "Hall IRQ %d wake=%d failed: %d\n",
					     di->hall_irq[i], enable, ret);
		} else {
			__assign_bit(i, &di->wake_irqs, enable);
		}
	}
}

static int idtp9418_resume(struct device *dev)
{
	struct idtp9418_device_info *di = dev_get_drvdata(dev);
	bool attached, covered = true;
	int i;

	/*
	 * SM8150 emulates dual edges in the PDC. A transition without a
	 * wake IRQ may have left the parent armed for the previous level.
	 */
	for (i = 0; i < ARRAY_SIZE(di->hall_irq); i++) {
		if (test_bit(i, &di->wake_irqs))
			continue;
		covered = false;
		if (irq_set_irq_type(di->hall_irq[i], IRQ_TYPE_EDGE_BOTH))
			dev_warn_ratelimited(dev, "Cannot rearm Hall IRQ %d\n", di->hall_irq[i]);
	}
	idtp9418_hall_wake(di, false);
	guard(spinlock_irqsave)(&di->lock);
	if (di->removing)
		return 0;

	/* Also handles an aborted suspend and coalesced or missing wake edges. */
	attached = idtp9418_check_hall(di, false);
	if (!covered && di->charge.soc >= 0) {
		/* A same-orientation replacement may have left no visible edge. */
		idtp9418_forget_receiver(&di->charge);
		di->changed_in_sleep = true;
	}
	if (!covered || ktime_get_boottime() >= idtp9418_dock_deadline(&di->charge))
		di->resume_tx = false;
	di->suspended = false;
	/* A failed suspend drained the retry work before reopening admission. */
	idtp9418_retry_cutoff(di);
	if (di->changed_in_sleep) {
		di->changed_in_sleep = false;
		idtp9418_changed(di);
	}
	if (attached && (!di->charge.session || di->resume_tx)) {
		pm_wakeup_event(dev, 1000);
		mod_delayed_work(di->wq, &di->hall_irq_work, msecs_to_jiffies(10));
	}
	return 0;
}

static int idtp9418_suspend(struct device *dev)
{
	struct idtp9418_device_info *di = dev_get_drvdata(dev);
	int ret;

	/*
	 * WQ_FREEZABLE drains all in-flight I2C before device suspend. GENI
	 * suspends in noirq and reinitializes lazily after mem. Keep IRQs
	 * GPIO-only and defer new work until after the adapter is ready.
	 */
	scoped_guard(spinlock_irqsave, &di->lock) {
		di->suspended = true;
		if (idtp9418_tx_active(&di->charge)) {
			di->resume_tx = idtp9418_can_resume(&di->charge, ktime_get_boottime()) &&
					!di->irq_pending && gpiod_get_value(di->irq_gpiod) == 1;
			idtp9418_tx_off(&di->charge);
			idtp9418_push_event(di, IDTP9418_STATE_COMPLETE);
			di->changed_in_sleep = true;
		}
		di->irq_pending = false;
		ret = idtp9418_set_reverse_gpio(di, false);
		if (ret)
			di->resume_tx = false;
		pm_relax(dev);
	}
	idtp9418_drain(di);
	if (ret) {
		/* The PM core won't resume the device whose suspend failed. */
		idtp9418_resume(dev);
		return ret;
	}
	idtp9418_hall_wake(di, device_may_wakeup(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(idtp9418_pm_ops, idtp9418_suspend, idtp9418_resume);

static void idtp9418_quiesce(struct idtp9418_device_info *di)
{
	int ret;

	scoped_guard(spinlock_irqsave, &di->lock) {
		di->removing = true;
		idtp9418_detach(di);
		ret = idtp9418_set_reverse_gpio(di, false);
	}
	wake_up_all(&di->wait_queue);
	/* No asynchronous recovery may outlive shutdown or GPIO ownership. */
	for (int i = 0; ret && i < IDTP9418_CUTOFF_RETRIES; i++) {
		msleep(IDTP9418_CUTOFF_RETRY_MS);
		scoped_guard(spinlock_irqsave, &di->lock)
			ret = idtp9418_set_reverse_gpio(di, false);
	}
	if (ret)
		dev_crit(di->dev, "Failed to turn off reverse power during shutdown\n");
	idtp9418_drain(di);
	pm_relax(di->dev);
}

/* Devres releases the IRQs first, and the power supply and GPIOs last. */
static void idtp9418_release(void *data)
{
	struct idtp9418_device_info *di = data;

	idtp9418_quiesce(di); /* Also covers partial probe failure. */
	destroy_workqueue(di->wq);
}

static int idtp9418_probe(struct i2c_client *client)
{
	struct idtp9418_device_info *di;
	struct i2c_adapter *adapter = to_i2c_adapter(client->dev.parent);
	struct power_supply_config idtp_cfg = { 0 };
	struct power_supply_desc *psy_desc;
	int ret = 0;

	if (!i2c_check_functionality(adapter, I2C_FUNC_SMBUS_BYTE))
		return -EIO;

	di = kzalloc(sizeof(*di), GFP_KERNEL);
	if (!di)
		return -ENOMEM;

	kref_init(&di->ref);
	ret = devm_add_action_or_reset(&client->dev, idtp9418_put, di);
	if (ret)
		return ret;

	di->dev = &client->dev;
	spin_lock_init(&di->lock);
	idtp9418_end_session(&di->charge);
	di->charge.control_soc = 0xff;
	di->charge.limit = LIMIT_SOC;

	di->regmap = devm_regmap_init_i2c(client, &i2c_idtp9418_regmap_config);
	if (IS_ERR(di->regmap)) {
		dev_err(&client->dev, "Failed to init regmap: %ld\n",
			PTR_ERR(di->regmap));
		return PTR_ERR(di->regmap);
	}

	INIT_DELAYED_WORK(&di->irq_work, idtp9418_irq_work);
	INIT_DELAYED_WORK(&di->hall_irq_work, idtp9418_hall_irq_work);
	INIT_DELAYED_WORK(&di->charge_monitor_work,
			  idtp9418_charge_monitor_work);
	INIT_DELAYED_WORK(&di->cutoff_work, idtp9418_cutoff_work);
	INIT_WORK(&di->mi_uevent_work, idtp9418_mi_uevent_work);
	hrtimer_setup(&di->watchdog, idtp9418_watchdog, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
	init_waitqueue_head(&di->wait_queue);
	INIT_KFIFO(di->kfifo);

	/* The I2C core drops the wake source on probe failure and removal. */
	if (!device_may_wakeup(di->dev)) {
		ret = device_init_wakeup(di->dev, true);
		if (ret)
			return ret;
	}
	i2c_set_clientdata(client, di);

	ret = idtp9418_parse_dt(di);
	if (ret < 0)
		return ret;

	ret = idtp9418_pinctrl_init(di);
	if (ret < 0)
		return ret;

	psy_desc = devm_kzalloc(&client->dev, sizeof(*psy_desc), GFP_KERNEL);
	if (!psy_desc)
		return -ENOMEM;
	psy_desc->name = IDT_DRIVER_NAME;
	/* Report as wireless so Android/DevCheck don't mistake pen coil for main battery. */
	psy_desc->type = POWER_SUPPLY_TYPE_WIRELESS;
	psy_desc->properties = idtp9418_props;
	psy_desc->num_properties = ARRAY_SIZE(idtp9418_props);
	psy_desc->get_property = idtp9418_get_property;
	psy_desc->set_property = idtp9418_set_property;
	psy_desc->property_is_writeable = idtp9418_property_is_writeable;

	di->wq = alloc_ordered_workqueue("idtp9418", WQ_FREEZABLE);
	if (!di->wq)
		return -ENOMEM;

	idtp_cfg.drv_data = di;
	idtp_cfg.attr_grp = idtp9418_groups;
	di->psy = devm_power_supply_register(&client->dev, psy_desc, &idtp_cfg);
	if (IS_ERR(di->psy)) {
		destroy_workqueue(di->wq);
		dev_err(&client->dev, "Failed to register power supply\n");
		return PTR_ERR(di->psy);
	}

	ret = devm_add_action_or_reset(di->dev, idtp9418_release, di);
	if (ret)
		return ret;

	ret = idtp9418_irq_request(di);
	if (ret < 0)
		return ret;

	ret = idtp9418_hall_irq_request(di);
	if (ret < 0)
		return ret;

	di->miscdev.minor = MISC_DYNAMIC_MINOR;
	di->miscdev.name = IDT_DRIVER_NAME;
	di->miscdev.fops = &idtp9418_fops;
	di->miscdev.mode = 0660;
	ret = misc_register(&di->miscdev);
	if (ret < 0) {
		dev_err(&client->dev, "Failed to register misc device\n");
		return ret;
	}

	/* Boot dock auto-detection: start charging if pen is already attached at boot */
	queue_delayed_work(di->wq, &di->hall_irq_work, msecs_to_jiffies(500));

	dev_info(di->dev, "idtp9418 probe success (with /dev/idtp9418)\n");
	return 0;
}

static void idtp9418_shutdown(struct i2c_client *client)
{
	struct idtp9418_device_info *di = i2c_get_clientdata(client);

	idtp9418_hall_wake(di, false);
	idtp9418_quiesce(di);
}

static void idtp9418_remove(struct i2c_client *client)
{
	struct idtp9418_device_info *di = i2c_get_clientdata(client);

	idtp9418_shutdown(client);
	misc_deregister(&di->miscdev);
}

static const struct i2c_device_id idtp9418_id[] = {
	{ IDT_DRIVER_NAME, 0 },
	{}
};

static const struct of_device_id idt_match_table[] = {
	{ .compatible = "idt,p9418" },
	{}
};
MODULE_DEVICE_TABLE(of, idt_match_table);
MODULE_DEVICE_TABLE(i2c, idtp9418_id);

static struct i2c_driver idtp9418_driver = {
	.driver = {
		.name = IDT_DRIVER_NAME,
		.of_match_table = idt_match_table,
		.pm = pm_sleep_ptr(&idtp9418_pm_ops),
	},
	.probe = idtp9418_probe,
	.remove = idtp9418_remove,
	.shutdown = idtp9418_shutdown,
	.id_table = idtp9418_id,
};

module_i2c_driver(idtp9418_driver);
MODULE_DESCRIPTION("IDTP9418 Reverse Charging Driver");
MODULE_LICENSE("GPL");
