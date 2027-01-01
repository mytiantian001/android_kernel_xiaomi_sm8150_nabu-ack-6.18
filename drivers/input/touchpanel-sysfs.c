// SPDX-License-Identifier: GPL-2.0-only
#include <linux/export.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/input/touchpanel-sysfs.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/workqueue.h>

static struct kobject *touchpanel_kobj;
static DEFINE_MUTEX(double_tap_lock);
static struct notifier_block *double_tap_client;
static bool double_tap_requested;
static int double_tap_error;
static unsigned int double_tap_retries;
static void double_tap_retry(struct work_struct *work);
static DECLARE_DELAYED_WORK(double_tap_work, double_tap_retry);

/* A request can arrive before probe. Retry a failed initial delivery too. */
static int double_tap_deliver(void)
{
	static const unsigned int delays[] = { 50, 250, 1000 };
	struct notifier_block *nb = double_tap_client;

	lockdep_assert_held(&double_tap_lock);
	double_tap_error = nb ? notifier_to_errno(nb->notifier_call(nb, double_tap_requested,
								    NULL)) : 0;
	if (double_tap_error && double_tap_retries < ARRAY_SIZE(delays))
		mod_delayed_work(system_freezable_wq, &double_tap_work,
				 msecs_to_jiffies(delays[double_tap_retries++]));
	return double_tap_error;
}

static void double_tap_retry(struct work_struct *work)
{
	guard(mutex)(&double_tap_lock);
	if (double_tap_error)
		double_tap_deliver();
}

/* Nabu has a single TDDI. Only the user's request survives unbinding it. */
int touchpanel_register_double_tap(struct notifier_block *nb)
{
	guard(mutex)(&double_tap_lock);
	if (double_tap_client)
		return -EBUSY;
	double_tap_client = nb;
	double_tap_retries = 0;
	if (double_tap_deliver())
		pr_warn("touchpanel: retrying double tap policy: %d\n", double_tap_error);
	return 0;
}
EXPORT_SYMBOL_GPL(touchpanel_register_double_tap);

void touchpanel_unregister_double_tap(struct notifier_block *nb)
{
	guard(mutex)(&double_tap_lock);
	if (double_tap_client == nb) {
		double_tap_client = NULL;
		double_tap_error = 0;
		cancel_delayed_work(&double_tap_work);
	}
}
EXPORT_SYMBOL_GPL(touchpanel_unregister_double_tap);

int touchpanel_set_double_tap(bool enable)
{
	guard(mutex)(&double_tap_lock);
	double_tap_requested = enable;
	double_tap_retries = 0;
	return double_tap_deliver();
}
EXPORT_SYMBOL_GPL(touchpanel_set_double_tap);

bool touchpanel_get_double_tap(void)
{
	guard(mutex)(&double_tap_lock);
	return double_tap_requested;
}
EXPORT_SYMBOL_GPL(touchpanel_get_double_tap);

static ssize_t double_tap_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&double_tap_lock);
	if (double_tap_error)
		return double_tap_error;
	return sysfs_emit(buf, "%d\n", double_tap_requested);
}

static ssize_t double_tap_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	bool enable;
	int ret;

	if (kstrtobool(buf, &enable))
		return -EINVAL;
	guard(mutex)(&double_tap_lock);
	double_tap_requested = enable;
	double_tap_retries = 0;
	ret = double_tap_deliver();
	if (ret)
		return ret;
	return count;
}

static struct kobj_attribute double_tap_attr = __ATTR_RW(double_tap);

struct kobject *touchpanel_sysfs_get(void)
{
	return kobject_get(touchpanel_kobj);
}
EXPORT_SYMBOL_GPL(touchpanel_sysfs_get);

void touchpanel_sysfs_put(struct kobject *kobj)
{
	kobject_put(kobj);
}
EXPORT_SYMBOL_GPL(touchpanel_sysfs_put);

static int __init touchpanel_sysfs_init(void)
{
	touchpanel_kobj = kobject_create_and_add("touchpanel", NULL);
	if (!touchpanel_kobj)
		return -ENOMEM;

	if (of_machine_is_compatible("xiaomi,nabu"))
		return sysfs_create_file(touchpanel_kobj, &double_tap_attr.attr);

	return 0;
}
subsys_initcall(touchpanel_sysfs_init);

