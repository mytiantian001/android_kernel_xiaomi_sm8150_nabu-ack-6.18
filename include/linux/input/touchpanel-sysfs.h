/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_INPUT_TOUCHPANEL_SYSFS_H
#define _LINUX_INPUT_TOUCHPANEL_SYSFS_H

#include <linux/kobject.h>
#include <linux/notifier.h>

#if IS_ENABLED(CONFIG_TOUCHPANEL_SYSFS)
struct kobject *touchpanel_sysfs_get(void);
void touchpanel_sysfs_put(struct kobject *kobj);
int touchpanel_register_double_tap(struct notifier_block *nb);
void touchpanel_unregister_double_tap(struct notifier_block *nb);
int touchpanel_set_double_tap(bool enable);
bool touchpanel_get_double_tap(void);
#else
static inline struct kobject *touchpanel_sysfs_get(void)
{
	return NULL;
}

static inline void touchpanel_sysfs_put(struct kobject *kobj)
{
}

static inline int touchpanel_register_double_tap(struct notifier_block *nb)
{
	return -ENODEV;
}

static inline void touchpanel_unregister_double_tap(struct notifier_block *nb)
{
}

static inline int touchpanel_set_double_tap(bool enable)
{
	return -ENODEV;
}

static inline bool touchpanel_get_double_tap(void)
{
	return false;
}
#endif

#endif /* _LINUX_INPUT_TOUCHPANEL_SYSFS_H */

