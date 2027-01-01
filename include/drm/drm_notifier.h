/*
 * Copyright (c) 2019, The Linux Foundation. All rights reserved.
 * Copyright (C) 2021 XiaoMi, Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#ifndef _DRM_NOTIFIER_H_
#define _DRM_NOTIFIER_H_

#include <linux/notifier.h>

/* A hardware display blank change occurred */
#define MI_DRM_EVENT_BLANK              0x01
/* A hardware display blank early change occurred */
#define MI_DRM_EARLY_EVENT_BLANK        0x02

enum drm_notifier_data {
	/* panel: power on */
	MI_DRM_BLANK_UNBLANK,
	/* panel: power down */
	MI_DRM_BLANK_POWERDOWN,
};

int mi_drm_register_client(struct notifier_block *nb);
int mi_drm_register_client_get_state(struct notifier_block *nb,
				     enum drm_notifier_data *state);
int mi_drm_unregister_client(struct notifier_block *nb);
int mi_drm_notifier_call_chain(unsigned long val, void *v);

enum nabu_panel_event {
	NABU_PANEL_SLEEP_DONE,	/* both hosts have finished post_disable */
	NABU_PANEL_RECHECK,	/* preference or lid changed */
	NABU_PANEL_SHUTDOWN,
};

struct nabu_panel {
	void (*notify)(struct nabu_panel *panel, enum nabu_panel_event event);
};

/* Synchronous calls from the Nabu panel, under its lifecycle lock. */
enum nabu_touch_event {
	NABU_TOUCH_QUIESCE = 3,	/* reserve a healthy controller before DCS */
	NABU_TOUCH_ARM,		/* enter gesture mode after DSI shutdown */
	NABU_TOUCH_CHECK,	/* recheck before acting on queued revocation */
	NABU_TOUCH_RESTORE,	/* drain before system PM restores an active panel */
	NABU_TOUCH_DISARM,	/* barrier before shared reset */
};

bool nabu_drm_touch(enum nabu_touch_event event);
int nabu_drm_register_panel(struct nabu_panel *panel);
void nabu_drm_unregister_panel(struct nabu_panel *panel);
void nabu_drm_panel_notify(enum nabu_panel_event event);

#endif /* _DRM_NOTIFIER_H */
