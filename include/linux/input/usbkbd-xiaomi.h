/*
 * Copyright (c) 2024 Sebastiano Barezzi <seba@sebaubuntu.dev>
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License version 2 as published by
 * the Free Software Foundation.
 */

#ifndef _USBKBD_XIAOMI_H
#define _USBKBD_XIAOMI_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_HID_XIAOMI)
void xiaomi_keyboard_connection_change(bool connected);
void xiaomi_keyboard_request_state_query(void);
bool xiaomi_keyboard_is_pogo_connected(void);
#else
static inline void xiaomi_keyboard_connection_change(bool connected) { }
static inline void xiaomi_keyboard_request_state_query(void) { }
static inline bool xiaomi_keyboard_is_pogo_connected(void) { return false; }
#endif

#endif /* _USBKBD_XIAOMI_H */
