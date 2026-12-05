/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 * $Id$
 *
 * Copyright (C) 2026 Skye Green
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This software is distributed on an "AS IS" basis, WITHOUT WARRANTY OF ANY
 * KIND, either express or implied.
 *
 ****************************************************************************/

#ifndef BT_HCI_H
#define BT_HCI_H

// Enables and registers the HCI driver for the target.
// Returns NULL on success or an error message. Can spawn up to one thread.
const char *bt_hci_enable(void);

// Disables the HCI driver for the target.
// If bt_hci_enable spawned any threads, they must exit now.
// Guaranteed to be called after Bluedroid deinit.
void bt_hci_disable(void);

/* Preferred SBC bitrate limit in kbit/s, or zero for the codec default. */
unsigned int bt_hci_sbc_bitrate_limit(void);

#endif
