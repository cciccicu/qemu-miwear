/*
 * BES intersystem mailbox register pairs.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_BES_MAILBOX_H
#define HW_MISC_BES_MAILBOX_H

#include "hw/core/qdev.h"

void best1600_mailboxes(DeviceState *ap, DeviceState *bth, DeviceState *sens);
void best1502_mailboxes(DeviceState *ap, DeviceState *sens, bool is_1502x);

#endif
