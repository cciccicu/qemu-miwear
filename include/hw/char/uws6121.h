/* Unisoc UWS6121E UART download port. SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_CHAR_UWS6121_H
#define HW_CHAR_UWS6121_H

#include "chardev/char.h"
#include "hw/core/irq.h"

enum {
    UWS6121_ENABLE,
    UWS6121_PBINT,
};

Chardev *uws6121_create(const char *path, Error **errp);
qemu_irq uws6121_input(Chardev *chr, unsigned pin);

#endif
