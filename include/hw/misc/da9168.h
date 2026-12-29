/*
 * Renesas DA9168 charger
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_DA9168_H
#define HW_MISC_DA9168_H

#include "hw/i2c/i2c.h"

#define TYPE_DA9168 "da9168"
OBJECT_DECLARE_SIMPLE_TYPE(DA9168State, DA9168)

struct DA9168State {
    I2CSlave parent_obj;
    bool vbus, pointer;
    uint8_t reg[256], addr;
    uint64_t reads, writes;
    /* Optional board gauge integrating current over virtual time. */
    void (*changed)(void *opaque);
    void *opaque;
};

bool da9168_charging(DA9168State *s);
int da9168_current_ma(DA9168State *s);

#endif
