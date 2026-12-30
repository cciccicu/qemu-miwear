/*
 * Silergy SY6103X battery charger (I2C)
 *
 * This code is licensed under the GPL version 2 or later.
 */

#ifndef HW_MISC_SY6103X_H
#define HW_MISC_SY6103X_H

#include "hw/i2c/i2c.h"

#define TYPE_SY6103X "sy6103x"
OBJECT_DECLARE_SIMPLE_TYPE(SY6103XState, SY6103X)

/* Two observed register behaviours. The exact part suffixes are unknown. */
typedef enum SY6103XMode {
    SY6103X_EXTERNAL,    /* Power-good bit 2, external full input */
    SY6103X_PROGRAMMED,  /* VBUS bit 1, register-controlled charging */
} SY6103XMode;

struct SY6103XState {
    I2CSlave parent_obj;
    SY6103XMode mode;
    uint8_t regs[256], ptr;
    bool ptr_set, vbus, full;
    uint64_t reads, writes;
    void (*changed)(void *opaque);
    void *opaque;
};

bool sy6103x_charging(SY6103XState *s);
int sy6103x_current_ma(SY6103XState *s);

#endif
