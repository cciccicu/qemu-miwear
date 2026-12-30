/* XRING AP connection to the AW86225 haptic controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/ram-haptic.h"
#include "t1.h"

void xring_haptic_init(XRingState *s, I2CBus *bus)
{
    s->haptic = OBJECT(i2c_slave_create_simple(bus, TYPE_AW86225, 0x58));
}

void xring_haptic_status(XRingState *s, QDict *d)
{
    ram_haptic_status(s->haptic, d);
}
