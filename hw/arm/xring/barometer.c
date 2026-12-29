/* XRING SP connection to the MSPC120 pressure sensor.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/mspc120.h"
#include "t1.h"

static void baro_set(Object *obj, Visitor *v, const char *name,
                     void *opaque, Error **errp)
{
    g_autoptr(int32List) p = NULL;

    if (!visit_type_int32List(v, name, &p, errp)) {
        return;
    }
    if (!p || !p->next || p->next->next ||
        p->value < 30000 || p->value > 110000 ||
        p->next->value < -4000 || p->next->value > 8500) {
        error_setg(errp, "expected [30000..110000 Pa, -4000..8500 centi-C]");
        return;
    }
    mspc120_environment(XRING_MACHINE(obj)->sensor.baro,
                        p->value, p->next->value);
}

void xring_baro_status(XRingState *s, QDict *d)
{
    mspc120_status(s->sensor.baro, d);
}

void xring_baro_init(XRingState *s, I2CBus *bus)
{
    I2CSlave *dev = i2c_slave_new(TYPE_MSPC120, 0x64);

    s->sensor.baro = OBJECT(dev);
    object_property_add(OBJECT(s), "barometer", "int32List", NULL,
                        baro_set, NULL, NULL);
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
