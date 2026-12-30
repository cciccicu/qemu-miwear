/*
 * XRING T1 charger ICs. Model the register interface and cable edges,
 * independently of the AP's charging policy and battery gauge.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/misc/da9168.h"
#include "hw/misc/sy6103x.h"
#include "qobject/qdict.h"
#include "t1.h"

int xring_charger_ma(XRingState *s)
{
    if (s->board->da9168) {
        return da9168_current_ma(DA9168(s->charger));
    }
    return sy6103x_current_ma(SY6103X(s->charger));
}

static bool charger_get(Object *obj, Error **errp)
{
    return XRING_MACHINE(obj)->vbus;
}

static void charger_set(Object *obj, bool online, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);

    qemu_set_irq(qdev_get_gpio_in_named(DEVICE(s->charger), "vbus", 0), online);
    xring_pmic_vbus(s, online);
}

void xring_charger_status(XRingState *s, QDict *d)
{
    qdict_put_bool(d, "vbus", s->vbus);
    qdict_put_int(d, "vbus_edges", s->vbus_edges);
    if (s->board->da9168) {
        DA9168State *c = DA9168(s->charger);

        qdict_put_int(d, "charger_reads", c->reads);
        qdict_put_int(d, "charger_writes", c->writes);
        qdict_put_bool(d, "charger_active", da9168_charging(c));
    } else {
        SY6103XState *c = SY6103X(s->charger);

        qdict_put_int(d, "charger_reads", c->reads);
        qdict_put_int(d, "charger_writes", c->writes);
        qdict_put_bool(d, "charger_active", sy6103x_charging(c));
    }
}

static void charger_changed(void *opaque)
{
    xring_gauge_update(opaque);
}

void xring_charger_init(XRingState *s, I2CBus *bus)
{
    I2CSlave *dev;

    if (s->board->da9168) {
        dev = i2c_slave_new(TYPE_DA9168, 0x68);
        DA9168(dev)->changed = charger_changed;
        DA9168(dev)->opaque = s;
    } else {
        dev = i2c_slave_new(TYPE_SY6103X, 0x07);
        SY6103X(dev)->mode = SY6103X_PROGRAMMED;
        SY6103X(dev)->changed = charger_changed;
        SY6103X(dev)->opaque = s;
    }
    s->charger = dev;
    object_property_add_bool(OBJECT(s), "vbus", charger_get, charger_set);
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
