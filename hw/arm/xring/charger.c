/*
 * XRING T1 charger ICs. Model the register interface and cable edges,
 * independently of the AP's charging policy and battery gauge.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/misc/da9168.h"
#include "qobject/qdict.h"
#include "t1.h"

#define TYPE_XR_CHARGER "xring-charger"
OBJECT_DECLARE_SIMPLE_TYPE(XRingCharger, XR_CHARGER)

struct XRingCharger {
    I2CSlave parent;
    XRingState *soc;
    bool pointer;
    uint8_t reg[256], addr;
    uint64_t reads, writes;
};

static bool charging(XRingCharger *c)
{
    if (!c->soc->vbus) {
        return false;
    }
    /* SY6103X: an active-low enable, and a high-impedance switch. */
    return !(c->reg[1] & (BIT(3) | BIT(4)));
}

/* Current requested by the AP, ignoring analog input/thermal limits. */
int xring_charger_ma(XRingState *s)
{
    XRingCharger *c;

    if (s->board->da9168) {
        return da9168_current_ma(DA9168(s->charger));
    }
    c = XR_CHARGER(s->charger);
    return charging(c) ? ((c->reg[2] & 0x3f) + 1) * 8 : 0;
}

static void charger_defaults(XRingCharger *c)
{
    memset(c->reg, 0, sizeof(c->reg));
    c->reg[0x60] = 0x98;
}

static void charger_reset(Object *obj, ResetType type)
{
    XRingCharger *c = XR_CHARGER(obj);

    c->addr = 0;
    c->pointer = false;
    c->reads = c->writes = 0;
    charger_defaults(c);
}

static int charger_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        XR_CHARGER(dev)->pointer = true;
    }
    return 0;
}

static int charger_write(I2CSlave *dev, uint8_t val)
{
    XRingCharger *c = XR_CHARGER(dev);
    uint8_t reg;

    if (c->pointer) {
        c->addr = val;
        c->pointer = false;
        return 0;
    }
    reg = c->addr++;
    c->writes++;
    qemu_log_mask(LOG_UNIMP, "sy6103x W %02x %02x\n", reg, val);
    if (reg == 2 && (val & 0x80)) {
        charger_defaults(c);
    } else if (reg != 0x60 && reg != 8) {
        c->reg[reg] = val;
    }
    xring_gauge_update(c->soc);
    return 0;
}

static uint8_t charger_read(I2CSlave *dev)
{
    XRingCharger *c = XR_CHARGER(dev);
    uint8_t reg = c->addr++;
    uint8_t value = c->reg[reg];
    bool online = c->soc->vbus;

    c->reads++;
    if (reg == 8) {
        value = (online ? 2 : 0) | (charging(c) ? 0x10 : 0);
    }
    qemu_log_mask(LOG_UNIMP, "sy6103x R %02x %02x\n", reg, value);
    return value;
}

static void charger_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = charger_reset;
    sc->recv = charger_read;
    sc->send = charger_write;
    sc->event = charger_event;
}

static const TypeInfo charger_types[] = {
    {
        .name = TYPE_XR_CHARGER,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(XRingCharger),
        .class_init = charger_class_init,
    },
};
DEFINE_TYPES(charger_types)

static bool charger_get(Object *obj, Error **errp)
{
    return XRING_MACHINE(obj)->vbus;
}

static void charger_set(Object *obj, bool online, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);

    if (s->board->da9168) {
        qemu_irq pin = qdev_get_gpio_in_named(DEVICE(s->charger), "vbus", 0);

        qemu_set_irq(pin, online);
    }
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
        XRingCharger *c = XR_CHARGER(s->charger);

        qdict_put_int(d, "charger_reads", c->reads);
        qdict_put_int(d, "charger_writes", c->writes);
        qdict_put_bool(d, "charger_active", charging(c));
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
        dev = i2c_slave_new(TYPE_XR_CHARGER, 0x07);
        XR_CHARGER(dev)->soc = s;
    }
    s->charger = dev;
    object_property_add_bool(OBJECT(s), "vbus", charger_get, charger_set);
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
