/*
 * XRING T1 charger ICs. Model the register interface and cable edges,
 * independently of the AP's charging policy and battery gauge.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "qobject/qdict.h"
#include "t1.h"

#define TYPE_XR_CHARGER "xring-charger"
OBJECT_DECLARE_SIMPLE_TYPE(XRingCharger, XR_CHARGER)

struct XRingCharger {
    I2CSlave parent;
    XRingState *soc;
    bool da, pointer;
    uint8_t reg[256], addr;
    uint64_t reads, writes;
};

static bool charging(XRingCharger *c)
{
    if (!c->soc->vbus) {
        return false;
    }
    if (c->da) {
        return !(c->reg[0x15] & BIT(3)) && (c->reg[0x16] & 1);
    }
    /* SY6103X: an active-low enable, and a high-impedance switch. */
    return !(c->reg[1] & (BIT(3) | BIT(4)));
}

/* Current requested by the AP, ignoring analog input/thermal limits. */
int xring_charger_ma(XRingState *s)
{
    XRingCharger *c = s->charger;

    if (!charging(c)) {
        return 0;
    }
    if (c->da) {
        unsigned code = c->reg[0x19] & 0x7f;
        return MIN(code, 100) * ((c->reg[0x19] & BIT(7)) ? 20 : 5);
    }
    return ((c->reg[2] & 0x3f) + 1) * 8;
}

/* Renesas DA9168 rev 2.2, tables 26 and 62-64. */
static void charger_defaults(XRingCharger *c)
{
    static const uint8_t settings[] = {
        0x3b, 0x44, 0x01, 0x34, 0x38, 0x9a, 0x56, /* PMC_SYS */
        0x0e, 0x00, 0x0f, 0x19, 0x17, 0x00, 0x0c, /* PMC_CHG */
        0x44, 0x22, 0x22, 0x00, 0x54, /* PMC_LDO */
    };

    memset(c->reg, 0, sizeof(c->reg));
    if (c->da) {
        memset(&c->reg[0x0a], 0xff, 5); /* IRQ masks */
        memcpy(&c->reg[0x0f], settings, sizeof(settings));
        c->reg[0x42] = 0xe7;
        c->reg[0x43] = 0x30;
        c->reg[0x44] = 0xdc;
    } else {
        c->reg[0x60] = 0x98;
    }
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
    qemu_log_mask(LOG_UNIMP, "%s W %02x %02x\n",
                  c->da ? "da9168" : "sy6103x", reg, val);
    if (c->da) {
        if (reg == 0x12 && (val & 1)) {
            charger_defaults(c);
        } else if (reg >= 5 && reg <= 9 && (c->reg[0xf] & BIT(7))) {
            c->reg[reg] &= ~val;
        } else if (reg >= 0xa && reg <= 0x21) {
            c->reg[reg] = val;
        }
    } else if (reg == 2 && (val & 0x80)) {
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
    if (c->da) {
        switch (reg) {
        case 0: /* VSYS and VBAT are present even with VBUS removed. */
            value = 3 | (online ? BIT(3) : 0);
            break;
        case 1:
            value = online ? 0 : BIT(3);
            break;
        case 3: /* Constant current. No automatic charge termination. */
            value = charging(c) ? BIT(2) : 0;
            break;
        case 5 ... 9:
            if (!(c->reg[0xf] & BIT(7))) {
                c->reg[reg] = 0;
            }
            break;
        }
    } else if (reg == 8) {
        value = (online ? 2 : 0) | (charging(c) ? 0x10 : 0);
    }
    qemu_log_mask(LOG_UNIMP, "%s R %02x %02x\n",
                  c->da ? "da9168" : "sy6103x", reg, value);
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

    if (s->charger->da && s->vbus != online) {
        s->charger->reg[5] |= BIT(3); /* VBUS_OK transition */
        s->charger->reg[6] |= BIT(3); /* VBUS_UV transition */
    }
    xring_pmic_vbus(s, online);
}

void xring_charger_status(XRingState *s, QDict *d)
{
    qdict_put_bool(d, "vbus", s->vbus);
    qdict_put_int(d, "vbus_edges", s->vbus_edges);
    qdict_put_int(d, "charger_reads", s->charger->reads);
    qdict_put_int(d, "charger_writes", s->charger->writes);
    qdict_put_bool(d, "charger_active", charging(s->charger));
}

void xring_charger_init(XRingState *s, I2CBus *bus)
{
    bool da = s->board->da9168;
    I2CSlave *dev = i2c_slave_new(TYPE_XR_CHARGER, da ? 0x68 : 0x07);
    XRingCharger *c = XR_CHARGER(dev);

    c->soc = s;
    c->da = da;
    s->charger = c;
    object_property_add_bool(OBJECT(s), "vbus", charger_get, charger_set);
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
