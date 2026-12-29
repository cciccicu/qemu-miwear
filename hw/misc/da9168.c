/*
 * Renesas DA9168 charger, rev 2.2, tables 26 and 62-64.
 * I2C, charge controls, requested current and VBUS edge latches.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/misc/da9168.h"
#include "qemu/log.h"

bool da9168_charging(DA9168State *s)
{
    return s->vbus && !(s->reg[0x15] & BIT(3)) && (s->reg[0x16] & 1);
}

int da9168_current_ma(DA9168State *s)
{
    unsigned code = s->reg[0x19] & 0x7f;

    if (!da9168_charging(s)) {
        return 0;
    }
    return MIN(code, 100) * ((s->reg[0x19] & BIT(7)) ? 20 : 5);
}

static void da9168_defaults(DA9168State *s)
{
    static const uint8_t settings[] = {
        0x3b, 0x44, 0x01, 0x34, 0x38, 0x9a, 0x56, /* PMC_SYS */
        0x0e, 0x00, 0x0f, 0x19, 0x17, 0x00, 0x0c, /* PMC_CHG */
        0x44, 0x22, 0x22, 0x00, 0x54, /* PMC_LDO */
    };

    memset(s->reg, 0, sizeof(s->reg));
    memset(&s->reg[0x0a], 0xff, 5); /* IRQ masks */
    memcpy(&s->reg[0x0f], settings, sizeof(settings));
    s->reg[0x42] = 0xe7;
    s->reg[0x43] = 0x30;
    s->reg[0x44] = 0xdc;
}

static void da9168_reset(Object *obj, ResetType type)
{
    DA9168State *s = DA9168(obj);

    s->addr = 0;
    s->pointer = false;
    s->reads = s->writes = 0;
    da9168_defaults(s);
}

static int da9168_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        DA9168(dev)->pointer = true;
    }
    return 0;
}

static int da9168_write(I2CSlave *dev, uint8_t val)
{
    DA9168State *s = DA9168(dev);
    uint8_t reg;

    if (s->pointer) {
        s->addr = val;
        s->pointer = false;
        return 0;
    }
    reg = s->addr++;
    s->writes++;
    qemu_log_mask(LOG_UNIMP, "da9168 W %02x %02x\n", reg, val);
    if (reg == 0x12 && (val & 1)) {
        da9168_defaults(s);
    } else if (reg >= 5 && reg <= 9 && (s->reg[0x0f] & BIT(7))) {
        s->reg[reg] &= ~val;
    } else if (reg >= 0x0a && reg <= 0x21) {
        s->reg[reg] = val;
    }
    if (s->changed) {
        s->changed(s->opaque);
    }
    return 0;
}

static uint8_t da9168_read(I2CSlave *dev)
{
    DA9168State *s = DA9168(dev);
    uint8_t reg = s->addr++;
    uint8_t value = s->reg[reg];

    s->reads++;
    switch (reg) {
    case 0: /* VSYS and VBAT are present even with VBUS removed. */
        value = 3 | (s->vbus ? BIT(3) : 0);
        break;
    case 1:
        value = s->vbus ? 0 : BIT(3);
        break;
    case 3: /* Constant current. No automatic charge termination. */
        value = da9168_charging(s) ? BIT(2) : 0;
        break;
    case 5 ... 9:
        if (!(s->reg[0x0f] & BIT(7))) {
            s->reg[reg] = 0;
        }
        break;
    }
    qemu_log_mask(LOG_UNIMP, "da9168 R %02x %02x\n", reg, value);
    return value;
}

static void da9168_vbus(void *opaque, int n, int level)
{
    DA9168State *s = DA9168(opaque);

    if (s->vbus != !!level) {
        s->reg[5] |= BIT(3); /* VBUS_OK transition */
        s->reg[6] |= BIT(3); /* VBUS_UV transition */
        s->vbus = level;
    }
}

static void da9168_init(Object *obj)
{
    qdev_init_gpio_in_named(DEVICE(obj), da9168_vbus, "vbus", 1);
}

static void da9168_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = da9168_reset;
    sc->recv = da9168_read;
    sc->send = da9168_write;
    sc->event = da9168_event;
}

static const TypeInfo da9168_types[] = {
    {
        .name = TYPE_DA9168,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(DA9168State),
        .instance_init = da9168_init,
        .class_init = da9168_class_init,
    },
};
DEFINE_TYPES(da9168_types)
