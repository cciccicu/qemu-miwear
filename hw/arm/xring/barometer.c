/*
 * MSPC120 pressure transducer on the XRING sensor processor bus.
 * Digital interface inferred from the o62m SP and its calibration math.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "qobject/qdict.h"
#include "t1.h"

#define TYPE_XR_BARO "xring-mspc120"
OBJECT_DECLARE_SIMPLE_TYPE(XRingBaro, XR_BARO)

struct XRingBaro {
    I2CSlave parent;
    bool pointer, active, latched;
    uint8_t addr, regs[256];
    int32_t pa, centi_c;
    uint64_t reads, writes, samples;
};

/*
 * Synthetic, linear sensor trim. The SP decodes these 18 OTP bytes
 * into coefficients near {70000, 4096, 0, 0, 0, 0, 0, 0}.
 * The driver, not this peripheral, applies compensation and filtering.
 */
static const uint8_t baro_trim[] = {
    0x9c, 0x40, 0x50, 0x00, 0x1f, 0x40, 0x7f, 0xff, 0x00,
    0x00, 0x00, 0x75, 0x30, 0x75, 0x00, 0x30, 0x75, 0x30,
};

static void baro_reset(Object *obj, ResetType type)
{
    XRingBaro *b = XR_BARO(obj);

    b->addr = 0;
    b->pointer = b->latched = b->active = false;
    b->reads = b->writes = b->samples = 0;
    memset(b->regs, 0, sizeof(b->regs));
    b->regs[0x10] = 0x13;
    memcpy(&b->regs[0x14], baro_trim, sizeof(baro_trim));
}

/* The SP polls T and P in five separate I2C transfers. */
static void baro_latch(XRingBaro *b)
{
    uint32_t raw = (b->pa - 70000) * 64;
    int64_t t = (int64_t)(b->centi_c * 100 - 104280) * 16384;
    int32_t temp = (t + (t < 0 ? -723648 : 723648)) / 1447296;

    /* Signed 24-bit pressure and 15-bit temperature, MSB first. */
    b->regs[0x55] = raw >> 16;
    b->regs[0x56] = raw >> 8;
    b->regs[0x57] = raw;
    stw_be_p(&b->regs[0x58], temp & 0x7fff);
    b->latched = true;
}

static int baro_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        XR_BARO(dev)->pointer = true;
    }
    return 0;
}

static int baro_write(I2CSlave *dev, uint8_t value)
{
    XRingBaro *b = XR_BARO(dev);
    uint8_t reg;

    if (b->pointer) {
        b->pointer = false;
        b->addr = value;
        return 0;
    }
    reg = b->addr++;
    b->writes++;
    qemu_log_mask(LOG_UNIMP, "xring-baro W %02x %02x\n", reg, value);
    /* Observed standby / configuration / measurement sequences. */
    switch (reg) {
    case 0x50:
        if (value & BIT(5)) {
            b->active = b->latched = false;
        }
        break;
    case 0x5a:
        break;
    case 0x5b:
        b->active = value & BIT(7);
        b->latched = false;
        break;
    default:
        return 0;
    }
    b->regs[reg] = value;
    return 0;
}

static uint8_t baro_read(I2CSlave *dev)
{
    XRingBaro *b = XR_BARO(dev);
    uint8_t reg = b->addr++;

    b->reads++;
    if (b->active) {
        if (reg == 0x58 || (reg == 0x55 && !b->latched)) {
            baro_latch(b);
        } else if (reg == 0x57 && b->latched) {
            b->latched = false;
            b->samples++;
        }
    }
    qemu_log_mask(LOG_UNIMP, "xring-baro R %02x %02x\n", reg, b->regs[reg]);
    return b->regs[reg];
}

static void baro_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = baro_reset;
    sc->recv = baro_read;
    sc->send = baro_write;
    sc->event = baro_event;
}

static const TypeInfo baro_types[] = {
    {
        .name = TYPE_XR_BARO,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(XRingBaro),
        .class_init = baro_class_init,
    },
};
DEFINE_TYPES(baro_types)

static void baro_set(Object *obj, Visitor *v, const char *name,
                     void *opaque, Error **errp)
{
    XRingBaro *b = XRING_MACHINE(obj)->sensor.baro;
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
    b->pa = p->value;
    b->centi_c = p->next->value;
}

void xring_baro_status(XRingState *s, QDict *d)
{
    XRingBaro *b = s->sensor.baro;

    if (b) {
        qdict_put_int(d, "baro_pa", b->pa);
        qdict_put_int(d, "baro_centi_c", b->centi_c);
    }
    qdict_put_int(d, "baro_reads", b ? b->reads : 0);
    qdict_put_int(d, "baro_writes", b ? b->writes : 0);
    qdict_put_int(d, "baro_samples", b ? b->samples : 0);
    qdict_put_bool(d, "baro_active", b && b->active);
}

void xring_baro_init(XRingState *s, I2CBus *bus)
{
    I2CSlave *dev = i2c_slave_new(TYPE_XR_BARO, 0x64);
    XRingBaro *b = XR_BARO(dev);

    s->sensor.baro = b;
    b->pa = 101325;
    b->centi_c = 2500;
    object_property_add(OBJECT(s), "barometer", "int32List", NULL,
                        baro_set, NULL, NULL);
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
