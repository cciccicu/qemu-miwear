/*
 * MSPC120 and MSPC500 pressure sensors for XRING and BES processors.
 * Digital interface inferred from the o62m SP and its calibration math.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/sensor/mspc120.h"
#include "qobject/qdict.h"

OBJECT_DECLARE_SIMPLE_TYPE(MSPC120State, MSPC120)

struct MSPC120State {
    I2CSlave parent;
    bool pointer, active, latched;
    uint8_t addr, regs[256], chip_id;
    int32_t pa, centi_c;
    uint64_t reads, writes, samples;
};

/*
 * Synthetic, linear sensor trim. The SP decodes these 18 OTP bytes
 * into coefficients near {70000, 4096, 0, 0, 0, 0, 0, 0}.
 * The driver, not this peripheral, applies compensation and filtering.
 */
static const uint8_t mspc120_trim[18] = {
    0x9c, 0x40, 0x50, 0x00, 0x1f, 0x40, 0x7f, 0xff, 0x00,
    0x00, 0x00, 0x75, 0x30, 0x75, 0x00, 0x30, 0x75, 0x30,
};

/*
 * The MSPC500 (ID 0x0e) uses a different OTP layout. N62S SENS at
 * 0x611e52 decodes nine big-endian words. The first two give offset
 * 2 * 35000 Pa and slope 4096 Pa per 2^18 counts. The other words
 * zero the higher-order terms. This keeps the raw transfer function
 * identical for both parts, including the signed temperature code.
 */
static const uint8_t mspc500_trim[18] = {
    0x88, 0xb8, 0x10, 0x00, 0x1f, 0x40, 0x7f, 0xee, 0x00,
    0x00, 0x00, 0x00, 0x75, 0x30, 0x01, 0xf4, 0x75, 0x30,
};

static void baro_reset(Object *obj, ResetType type)
{
    MSPC120State *b = MSPC120(obj);

    b->addr = 0;
    b->pointer = b->latched = b->active = false;
    b->reads = b->writes = b->samples = 0;
    memset(b->regs, 0, sizeof(b->regs));
    b->regs[0x10] = b->chip_id;
    memcpy(&b->regs[0x14], b->chip_id == 0x0e ? mspc500_trim : mspc120_trim,
           sizeof(mspc120_trim));
}

/* The SP polls T and P in five separate I2C transfers. */
static void baro_latch(MSPC120State *b)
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
        MSPC120(dev)->pointer = true;
    }
    return 0;
}

static int baro_write(I2CSlave *dev, uint8_t value)
{
    MSPC120State *b = MSPC120(dev);
    uint8_t reg;

    if (b->pointer) {
        b->pointer = false;
        b->addr = value;
        return 0;
    }
    reg = b->addr++;
    b->writes++;
    qemu_log_mask(LOG_UNIMP, "mspc120 W %02x %02x\n", reg, value);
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
    MSPC120State *b = MSPC120(dev);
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
    qemu_log_mask(LOG_UNIMP, "mspc120 R %02x %02x\n", reg, b->regs[reg]);
    return b->regs[reg];
}

static const Property baro_properties[] = {
    DEFINE_PROP_UINT8("chip-id", MSPC120State, chip_id, 0x13),
};

static void baro_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    device_class_set_props(DEVICE_CLASS(oc), baro_properties);
    RESETTABLE_CLASS(oc)->phases.hold = baro_reset;
    sc->recv = baro_read;
    sc->send = baro_write;
    sc->event = baro_event;
}

static void baro_init(Object *obj)
{
    MSPC120State *b = MSPC120(obj);

    b->pa = 101325;
    b->centi_c = 2500;
}

static const TypeInfo baro_types[] = {
    {
        .name = TYPE_MSPC120,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(MSPC120State),
        .instance_init = baro_init,
        .class_init = baro_class_init,
    },
};
DEFINE_TYPES(baro_types)

void mspc120_environment(Object *obj, int32_t pa, int32_t centi_c)
{
    MSPC120State *b = MSPC120(obj);

    b->pa = pa;
    b->centi_c = centi_c;
}

void mspc120_status(Object *obj, QDict *d)
{
    MSPC120State *b = obj ? MSPC120(obj) : NULL;

    if (b) {
        qdict_put_int(d, "baro_pa", b->pa);
        qdict_put_int(d, "baro_centi_c", b->centi_c);
    }
    qdict_put_int(d, "baro_reads", b ? b->reads : 0);
    qdict_put_int(d, "baro_writes", b ? b->writes : 0);
    qdict_put_int(d, "baro_samples", b ? b->samples : 0);
    qdict_put_bool(d, "baro_active", b && b->active);
}
