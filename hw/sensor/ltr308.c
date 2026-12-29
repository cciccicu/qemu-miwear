/*
 * Lite-On LTR-308ALS. The AP configures a polling interval and reads
 * ALS_DATA as a single little-endian value. The input is an ADC count
 * after gain/integration; conversion to lux is a guest responsibility.
 * This part has no independently readable IR channel.
 *
 * Register layout: LTR-308ALS-01 data sheet and NuttX ltr308_uorb.c.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/bes-input.h"
#include "migration/vmstate.h"

#define TYPE_LTR308 "ltr308"
OBJECT_DECLARE_SIMPLE_TYPE(LTR308State, LTR308)

enum {
    MAIN_CTRL = 0x00,
    MEAS_RATE = 0x04,
    GAIN = 0x05,
    PART_ID = 0x06,
    MAIN_STATUS = 0x07,
    ALS_DATA = 0x0d,
    ENABLE = BIT(1),
    RESET = BIT(4),
    DATA_READY = BIT(3),
    POWER_ON = BIT(5),
};

struct LTR308State {
    I2CSlave parent_obj;
    uint8_t regs[256];
    uint8_t reg;
    bool addressed;
    uint16_t ambient;
    uint16_t infrared;
    uint64_t samples;
    int64_t last_ms;
};

static void ltr308_update(LTR308State *s)
{
    static const uint16_t periods[] = { 25, 50, 100, 200, 500, 1000, 2000, 2000 };
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    unsigned period = periods[s->regs[MEAS_RATE] & 7];
    int64_t count = (now - s->last_ms) / period;

    if (!(s->regs[MAIN_CTRL] & ENABLE)) {
        s->last_ms = now;
    } else if (count > 0) {
        s->last_ms += count * period;
        s->samples += count;
        s->regs[ALS_DATA] = s->ambient;
        s->regs[ALS_DATA + 1] = s->ambient >> 8;
        s->regs[ALS_DATA + 2] = 0;
        s->regs[MAIN_STATUS] |= DATA_READY;
    }
}

void ltr308_light(Object *obj, int32_t ambient, int32_t infrared)
{
    LTR308State *s = LTR308(obj);

    ltr308_update(s);
    s->ambient = ambient;
    s->infrared = infrared;
}

void ltr308_status(Object *obj, QDict *d)
{
    LTR308State *s = LTR308(obj);

    ltr308_update(s);
    bes_light_status(d, s->ambient, s->infrared, s->samples);
}

static void ltr308_reset(DeviceState *dev)
{
    LTR308State *s = LTR308(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[PART_ID] = 0xb1;
    s->regs[MEAS_RATE] = 0x22;
    s->regs[GAIN] = 1;
    s->regs[MAIN_STATUS] = POWER_ON;
    s->reg = 0;
    s->addressed = false;
    s->last_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

static int ltr308_event(I2CSlave *dev, enum i2c_event event)
{
    LTR308State *s = LTR308(dev);

    if (event == I2C_START_SEND) {
        s->addressed = false;
    } else if (event == I2C_START_RECV) {
        /* A burst cannot tear a sample across two integration periods. */
        ltr308_update(s);
    }
    return 0;
}

static int ltr308_send(I2CSlave *dev, uint8_t data)
{
    LTR308State *s = LTR308(dev);
    uint8_t reg;

    if (!s->addressed) {
        s->addressed = true;
        s->reg = data;
        return 0;
    }
    reg = s->reg++;
    switch (reg) {
    case MAIN_CTRL:
        ltr308_update(s);
        if (data & RESET) {
            ltr308_reset(DEVICE(dev));
        } else {
            s->regs[reg] = data & ENABLE;
        }
        break;
    case MEAS_RATE:
        ltr308_update(s);
        s->regs[reg] = data;
        s->last_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
        break;
    case GAIN:
        s->regs[reg] = data & 7;
        break;
    default:
        break;
    }
    return 0;
}

static uint8_t ltr308_recv(I2CSlave *dev)
{
    LTR308State *s = LTR308(dev);
    uint8_t reg = s->reg++;
    uint8_t result = s->regs[reg];

    if (reg == MAIN_STATUS) {
        s->regs[MAIN_STATUS] &= ~POWER_ON;
    } else if (reg == ALS_DATA) {
        s->regs[MAIN_STATUS] &= ~DATA_READY;
    }
    return result;
}

static void ltr308_init(Object *obj)
{
    LTR308(obj)->ambient = 2048;
}

static const VMStateDescription vmstate_ltr308 = {
    .name = TYPE_LTR308,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, LTR308State),
        VMSTATE_UINT8_ARRAY(regs, LTR308State, 256),
        VMSTATE_UINT8(reg, LTR308State),
        VMSTATE_BOOL(addressed, LTR308State),
        VMSTATE_UINT16(ambient, LTR308State),
        VMSTATE_UINT16(infrared, LTR308State),
        VMSTATE_UINT64(samples, LTR308State),
        VMSTATE_INT64(last_ms, LTR308State),
        VMSTATE_END_OF_LIST()
    },
};

static void ltr308_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->event = ltr308_event;
    sc->send = ltr308_send;
    sc->recv = ltr308_recv;
    device_class_set_legacy_reset(dc, ltr308_reset);
    dc->vmsd = &vmstate_ltr308;
}

static const TypeInfo ltr308_types[] = {
    {
        .name = TYPE_LTR308,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(LTR308State),
        .instance_init = ltr308_init,
        .class_init = ltr308_class_init,
    },
};

DEFINE_TYPES(ltr308_types)
