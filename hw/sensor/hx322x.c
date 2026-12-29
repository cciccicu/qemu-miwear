/*
 * HX322x ambient-light front end (KIWI revision 2).
 *
 * P62 AP I2C1: register 0 is the part revision. The driver enables ALS
 * through GLOBAL_CTRL0 / CTRL3 / 0x66, latches one frame with 0x31 and
 * reads twelve bytes from 0x01. Only the polling path is modelled. ADC
 * inputs are raw counts, independent of panel brightness. Conversion
 * to lux, compensation and the brightness curve belong to the guest.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/bes-input.h"
#include "migration/vmstate.h"

#define TYPE_HX322X "hx322x"
OBJECT_DECLARE_SIMPLE_TYPE(HX322xState, HX322X)

#define CHIP_ID         0x00
#define GLOBAL_CTRL0    0x20
#define GLOBAL_CTRL3    0x23
#define FRAME_CTRL      0x31
#define CHANNEL_CTRL    0x66

struct HX322xState {
    I2CSlave parent_obj;
    uint8_t regs[256];
    uint8_t reg;
    bool addressed;
    uint16_t ambient;
    uint16_t infrared;
    uint64_t samples;
};

void hx322x_light(Object *obj, uint16_t ambient, uint16_t infrared)
{
    HX322xState *s = HX322X(obj);

    s->ambient = ambient;
    s->infrared = infrared;
}

void hx322x_status(Object *obj, QDict *d)
{
    HX322xState *s = HX322X(obj);
    QList *adc = qlist_new();

    qlist_append_int(adc, s->ambient);
    qlist_append_int(adc, s->infrared);
    qdict_put(d, "light_adc", adc);
    qdict_put_int(d, "light_samples", s->samples);
}

static void hx322x_reset(DeviceState *dev)
{
    HX322xState *s = HX322X(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[CHIP_ID] = 0x75;
    s->reg = 0;
    s->addressed = false;
}

static void hx322x_latch(HX322xState *s)
{
    uint8_t ctrl = s->regs[CHANNEL_CTRL];

    if (!(s->regs[GLOBAL_CTRL0] & BIT(2)) ||
        !(s->regs[GLOBAL_CTRL3] & BIT(4)) || !(ctrl & BIT(2))) {
        return;
    }
    s->samples++;
    stw_le_p(s->regs + 0x02, s->ambient);
    stw_le_p(s->regs + 0x04, s->infrared);
    stw_le_p(s->regs + 0x07, s->ambient);
    stw_le_p(s->regs + 0x09, (ctrl & BIT(3)) ? s->infrared : 0);
    stw_le_p(s->regs + 0x0b, (ctrl & BIT(6)) ? s->infrared : 0);
}

static int hx322x_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        HX322X(dev)->addressed = false;
    }
    return 0;
}

static int hx322x_send(I2CSlave *dev, uint8_t data)
{
    HX322xState *s = HX322X(dev);

    if (!s->addressed) {
        s->addressed = true;
        s->reg = data;
    } else {
        uint8_t reg = s->reg++;

        if (reg >= GLOBAL_CTRL0) {
            if (reg == FRAME_CTRL && (data & 3) == 2 &&
                (s->regs[reg] & 3) != 2) {
                hx322x_latch(s);
            }
            s->regs[reg] = data;
        }
    }
    return 0;
}

static uint8_t hx322x_recv(I2CSlave *dev)
{
    HX322xState *s = HX322X(dev);

    return s->regs[s->reg++];
}

static const VMStateDescription vmstate_hx322x = {
    .name = TYPE_HX322X,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, HX322xState),
        VMSTATE_UINT8_ARRAY(regs, HX322xState, 256),
        VMSTATE_UINT8(reg, HX322xState),
        VMSTATE_BOOL(addressed, HX322xState),
        VMSTATE_UINT16(ambient, HX322xState),
        VMSTATE_UINT16(infrared, HX322xState),
        VMSTATE_UINT64(samples, HX322xState),
        VMSTATE_END_OF_LIST()
    },
};

static void hx322x_init(Object *obj)
{
    HX322xState *s = HX322X(obj);

    s->ambient = 2048;
    s->infrared = 128;
    object_property_add_uint16_ptr(obj, "ambient-counts", &s->ambient,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "infrared-counts", &s->infrared,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void hx322x_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->event = hx322x_event;
    sc->send = hx322x_send;
    sc->recv = hx322x_recv;
    device_class_set_legacy_reset(dc, hx322x_reset);
    dc->vmsd = &vmstate_hx322x;
}

static const TypeInfo hx322x_info = {
    .name = TYPE_HX322X,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HX322xState),
    .instance_init = hx322x_init,
    .class_init = hx322x_class_init,
};

static void hx322x_register_types(void)
{
    type_register_static(&hx322x_info);
}

type_init(hx322x_register_types)
