/*
 * HX322x ambient-light front end (KIWI revision 2).
 *
 * P62 AP I2C1: register 0 is the part revision. The driver enables ALS
 * through GLOBAL_CTRL0 / CTRL3 / 0x66, latches one frame with 0x31 and
 * reads twelve bytes from 0x01. A second driver polls the tagged FIFO at
 * 0xb4/0xb8 (Q63 AP). No interrupt pin is needed for either path. ADC
 * inputs are raw counts, independent of panel brightness. Conversion
 * to lux, compensation and the brightness curve belong to the guest.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/fifo8.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/sensor/bes-input.h"
#include "migration/vmstate.h"

#define TYPE_HX322X "hx322x"
OBJECT_DECLARE_SIMPLE_TYPE(HX322xState, HX322X)

#define CHIP_ID         0x00
#define GLOBAL_CTRL0    0x20
#define GLOBAL_CTRL3    0x23
#define FRAME_CTRL      0x31
#define CHANNEL_CTRL    0x66
#define FIFO_CTRL       0xb0
#define FIFO_COUNT      0xb4
#define FIFO_DATA       0xb8
#define FIFO_DEPTH      256
#define SLOT_US         32

struct HX322xState {
    I2CSlave parent_obj;
    uint8_t chip_id;
    uint8_t regs[256];
    uint8_t reg;
    bool addressed;
    uint16_t ambient;
    uint16_t infrared;
    uint64_t samples;
    Fifo8 fifo;
    int64_t last_us;
    uint8_t next_channel;
};

static bool hx322x_active(HX322xState *s)
{
    return (s->regs[GLOBAL_CTRL0] & BIT(2)) &&
           (s->regs[GLOBAL_CTRL3] & BIT(4)) &&
           (s->regs[CHANNEL_CTRL] & BIT(2));
}

/*
 * Advance on access, including before a change in stimulus. The fast
 * sampling loop waits 32 us per missing slot, then reads eight little-
 * endian words with a channel tag after each. Watermark/IRQ are unused.
 */
static void hx322x_update(HX322xState *s)
{
    int64_t now = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    int64_t slots = (now - s->last_us) / SLOT_US;

    if (!hx322x_active(s) || !(s->regs[FIFO_CTRL] & 1)) {
        s->last_us = now;
        s->next_channel = 1;
        fifo8_reset(&s->fifo);
        return;
    }
    s->last_us += slots * SLOT_US;
    while (slots-- > 0 && fifo8_num_free(&s->fifo) >= 3) {
        uint8_t word[3];
        uint8_t tag = s->next_channel;

        stw_le_p(word, tag == 1 ? s->ambient : s->infrared);
        word[2] = tag;
        fifo8_push_all(&s->fifo, word, sizeof(word));
        if (tag == 1) {
            s->samples++;
        }
        if (tag == 1 && (s->regs[CHANNEL_CTRL] & BIT(3))) {
            s->next_channel = 2;
        } else if (tag != 5 && (s->regs[CHANNEL_CTRL] & BIT(6))) {
            s->next_channel = 5;
        } else {
            s->next_channel = 1;
        }
    }
}

void hx322x_light(Object *obj, uint16_t ambient, uint16_t infrared)
{
    HX322xState *s = HX322X(obj);

    hx322x_update(s);
    s->ambient = ambient;
    s->infrared = infrared;
}

void hx322x_status(Object *obj, QDict *d)
{
    HX322xState *s = HX322X(obj);
    QList *adc = qlist_new();

    hx322x_update(s);
    qlist_append_int(adc, s->ambient);
    qlist_append_int(adc, s->infrared);
    qdict_put(d, "light_adc", adc);
    qdict_put_int(d, "light_samples", s->samples);
}

static void hx322x_reset(DeviceState *dev)
{
    HX322xState *s = HX322X(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[CHIP_ID] = s->chip_id;
    s->reg = 0;
    s->addressed = false;
    hx322x_update(s);
}

static void hx322x_latch(HX322xState *s)
{
    uint8_t ctrl = s->regs[CHANNEL_CTRL];

    if (!hx322x_active(s)) {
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
            hx322x_update(s);
            if (reg == FRAME_CTRL && (data & 3) == 2 &&
                (s->regs[reg] & 3) != 2) {
                hx322x_latch(s);
            }
            s->regs[reg] = data;
            if (reg == GLOBAL_CTRL0 || reg == FIFO_CTRL) {
                hx322x_update(s);
            }
        }
    }
    return 0;
}

static uint8_t hx322x_recv(I2CSlave *dev)
{
    HX322xState *s = HX322X(dev);

    if (s->reg == FIFO_COUNT) {
        hx322x_update(s);
        stw_le_p(s->regs + FIFO_COUNT, fifo8_num_used(&s->fifo) / 3);
    } else if (s->reg == FIFO_DATA) {
        return fifo8_is_empty(&s->fifo) ? 0 : fifo8_pop(&s->fifo);
    }
    return s->regs[s->reg++];
}

static const VMStateDescription vmstate_hx322x = {
    .name = TYPE_HX322X,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, HX322xState),
        VMSTATE_UINT8_ARRAY(regs, HX322xState, 256),
        VMSTATE_UINT8(reg, HX322xState),
        VMSTATE_BOOL(addressed, HX322xState),
        VMSTATE_UINT16(ambient, HX322xState),
        VMSTATE_UINT16(infrared, HX322xState),
        VMSTATE_UINT64(samples, HX322xState),
        VMSTATE_FIFO8(fifo, HX322xState),
        VMSTATE_INT64(last_us, HX322xState),
        VMSTATE_UINT8(next_channel, HX322xState),
        VMSTATE_END_OF_LIST()
    },
};

static void hx322x_init(Object *obj)
{
    HX322xState *s = HX322X(obj);

    fifo8_create(&s->fifo, FIFO_DEPTH * 3);
    s->ambient = 2048;
    s->infrared = 128;
    object_property_add_uint16_ptr(obj, "ambient-counts", &s->ambient,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint16_ptr(obj, "infrared-counts", &s->infrared,
                                   OBJ_PROP_FLAG_READWRITE);
}

static void hx322x_finalize(Object *obj)
{
    fifo8_destroy(&HX322X(obj)->fifo);
}

static const Property hx322x_properties[] = {
    DEFINE_PROP_UINT8("chip-id", HX322xState, chip_id, 0x75),
};

static void hx322x_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, hx322x_properties);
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
    .instance_finalize = hx322x_finalize,
    .class_init = hx322x_class_init,
};

static void hx322x_register_types(void)
{
    type_register_static(&hx322x_info);
}

type_init(hx322x_register_types)
