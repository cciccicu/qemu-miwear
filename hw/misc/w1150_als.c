/*
 * W1150 ambient light front end, STK3A8x register family.
 *
 * n67 and o65 use single conversions (FLAG, DATA1_F..DATA2_IR).
 * p65 enables short integrations and drains the FIFO (0x64/0x66).
 * Inputs are two post-gain ADC counts. The guest handles calibration,
 * display compensation, filtering and the conversion to lux.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/bes-input.h"
#include "migration/vmstate.h"

#define TYPE_W1150_ALS "w1150.als"
OBJECT_DECLARE_SIMPLE_TYPE(W1150State, W1150_ALS)

enum {
    STATE = 0x00,
    ALS_CTRL = 0x02,
    FLAG = 0x10,
    DATA = 0x13,
    ID = 0x3e,
    FIFO_CTRL = 0x60,
    WATERMARK = 0x61,
    FIFO_COUNT = 0x64,
    FIFO_OUT = 0x66,
    FIFO_FLAG = 0x67,
    FIFO_CLEAR = 0x68,
    SW_RESET = 0x80,
    ALS_ON = BIT(1),
    ALS_READY = BIT(7),
    FIFO_ON = BIT(5),
    FIFO_STREAM = BIT(4),
    FIFO_CAPACITY = 512, /* 256 single-channel frames, 9-bit count */
};

struct W1150State {
    I2CSlave parent_obj;
    uint8_t regs[256];
    uint8_t reg;
    bool addressed;
    Fifo8 fifo;
    uint16_t adc[2];
    uint64_t samples;
    int64_t last_us;
};

static unsigned w1150_width(W1150State *s)
{
    return s->regs[FIFO_CTRL] & 2 ? 4 : 2;
}

static int64_t w1150_interval(W1150State *s)
{
    unsigned it = s->regs[ALS_CTRL] & 15;

    if (s->regs[FIFO_CTRL] & FIFO_ON) {
        return 96 * (it + 2);
    }
    /* Nominal integration time, excluding the inter-sample wait. */
    return 3125 << MIN(it, 6);
}

/*
 * The short-integration FIFO carries a 12-bit mantissa and a gain
 * code. Codes 15..11 represent shifts of 0..4 (p65gl 3.200.085,
 * w11xx at 0x0c4dac34). Use the smallest shift fitting each count.
 * The direct data registers carry uncompressed 16-bit values.
 */
static uint16_t w1150_encode(uint16_t adc)
{
    unsigned gain = 15;

    while (adc >= 4096) {
        adc >>= 1;
        gain--;
    }
    return (gain << 12) | adc;
}

/* Materialize the conversions since the last input or bus transaction.
 * Work is bounded by one FIFO, including after a long time with no reads.
 */
static void w1150_update(W1150State *s)
{
    uint8_t *reg = s->regs;
    int64_t now = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    int64_t dt = w1150_interval(s);
    int64_t n = (now - s->last_us) / dt;
    unsigned width = w1150_width(s);

    if (!(reg[STATE] & ALS_ON)) {
        s->last_us = now;
        return;
    }
    if (n <= 0) {
        return;
    }
    s->last_us += n * dt;
    s->samples += n;
    stw_be_p(&reg[DATA], s->adc[0]);
    stw_be_p(&reg[DATA + 2], s->adc[1]);
    reg[FLAG] |= ALS_READY;
    if (reg[FIFO_CTRL] & FIFO_ON) {
        unsigned offset = (reg[FIFO_CTRL] & 3) == 1 ? 2 : 0;
        uint8_t frame[4];

        stw_be_p(frame, w1150_encode(s->adc[0]));
        stw_be_p(frame + 2, w1150_encode(s->adc[1]));
        n = MIN(n, FIFO_CAPACITY / width);
        while (n-- > 0) {
            if (fifo8_num_free(&s->fifo) < width) {
                if (!(reg[FIFO_CTRL] & FIFO_STREAM)) {
                    break;
                }
                fifo8_drop(&s->fifo, width);
            }
            fifo8_push_all(&s->fifo, frame + offset, width);
        }
    }
}

void w1150_light(Object *obj, int32_t ambient, int32_t infrared)
{
    W1150State *s = W1150_ALS(obj);

    w1150_update(s);
    s->adc[0] = ambient;
    s->adc[1] = infrared;
}

void w1150_status(Object *obj, QDict *d)
{
    W1150State *s = W1150_ALS(obj);

    w1150_update(s);
    bes_light_status(d, s->adc[0], s->adc[1], s->samples);
}

static void w1150_reset(DeviceState *dev)
{
    W1150State *s = W1150_ALS(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[ID] = 0xe5;
    s->last_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    s->reg = 0;
    s->addressed = false;
    fifo8_reset(&s->fifo);
}

static int w1150_event(I2CSlave *dev, enum i2c_event event)
{
    W1150State *s = W1150_ALS(dev);

    if (event == I2C_START_SEND) {
        s->addressed = false;
    } else if (event == I2C_START_RECV) {
        unsigned count, limit;

        w1150_update(s);
        count = fifo8_num_used(&s->fifo) / w1150_width(s);
        limit = lduw_be_p(s->regs + WATERMARK) & 0x3ff;
        stw_be_p(s->regs + FIFO_COUNT, count);
        s->regs[FIFO_FLAG] = (limit && count >= limit) ? BIT(2) : 0;
    }
    return 0;
}

static uint8_t w1150_recv(I2CSlave *dev)
{
    W1150State *s = W1150_ALS(dev);

    if (s->reg == FIFO_OUT) {
        return fifo8_is_empty(&s->fifo) ? 0 : fifo8_pop(&s->fifo);
    }
    if (s->reg == DATA) {
        s->regs[FLAG] &= ~ALS_READY;
    }
    return s->regs[s->reg++];
}

static int w1150_send(I2CSlave *dev, uint8_t data)
{
    W1150State *s = W1150_ALS(dev);
    uint8_t reg;

    if (!s->addressed) {
        s->reg = data;
        s->addressed = true;
        return 0;
    }
    reg = s->reg++;
    switch (reg) {
    case SW_RESET:
        if (data == 0x65) {
            w1150_reset(DEVICE(dev));
        }
        break;
    case ID:
    case FLAG:
    case DATA ... DATA + 3:
    case FIFO_COUNT ... FIFO_FLAG:
        break;
    case FIFO_CLEAR:
        if (data & 1) {
            /* Discard conversions due before the clear, preserving phase. */
            w1150_update(s);
            fifo8_reset(&s->fifo);
        }
        break;
    case STATE:
    case ALS_CTRL:
    case FIFO_CTRL:
        w1150_update(s);
        if (reg == FIFO_CTRL && s->regs[reg] != data) {
            fifo8_reset(&s->fifo);
        }
        if (reg == STATE && !(data & ALS_ON)) {
            s->regs[FLAG] &= ~ALS_READY;
        }
        s->last_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
        s->regs[reg] = data;
        break;
    default:
        s->regs[reg] = data;
    }
    return 0;
}

static void w1150_init(Object *obj)
{
    W1150State *s = W1150_ALS(obj);

    s->adc[0] = 2048;
    fifo8_create(&s->fifo, FIFO_CAPACITY);
}

static void w1150_finalize(Object *obj)
{
    fifo8_destroy(&W1150_ALS(obj)->fifo);
}

static const VMStateDescription vmstate_w1150 = {
    .name = TYPE_W1150_ALS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, W1150State),
        VMSTATE_UINT8_ARRAY(regs, W1150State, 256),
        VMSTATE_UINT8(reg, W1150State),
        VMSTATE_BOOL(addressed, W1150State),
        VMSTATE_FIFO8(fifo, W1150State),
        VMSTATE_UINT16_ARRAY(adc, W1150State, 2),
        VMSTATE_UINT64(samples, W1150State),
        VMSTATE_INT64(last_us, W1150State),
        VMSTATE_END_OF_LIST()
    },
};

static void w1150_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->event = w1150_event;
    sc->send = w1150_send;
    sc->recv = w1150_recv;
    device_class_set_legacy_reset(dc, w1150_reset);
    dc->vmsd = &vmstate_w1150;
}

static const TypeInfo w1150_types[] = {
    {
        .name = TYPE_W1150_ALS,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(W1150State),
        .instance_init = w1150_init,
        .instance_finalize = w1150_finalize,
        .class_init = w1150_class_init,
    },
};

DEFINE_TYPES(w1150_types)
