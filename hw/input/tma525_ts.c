/*
 * Cypress TMA525, PIP1 over HID-I2C. See drivers/input/touchscreen/
 * cyttsp5.c in Linux for report and system information layouts.
 *
 * N62 tma525 reads the length, then reissues a read for the entire
 * report (AP+0x479b34). INT stays low until the second transfer.
 * The contact record carries the event type (AP+0x49124e..0x4912ae).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/input/tma525_ts.h"
#include "ui/input.h"
#include "trace.h"

enum {
    TMA_CONTACT = 1,
    TMA_APP_IN = 0x1f,
    TMA_APP_OUT = 0x2f,
    TMA_POWER = 0xf0,
    TMA_HID = 0xf7,
    TMA_DOWN = 1,
    TMA_MOVE = 2,
    TMA_UP = 3,
};

typedef struct TmaReport {
    uint8_t data[64];
    unsigned size;
} TmaReport;

struct Tma525State {
    I2CSlave parent_obj;
    qemu_irq irq;
    QemuInputHandlerState *input;
    uint32_t width, height;
    uint8_t cmd[64];
    unsigned sent, pos;
    TmaReport reports[16];
    unsigned head, count;
    int x, y;
    bool pressed, reported;
    bool asleep, suspended;
};

static bool tma_queue(Tma525State *s, TmaReport *r)
{
    uint8_t *p = r->data;
    unsigned n = ARRAY_SIZE(s->reports);
    unsigned end = (s->head + s->count) % n;
    unsigned prev = (end + n - 1) % n;
    unsigned event = p[8] >> 5;

    stw_le_p(p, r->size);
    /*
     * Coalesce trailing moves, preferring a release to a move on overflow.
     * Never replace the report currently exposed on the bus.
     */
    if (s->count > 1 && p[2] == TMA_CONTACT &&
        (event == TMA_MOVE || (s->count == n && event == TMA_UP)) &&
        s->reports[prev].data[2] == TMA_CONTACT &&
        (s->reports[prev].data[8] >> 5) == TMA_MOVE) {
        s->reports[prev] = *r;
    } else if (s->count == n) {
        qemu_log_mask(LOG_GUEST_ERROR, "tma525: report queue overrun\n");
        return false;
    } else {
        s->reports[end] = *r;
        s->count++;
        qemu_irq_lower(s->irq);
    }
    return true;
}

static void tma_command(Tma525State *s)
{
    const uint8_t *b = s->cmd;
    TmaReport r = { 0 };
    uint8_t *p = r.data;
    uint16_t reg = lduw_le_p(b);

    trace_tma525_command(reg, s->sent > 6 ? b[6] : 0, s->sent);
    if (reg == 1 && s->sent == 2) {
        r.size = 30;
        p[2] = TMA_HID;
        stw_le_p(p + 4, 0x0100);
        stw_le_p(p + 8, 2);
        stw_le_p(p + 10, 3);
        stw_le_p(p + 12, sizeof(r.data));
        stw_le_p(p + 14, 4);
        stw_le_p(p + 16, sizeof(s->cmd));
        stw_le_p(p + 18, 5);
        stw_le_p(p + 20, 6);
        stw_le_p(p + 22, 0x04b4);
    } else if (reg == 5 && s->sent == 4 && b[3] == 8) {
        s->asleep = (b[2] & 3) != 0;
        s->reported = false;
        r.size = 5;
        p[2] = TMA_POWER;
        p[3] = b[2] & 3;
        p[4] = 8;
    } else if (reg == 4 && s->sent >= 7 && b[4] == TMA_APP_OUT &&
               lduw_le_p(b + 2) == s->sent - 2) {
        r.size = 6;
        p[2] = TMA_APP_IN;
        p[4] = b[6] & 0x7f;
        switch (p[4]) {
        case 2: /* GET_SYSINFO: N62 vendor/touch/tma525_fw.bin header */
            r.size = 51;
            p[5] = 1;
            p[9] = 1;
            p[10] = 10;
            stl_le_p(p + 11, 0x000ff2d7);
            stw_le_p(p + 15, 9);
            p[33] = p[34] = 16;
            stw_le_p(p + 35, 3620);
            stw_le_p(p + 37, 3620);
            stw_le_p(p + 39, s->width);
            stw_le_p(p + 41, s->height);
            stw_le_p(p + 43, 255);
            p[50] = 1;
            break;
        case 3: /* SUSPEND_SCANNING */
        case 4: /* RESUME_SCANNING */
            s->suspended = p[4] == 3;
            break;
        case 0x20: /* VERIFY_CONFIG_BLOCK_CRC, read-only touch config */
            r.size = 10;
            if (!s->suspended || s->sent != 8 || b[7] != 0) {
                p[5] = 1;
            }
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "tma525: app command 0x%02x\n", b[6]);
            p[5] = 1;
            break;
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "tma525: register 0x%x, %u bytes\n",
                      reg, s->sent);
        return;
    }
    tma_queue(s, &r);
}

static int tma_event(I2CSlave *i2c, enum i2c_event event)
{
    Tma525State *s = TMA525_TS(i2c);

    if (event == I2C_START_SEND) {
        s->sent = s->pos = 0;
    } else if (event == I2C_FINISH || event == I2C_START_RECV) {
        if (s->sent >= 2) {
            tma_command(s);
        }
        if (s->count && s->pos >= s->reports[s->head].size) {
            s->head = (s->head + 1) % ARRAY_SIZE(s->reports);
            s->count--;
            qemu_irq_raise(s->irq);
            if (s->count) {
                qemu_irq_lower(s->irq);
            }
        }
        s->sent = s->pos = 0;
    }
    return 0;
}

static int tma_send(I2CSlave *i2c, uint8_t byte)
{
    Tma525State *s = TMA525_TS(i2c);

    if (s->sent >= sizeof(s->cmd)) {
        return -1;
    }
    s->cmd[s->sent++] = byte;
    return 0;
}

static uint8_t tma_recv(I2CSlave *i2c)
{
    Tma525State *s = TMA525_TS(i2c);
    TmaReport *r = &s->reports[s->head];

    if (s->count && s->pos < r->size) {
        return r->data[s->pos++];
    }
    return 0;
}

static void tma_input(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    Tma525State *s = TMA525_TS(dev);

    if (evt->type == INPUT_EVENT_KIND_ABS) {
        int64_t v = evt->abs.value - INPUT_EVENT_ABS_MIN;
        int64_t range = INPUT_EVENT_ABS_MAX - INPUT_EVENT_ABS_MIN + 1;

        if (evt->abs.axis == INPUT_AXIS_X) {
            s->x = v * s->width / range;
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->y = v * s->height / range;
        }
    } else if (evt->type == INPUT_EVENT_KIND_BTN &&
               evt->btn.button == INPUT_BUTTON_LEFT) {
        s->pressed = evt->btn.down;
    }
}

static void tma_sync(DeviceState *dev)
{
    Tma525State *s = TMA525_TS(dev);
    TmaReport r = { .size = 17 };
    uint8_t *p = r.data;

    if (s->suspended || s->asleep || (!s->pressed && !s->reported)) {
        return;
    }
    p[2] = TMA_CONTACT;
    stw_le_p(p + 3, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) / 100);
    p[5] = 1;
    /* Event bits 6:5, contact ID 4:0, N62 AP+0x491260. */
    p[8] = (!s->pressed ? TMA_UP : s->reported ? TMA_MOVE : TMA_DOWN) << 5;
    stw_le_p(p + 9, s->x);
    stw_le_p(p + 11, s->y);
    p[13] = s->pressed ? 80 : 0;
    p[14] = p[15] = 6;
    if (tma_queue(s, &r)) {
        s->reported = s->pressed;
        trace_tma525_touch(p[8] >> 5, s->x, s->y);
    }
}

static const QemuInputHandler tma_handler = {
    .name = "Cypress TMA525",
    .mask = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = tma_input,
    .sync = tma_sync,
};

static void tma_reset(DeviceState *dev)
{
    Tma525State *s = TMA525_TS(dev);

    s->sent = s->pos = s->head = s->count = 0;
    s->pressed = s->reported = s->asleep = s->suspended = false;
    qemu_irq_raise(s->irq);
}

static void tma_reset_line(void *opaque, int pin, int level)
{
    if (!level) {
        tma_reset(DEVICE(opaque));
    }
}

static void tma_init(Object *obj)
{
    Tma525State *s = TMA525_TS(obj);

    qdev_init_gpio_in_named(DEVICE(obj), tma_reset_line, "reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
}

static void tma_realize(DeviceState *dev, Error **errp)
{
    Tma525State *s = TMA525_TS(dev);

    s->input = qemu_input_handler_register(dev, &tma_handler);
    qemu_input_handler_activate(s->input);
}

static void tma_unrealize(DeviceState *dev)
{
    qemu_input_handler_unregister(TMA525_TS(dev)->input);
}

static const Property tma_props[] = {
    DEFINE_PROP_UINT32("width", Tma525State, width, 466),
    DEFINE_PROP_UINT32("height", Tma525State, height, 466),
};

static void tma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    dc->realize = tma_realize;
    dc->unrealize = tma_unrealize;
    device_class_set_legacy_reset(dc, tma_reset);
    device_class_set_props(dc, tma_props);
    k->event = tma_event;
    k->send = tma_send;
    k->recv = tma_recv;
}

static const TypeInfo tma_info = {
    .name = TYPE_TMA525_TS,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Tma525State),
    .instance_init = tma_init,
    .class_init = tma_class_init,
};

static void tma_register_types(void)
{
    type_register_static(&tma_info);
}

type_init(tma_register_types)
