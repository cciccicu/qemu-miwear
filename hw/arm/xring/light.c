/*
 * XRING T1 ambient light sensors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "t1.h"

#define TYPE_XR_LIGHT "xring-light"
OBJECT_DECLARE_SIMPLE_TYPE(XRingLight, XR_LIGHT)

struct XRingLight {
    I2CSlave parent;
    bool pointer, stk;
    uint8_t reg[256], addr;
    uint16_t input[2];
    uint8_t fifo[128][4];
    unsigned head, used, byte;
    int64_t last_ms;
    uint64_t samples, drained;
};

static void light_reset(XRingLight *l)
{
    l->head = l->used = l->byte = 0;
    l->last_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    memset(l->reg, 0, sizeof(l->reg));
    if (l->stk) {
        l->reg[0x3e] = 0x82;
    } else {
        l->reg[0] = 0x73;
    }
}

/*
 * STK31850 FIFO holds two big-endian channels per frame. The AP polls the
 * count. Accumulate elapsed conversions lazily instead of waking idle CPUs
 * for each ADC period. The nominal 2 ms interval is approximate.
 */
static void stk_update(XRingLight *l)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    int64_t elapsed = (now - l->last_ms) / 2;
    unsigned n;

    if (!(l->reg[0] & BIT(1)) || elapsed <= 0) {
        return;
    }
    l->last_ms += 2 * elapsed;
    n = MIN((uint64_t)elapsed, ARRAY_SIZE(l->fifo) - l->used);
    for (unsigned i = 0; i < n; i++) {
        unsigned pos = (l->head + l->used++) % ARRAY_SIZE(l->fifo);

        stw_be_p(l->fifo[pos], l->input[0]);
        stw_be_p(l->fifo[pos] + 2, l->input[1]);
    }
    l->samples += n;
}

static uint8_t stk_pop(XRingLight *l)
{
    uint8_t val;

    if (!l->used) {
        return 0;
    }
    val = l->fifo[l->head][l->byte++];
    if (l->byte == 4) {
        l->head = (l->head + 1) % ARRAY_SIZE(l->fifo);
        l->byte = 0;
        l->used--;
        l->drained++;
    }
    return val;
}

/*
 * The REDMI driver takes a snapshot with bit 1 before its 12-byte read.
 * Only two incident channels are independently modelled. The remaining
 * integration phases use the same illumination and a zero dark level.
 */
static void hx_latch(XRingLight *l)
{
    stw_le_p(l->reg + 2, l->input[0]);
    stw_le_p(l->reg + 4, l->input[1]);
    stw_le_p(l->reg + 7, l->input[0]);
    stw_le_p(l->reg + 9, l->input[1]);
    stw_le_p(l->reg + 11, 0);
    l->samples++;
}

static int light_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        XR_LIGHT(dev)->pointer = true;
    }
    return 0;
}

static int light_write(I2CSlave *dev, uint8_t byte)
{
    XRingLight *l = XR_LIGHT(dev);
    uint8_t addr;

    if (l->pointer) {
        l->pointer = false;
        l->addr = byte;
        return 0;
    }
    addr = l->addr++;
    qemu_log_mask(LOG_UNIMP, "xring-als W %02x %02x\n", addr, byte);
    if (l->stk && addr == 0x80) {
        light_reset(l);
    } else if (addr != (l->stk ? 0x3e : 0)) {
        if (l->stk && addr == 0 && ((byte ^ l->reg[0]) & BIT(1))) {
            l->last_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
            l->head = l->used = l->byte = 0;
        }
        if (!l->stk && addr == 0x31 && (byte & BIT(1))) {
            hx_latch(l);
        }
        l->reg[addr] = byte;
    }
    return 0;
}

static uint8_t light_read(I2CSlave *dev)
{
    XRingLight *l = XR_LIGHT(dev);
    uint8_t addr = l->addr;
    uint8_t data;

    if (l->stk && addr == 0x66) {
        return stk_pop(l);
    }
    if (l->stk && addr == 0x64) {
        stk_update(l);
        stw_be_p(l->reg + 0x64, l->used);
    }
    if (!l->stk && addr == 0x0c && (l->reg[0x31] & BIT(1))) {
        l->drained++;
    }
    data = l->reg[l->addr++];
    qemu_log_mask(LOG_UNIMP, "xring-als R %02x %02x\n", addr, data);
    return data;
}

static void light_power_on(Object *obj, ResetType type)
{
    XRingLight *l = XR_LIGHT(obj);

    l->input[0] = 512;
    l->input[1] = 128;
    l->samples = l->drained = 0;
    l->addr = 0;
    l->pointer = false;
    light_reset(l);
}

static void light_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = light_power_on;
    sc->recv = light_read;
    sc->send = light_write;
    sc->event = light_event;
}

static const TypeInfo light_types[] = {
    {
        .name = TYPE_XR_LIGHT,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(XRingLight),
        .class_init = light_class_init,
    },
};
DEFINE_TYPES(light_types)

static void light_set_input(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    XRingLight *l = XRING_MACHINE(obj)->light;
    g_autoptr(uint16List) channels = NULL;

    if (!visit_type_uint16List(v, name, &channels, errp)) {
        return;
    }
    if (!channels || !channels->next || channels->next->next) {
        error_setg(errp, "light-adc expects two unsigned 16-bit channels");
        return;
    }
    if (l->stk) {
        stk_update(l);
    }
    l->input[0] = channels->value;
    l->input[1] = channels->next->value;
}

void xring_light_status(XRingState *s, QDict *d)
{
    QList *adc = qlist_new();

    qlist_append_int(adc, s->light->input[0]);
    qlist_append_int(adc, s->light->input[1]);
    qdict_put(d, "light_adc", adc);
    qdict_put_int(d, "light_samples", s->light->samples);
    qdict_put_int(d, "light_records", s->light->drained);
}

void xring_light_init(XRingState *s, I2CBus *bus)
{
    bool stk = s->board->stk31850;
    I2CSlave *dev = i2c_slave_new(TYPE_XR_LIGHT, stk ? 0x45 : 0x2b);
    XRingLight *l = XR_LIGHT(dev);

    object_property_add(OBJECT(s), "light-adc", "uint16List", NULL,
                        light_set_input, NULL, NULL);
    l->stk = stk;
    s->light = l;
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
