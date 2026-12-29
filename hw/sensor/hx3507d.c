/*
 * HX3507D optical crown sensor. The sensor hub uses three GPIOs to
 * exchange 16-bit, MSB-first packets. A read turns SDIO around after
 * the first byte. Pin assignment and register reads follow the P62
 * sensor firmware (ID at 0x00, motion at 0x02, X/Y at 0x06..0x09).
 * Model rotation about a fixed axis, no optical image or surface noise.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/sensor/hx3507d.h"
#include "migration/vmstate.h"
#include "system/reset.h"
#include "trace.h"

#define DEVICE_ID   0x00
#define REVISION    0x01
#define MOTION      0x02
#define SCAN        0x03
#define DELTA_X_L   0x06
#define DELTA_Y_L   0x07
#define DELTA_X_H   0x08
#define DELTA_Y_H   0x09
#define POWER       0x6c

OBJECT_DECLARE_SIMPLE_TYPE(HX3507DState, HX3507D)

struct HX3507DState {
    DeviceState parent_obj;
    qemu_irq irq;
    qemu_irq sdo;
    uint8_t revision;
    uint8_t regs[128];
    bool cs;
    bool clock;
    bool sdi;
    uint8_t bits;
    uint8_t command;
    uint8_t payload;
    int16_t motion;
    int16_t latched;
};

static void hx3507d_reset(DeviceState *dev)
{
    HX3507DState *s = HX3507D(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[DEVICE_ID] = 0x35;
    s->cs = s->clock = s->sdi = false;
    s->bits = s->command = s->payload = 0;
    s->motion = s->latched = 0;
    qemu_irq_lower(s->irq);
    qemu_irq_lower(s->sdo);
}

static void hx3507d_wheel(void *opaque, int direction, int level)
{
    HX3507DState *s = HX3507D(opaque);
    /* A mouse wheel detent is a relative input, in optical counts. */
    int dy = direction ? 16 : -16;

    if (!level || !(s->regs[SCAN] & 1) || (s->regs[POWER] & 0x20)) {
        return;
    }
    s->motion = CLAMP(s->motion + dy, INT16_MIN, INT16_MAX);
    trace_hx3507d_motion(dy, s->motion);
    qemu_set_irq(s->irq, s->motion != 0);
}

static uint8_t hx3507d_read(HX3507DState *s, uint8_t reg)
{
    switch (reg) {
    case REVISION:
        return s->revision;
    case MOTION:
        s->latched = s->motion;
        s->motion = 0;
        qemu_irq_lower(s->irq);
        return s->latched ? 0x80 : 0;
    case DELTA_X_L:
    case DELTA_X_H:
        return 0;
    case DELTA_Y_L:
        return s->latched;
    case DELTA_Y_H:
        return (uint16_t)s->latched >> 8;
    default:
        return s->regs[reg];
    }
}

static void hx3507d_write(HX3507DState *s, uint8_t reg, uint8_t value)
{
    if (reg > MOTION) {
        s->regs[reg] = value;
    }
    if ((reg == POWER && (value & 0x20)) || (reg == SCAN && !(value & 1))) {
        s->motion = s->latched = 0;
        qemu_irq_lower(s->irq);
    }
    trace_hx3507d_write(reg, value);
}

static void hx3507d_cs(void *opaque, int pin, int level)
{
    HX3507DState *s = HX3507D(opaque);

    s->cs = level;
    s->bits = s->command = s->payload = 0;
    qemu_irq_lower(s->sdo);
}

static void hx3507d_sdi(void *opaque, int pin, int level)
{
    HX3507DState *s = HX3507D(opaque);

    s->sdi = level;
}

static void hx3507d_clock(void *opaque, int pin, int level)
{
    HX3507DState *s = HX3507D(opaque);
    bool rising = level && !s->clock;

    s->clock = level;
    if (!rising || s->cs || s->bits >= 16) {
        return;
    }
    s->bits++;
    if (s->bits <= 8) {
        s->command = (s->command << 1) | s->sdi;
    } else if (s->command & 0x80) {
        s->payload = (s->payload << 1) | s->sdi;
        if (s->bits == 16) {
            hx3507d_write(s, s->command & 0x7f, s->payload);
        }
    } else {
        if (s->bits == 9) {
            s->payload = hx3507d_read(s, s->command);
            trace_hx3507d_read(s->command, s->payload);
        }
        qemu_set_irq(s->sdo, (s->payload >> (16 - s->bits)) & 1);
    }
}

static void hx3507d_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    HX3507DState *s = HX3507D(obj);

    qdev_init_gpio_in_named(dev, hx3507d_cs, "cs", 1);
    qdev_init_gpio_in_named(dev, hx3507d_clock, "clk", 1);
    qdev_init_gpio_in_named(dev, hx3507d_sdi, "sdi", 1);
    qdev_init_gpio_in_named(dev, hx3507d_wheel, "wheel", 2);
    qdev_init_gpio_out_named(dev, &s->sdo, "sdo", 1);
    qdev_init_gpio_out_named(dev, &s->irq, "int", 1);
}

/* A GPIO-only device is outside the reset tree of the system bus. */
static void hx3507d_realize(DeviceState *dev, Error **errp)
{
    qemu_register_resettable(OBJECT(dev));
}

static void hx3507d_unrealize(DeviceState *dev)
{
    qemu_unregister_resettable(OBJECT(dev));
}

static const VMStateDescription vmstate_hx3507d = {
    .name = TYPE_HX3507D,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, HX3507DState, 128),
        VMSTATE_BOOL(cs, HX3507DState),
        VMSTATE_BOOL(clock, HX3507DState),
        VMSTATE_BOOL(sdi, HX3507DState),
        VMSTATE_UINT8(bits, HX3507DState),
        VMSTATE_UINT8(command, HX3507DState),
        VMSTATE_UINT8(payload, HX3507DState),
        VMSTATE_INT16(motion, HX3507DState),
        VMSTATE_INT16(latched, HX3507DState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property hx3507d_properties[] = {
    DEFINE_PROP_UINT8("revision", HX3507DState, revision, 0),
};

static void hx3507d_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, hx3507d_properties);
    dc->realize = hx3507d_realize;
    dc->unrealize = hx3507d_unrealize;
    dc->vmsd = &vmstate_hx3507d;
    device_class_set_legacy_reset(dc, hx3507d_reset);
}

static const TypeInfo hx3507d_info = {
    .name = TYPE_HX3507D,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(HX3507DState),
    .instance_init = hx3507d_init,
    .class_init = hx3507d_class_init,
};

static void hx3507d_register_types(void)
{
    type_register_static(&hx3507d_info);
}

type_init(hx3507d_register_types)
