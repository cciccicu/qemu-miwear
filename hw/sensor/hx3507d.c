/*
 * HX3507D optical crown sensor. The sensor hub uses three GPIOs to
 * exchange 16-bit, MSB-first packets. A read turns SDIO around after
 * the first byte. Pin assignment and register reads follow the P62
 * sensor firmware (ID at 0x00, motion at 0x02, X/Y at 0x06..0x09).
 * The HX3510M uses an I2C register pointer on Q63, with the same
 * motion latch and X/Y data layout (BTH 0x0c088332, 4.101.020).
 * Model rotation about a fixed axis, no optical image or surface noise.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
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

typedef struct HX35xx {
    qemu_irq irq;
    uint8_t revision;
    uint8_t regs[128];
    int16_t motion;
    int16_t latched;
} HX35xx;

struct HX3507DState {
    DeviceState parent_obj;
    HX35xx core;
    qemu_irq sdo;
    bool cs;
    bool clock;
    bool sdi;
    uint8_t bits;
    uint8_t command;
    uint8_t payload;
};

static void hx35xx_reset(HX35xx *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[DEVICE_ID] = 0x35;
    s->motion = s->latched = 0;
    qemu_irq_lower(s->irq);
}

static void hx3507d_reset(DeviceState *dev)
{
    HX3507DState *s = HX3507D(dev);

    hx35xx_reset(&s->core);
    s->cs = s->clock = s->sdi = false;
    s->bits = s->command = s->payload = 0;
    qemu_irq_lower(s->sdo);
}

static void hx35xx_wheel(void *opaque, int direction, int level)
{
    HX35xx *s = opaque;
    /* A mouse wheel detent is a relative input, in optical counts. */
    int dy = direction ? 16 : -16;

    if (!level || !(s->regs[SCAN] & 1) || (s->regs[POWER] & 0x20)) {
        return;
    }
    s->motion = CLAMP(s->motion + dy, INT16_MIN, INT16_MAX);
    trace_hx3507d_motion(dy, s->motion);
    qemu_set_irq(s->irq, s->motion != 0);
}

static uint8_t hx35xx_read(HX35xx *s, uint8_t reg)
{
    if (reg >= sizeof(s->regs)) {
        return 0;
    }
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

static void hx35xx_write(HX35xx *s, uint8_t reg, uint8_t value)
{
    if (reg > MOTION && reg < sizeof(s->regs)) {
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
            hx35xx_write(&s->core, s->command & 0x7f, s->payload);
        }
    } else {
        if (s->bits == 9) {
            s->payload = hx35xx_read(&s->core, s->command);
            trace_hx3507d_read(s->command, s->payload);
        }
        qemu_set_irq(s->sdo, (s->payload >> (16 - s->bits)) & 1);
    }
}

static void hx35xx_init(DeviceState *dev, HX35xx *s)
{
    qdev_init_gpio_in_named_with_opaque(dev, hx35xx_wheel, s, "wheel", 2);
    qdev_init_gpio_out_named(dev, &s->irq, "int", 1);
}

static void hx3507d_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    HX3507DState *s = HX3507D(obj);

    qdev_init_gpio_in_named(dev, hx3507d_cs, "cs", 1);
    qdev_init_gpio_in_named(dev, hx3507d_clock, "clk", 1);
    qdev_init_gpio_in_named(dev, hx3507d_sdi, "sdi", 1);
    hx35xx_init(dev, &s->core);
    qdev_init_gpio_out_named(dev, &s->sdo, "sdo", 1);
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
        VMSTATE_UINT8_ARRAY(core.regs, HX3507DState, 128),
        VMSTATE_BOOL(cs, HX3507DState),
        VMSTATE_BOOL(clock, HX3507DState),
        VMSTATE_BOOL(sdi, HX3507DState),
        VMSTATE_UINT8(bits, HX3507DState),
        VMSTATE_UINT8(command, HX3507DState),
        VMSTATE_UINT8(payload, HX3507DState),
        VMSTATE_INT16(core.motion, HX3507DState),
        VMSTATE_INT16(core.latched, HX3507DState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property hx3507d_properties[] = {
    DEFINE_PROP_UINT8("revision", HX3507DState, core.revision, 0),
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

OBJECT_DECLARE_SIMPLE_TYPE(HX3510MState, HX3510M)

struct HX3510MState {
    I2CSlave parent_obj;
    HX35xx core;
    uint8_t addr;
    bool pointer;
};

static void hx3510m_reset(DeviceState *dev)
{
    HX3510MState *s = HX3510M(dev);

    hx35xx_reset(&s->core);
    s->addr = 0;
    s->pointer = false;
}

static int hx3510m_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        HX3510M(dev)->pointer = true;
    }
    return 0;
}

static int hx3510m_send(I2CSlave *dev, uint8_t value)
{
    HX3510MState *s = HX3510M(dev);

    if (s->pointer) {
        s->addr = value;
        s->pointer = false;
    } else {
        hx35xx_write(&s->core, s->addr++, value);
    }
    return 0;
}

static uint8_t hx3510m_recv(I2CSlave *dev)
{
    HX3510MState *s = HX3510M(dev);
    uint8_t reg = s->addr++;
    uint8_t value = hx35xx_read(&s->core, reg);

    trace_hx3507d_read(reg, value);
    return value;
}

static void hx3510m_init(Object *obj)
{
    HX3510MState *s = HX3510M(obj);

    hx35xx_init(DEVICE(obj), &s->core);
    s->core.revision = 0x22;
}

static void hx3510m_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    sc->recv = hx3510m_recv;
    sc->send = hx3510m_send;
    sc->event = hx3510m_event;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), hx3510m_reset);
}

static const TypeInfo hx3510m_info = {
    .name = TYPE_HX3510M,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HX3510MState),
    .instance_init = hx3510m_init,
    .class_init = hx3510m_class_init,
};

/* The AP hardware SPI port supplies whole bytes under GPIO chip select. */
OBJECT_DECLARE_SIMPLE_TYPE(HX3507DSpi, HX3507D_SPI)

struct HX3507DSpi {
    SSIPeripheral parent_obj;
    HX35xx core;
    bool address;
    uint8_t command;
};

static void hx_spi_reset(DeviceState *dev)
{
    HX3507DSpi *s = HX3507D_SPI(dev);

    hx35xx_reset(&s->core);
    s->address = true;
}

static int hx_spi_select(SSIPeripheral *dev, bool high)
{
    HX3507D_SPI(dev)->address = true;
    return 0;
}

static uint32_t hx_spi_transfer(SSIPeripheral *dev, uint32_t data)
{
    HX3507DSpi *s = HX3507D_SPI(dev);
    uint8_t reg, value;

    if (s->address) {
        s->address = false;
        s->command = data;
        return 0;
    }
    reg = s->command & 0x7f;
    if (s->command & 0x80) {
        hx35xx_write(&s->core, reg, data);
        return 0;
    }
    value = hx35xx_read(&s->core, reg);
    trace_hx3507d_read(reg, value);
    return value;
}

static void hx_spi_realize(SSIPeripheral *obj, Error **errp)
{
    HX3507DSpi *s = HX3507D_SPI(obj);

    hx35xx_init(DEVICE(obj), &s->core);
    s->core.revision = 2;
}

static void hx_spi_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);

    sc->realize = hx_spi_realize;
    sc->cs_polarity = SSI_CS_LOW;
    sc->set_cs = hx_spi_select;
    sc->transfer = hx_spi_transfer;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), hx_spi_reset);
}

static const TypeInfo hx_spi_info = {
    .name = TYPE_HX3507D_SPI,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(HX3507DSpi),
    .class_init = hx_spi_class_init,
};

static void hx3507d_register_types(void)
{
    type_register_static(&hx3507d_info);
    type_register_static(&hx3510m_info);
    type_register_static(&hx_spi_info);
}

type_init(hx3507d_register_types)
