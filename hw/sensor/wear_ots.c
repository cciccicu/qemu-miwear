/*
 * HX3507D optical crown sensor. The sensor hub uses three GPIOs to
 * exchange 16-bit, MSB-first packets. A read turns SDIO around after
 * the first byte. Pin assignment and register reads follow the P62
 * sensor firmware (ID at 0x00, motion at 0x02, X/Y at 0x06..0x09).
 * The HX3510M uses an I2C register pointer on Q63, with the same
 * motion latch and X/Y data layout (BTH 0x0c088332, 4.101.020).
 * PAT9126 and MOT5859 pack both axes into twelve-bit deltas (N62S
 * 0x0061df70, O65 0x0c26c39c). Model rotation about a fixed axis, not
 * surface noise, an optical image or the calibration process.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "hw/sensor/wear_ots.h"
#include "migration/vmstate.h"
#include "system/reset.h"
#include "trace.h"

#define TYPE_OTS_GPIO "wear-ots-gpio"
#define TYPE_OTS_I2C  "wear-ots-i2c"

#define ID_HX35XX  0x35
#define ID_PAT9126 0x31
#define ID_MOT5859 0x58

#define DEVICE_ID   0x00
#define REVISION    0x01
#define MOTION      0x02
#define SCAN        0x03
#define DELTA_X_L   0x06
#define DELTA_Y_L   0x07
#define DELTA_X_H   0x08
#define DELTA_Y_H   0x09
#define POWER       0x6c

OBJECT_DECLARE_SIMPLE_TYPE(OtsGpio, OTS_GPIO)

typedef struct OtsSensor {
    qemu_irq irq;
    uint8_t product, revision;
    uint8_t regs[128];
    int16_t motion;
    int16_t latched;
} OtsSensor;

struct OtsGpio {
    DeviceState parent_obj;
    OtsSensor core;
    qemu_irq sdo;
    bool cs;
    bool clock;
    bool sdi;
    bool data_seen;
    int64_t last_edge_us;
    uint8_t bits;
    uint8_t command;
    uint8_t payload;
};

static bool ots_active(const OtsSensor *s)
{
    switch (s->product) {
    case ID_PAT9126:
        return !(s->regs[6] & (0x80 | 8));
    case ID_MOT5859:
        return !(s->regs[6] & 8);
    default:
        return !(s->regs[POWER] & 0x20) && (s->regs[SCAN] & 1);
    }
}

static void ots_reset(OtsSensor *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[DEVICE_ID] = s->product;
    if (s->product == ID_PAT9126) {
        s->regs[6] = 8;
    }
    s->motion = s->latched = 0;
    qemu_irq_lower(s->irq);
}

static void ots_gpio_reset(DeviceState *dev)
{
    OtsGpio *s = OTS_GPIO(dev);

    ots_reset(&s->core);
    s->last_edge_us = 0;
    s->cs = s->clock = s->sdi = s->data_seen = false;
    s->bits = s->command = s->payload = 0;
    qemu_irq_lower(s->sdo);
}

static void ots_wheel(void *opaque, int direction, int level)
{
    OtsSensor *s = opaque;
    /* A mouse wheel detent is a relative input, in optical counts. */
    int delta = direction ? 16 : -16;
    int limit = s->product == ID_HX35XX ? 32768 : 2048;

    if (!level || !ots_active(s)) {
        return;
    }
    s->motion = CLAMP(s->motion + delta, -limit, limit - 1);
    trace_wear_ots_motion(delta, s->motion);
    qemu_set_irq(s->irq, s->motion != 0);
}

static uint8_t ots_read(OtsSensor *s, uint8_t reg)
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
    }
    if (s->product != ID_HX35XX) {
        /* Both drivers consume the X axis. Upper nibbles are X:Y. */
        switch (reg) {
        case 3:
            return s->latched;
        case 4:
            return 0;
        case 0x12:
            return ((uint16_t)s->latched >> 4) & 0xf0;
        default:
            return s->regs[reg];
        }
    }
    switch (reg) {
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

static void ots_write(OtsSensor *s, uint8_t reg, uint8_t value)
{
    if (reg > MOTION && reg < sizeof(s->regs)) {
        s->regs[reg] = value;
    }
    if (!ots_active(s)) {
        s->motion = s->latched = 0;
        qemu_irq_lower(s->irq);
    }
    trace_wear_ots_write(reg, value);
}

static void ots_gpio_cs(void *opaque, int pin, int level)
{
    OtsGpio *s = OTS_GPIO(opaque);

    s->cs = level;
    s->bits = s->command = s->payload = 0;
    qemu_irq_lower(s->sdo);
}

static void ots_gpio_sdi(void *opaque, int pin, int level)
{
    OtsGpio *s = OTS_GPIO(opaque);

    s->sdi = level;
    s->data_seen = true;
}

static void ots_gpio_clock(void *opaque, int pin, int level)
{
    OtsGpio *s = OTS_GPIO(opaque);

    if (s->clock == !!level) {
        return;
    }

    s->clock = level;
    /*
     * MOT5859 also accepts contiguous words with CS held low. The
     * two-wire probe drives SCLK before switching SDIO to output.
     */
    if (s->core.product == ID_MOT5859) {
        int64_t now = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
        bool idle = now - s->last_edge_us > 1000;

        s->last_edge_us = now;
        if (!s->data_seen) {
            return;
        }
        /*
         * A short SCLK pulse followed by several ms idle resyncs
         * the serial port after probing, without a CS transition.
         */
        if (idle || s->bits == 16) {
            s->command = s->payload = s->bits = 0;
        }
    }
    if (s->cs || s->bits >= 16) {
        return;
    }
    /*
     * Present SDIO while SCLK is low and hold through the rising edge.
     * O65 samples before that edge in the driver, after it in the probe.
     */
    if (!level) {
        if (s->bits >= 8 && !(s->command & 0x80)) {
            if (s->bits == 8) {
                s->payload = ots_read(&s->core, s->command);
                trace_wear_ots_read(s->command, s->payload);
            }
            qemu_set_irq(s->sdo, (s->payload >> (15 - s->bits)) & 1);
        }
        return;
    }
    s->bits++;
    if (s->bits <= 8) {
        s->command = (s->command << 1) | s->sdi;
    } else if (s->command & 0x80) {
        s->payload = (s->payload << 1) | s->sdi;
        if (s->bits == 16) {
            ots_write(&s->core, s->command & 0x7f, s->payload);
        }
    }
}

static void ots_init(DeviceState *dev, OtsSensor *s)
{
    s->product = ID_HX35XX;
    qdev_init_gpio_in_named_with_opaque(dev, ots_wheel, s, "wheel", 2);
    qdev_init_gpio_out_named(dev, &s->irq, "int", 1);
}

static void ots_gpio_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    OtsGpio *s = OTS_GPIO(obj);

    qdev_init_gpio_in_named(dev, ots_gpio_cs, "cs", 1);
    qdev_init_gpio_in_named(dev, ots_gpio_clock, "clk", 1);
    qdev_init_gpio_in_named(dev, ots_gpio_sdi, "sdi", 1);
    ots_init(dev, &s->core);
    qdev_init_gpio_out_named(dev, &s->sdo, "sdo", 1);
}

/* A GPIO-only device is outside the reset tree of the system bus. */
static void ots_gpio_realize(DeviceState *dev, Error **errp)
{
    qemu_register_resettable(OBJECT(dev));
}

static void ots_gpio_unrealize(DeviceState *dev)
{
    qemu_unregister_resettable(OBJECT(dev));
}

static const VMStateDescription vmstate_ots_gpio = {
    .name = TYPE_OTS_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(core.regs, OtsGpio, 128),
        VMSTATE_BOOL(cs, OtsGpio),
        VMSTATE_BOOL(clock, OtsGpio),
        VMSTATE_BOOL(sdi, OtsGpio),
        VMSTATE_BOOL(data_seen, OtsGpio),
        VMSTATE_INT64(last_edge_us, OtsGpio),
        VMSTATE_UINT8(bits, OtsGpio),
        VMSTATE_UINT8(command, OtsGpio),
        VMSTATE_UINT8(payload, OtsGpio),
        VMSTATE_INT16(core.motion, OtsGpio),
        VMSTATE_INT16(core.latched, OtsGpio),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ots_gpio_properties[] = {
    DEFINE_PROP_UINT8("revision", OtsGpio, core.revision, 0),
};

static void ots_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, ots_gpio_properties);
    dc->realize = ots_gpio_realize;
    dc->unrealize = ots_gpio_unrealize;
    dc->vmsd = &vmstate_ots_gpio;
    device_class_set_legacy_reset(dc, ots_gpio_reset);
}

static const TypeInfo ots_gpio_info = {
    .name = TYPE_OTS_GPIO,
    .abstract = true,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(OtsGpio),
    .instance_init = ots_gpio_init,
    .class_init = ots_gpio_class_init,
};

OBJECT_DECLARE_SIMPLE_TYPE(OtsI2C, OTS_I2C)

struct OtsI2C {
    I2CSlave parent_obj;
    OtsSensor core;
    uint8_t addr;
    bool pointer;
};

static void ots_i2c_reset(DeviceState *dev)
{
    OtsI2C *s = OTS_I2C(dev);

    ots_reset(&s->core);
    s->addr = 0;
    s->pointer = false;
}

static int ots_i2c_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        OTS_I2C(dev)->pointer = true;
    }
    return 0;
}

static int ots_i2c_send(I2CSlave *dev, uint8_t value)
{
    OtsI2C *s = OTS_I2C(dev);

    if (s->pointer) {
        s->addr = value;
        s->pointer = false;
    } else {
        ots_write(&s->core, s->addr++, value);
    }
    return 0;
}

static uint8_t ots_i2c_recv(I2CSlave *dev)
{
    OtsI2C *s = OTS_I2C(dev);
    uint8_t reg = s->addr++;
    uint8_t value = ots_read(&s->core, reg);

    trace_wear_ots_read(reg, value);
    return value;
}

static void ots_i2c_init(Object *obj)
{
    OtsI2C *s = OTS_I2C(obj);

    ots_init(DEVICE(obj), &s->core);
    s->core.revision = 0x22;
}

static void ots_i2c_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    sc->recv = ots_i2c_recv;
    sc->send = ots_i2c_send;
    sc->event = ots_i2c_event;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), ots_i2c_reset);
}

static const TypeInfo ots_i2c_info = {
    .name = TYPE_OTS_I2C,
    .abstract = true,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(OtsI2C),
    .instance_init = ots_i2c_init,
    .class_init = ots_i2c_class_init,
};

/* The AP hardware SPI port supplies whole bytes under GPIO chip select. */
OBJECT_DECLARE_SIMPLE_TYPE(HX3507DSpi, HX3507D_SPI)

struct HX3507DSpi {
    SSIPeripheral parent_obj;
    OtsSensor core;
    bool address;
    uint8_t command;
};

static void hx_spi_reset(DeviceState *dev)
{
    HX3507DSpi *s = HX3507D_SPI(dev);

    ots_reset(&s->core);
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
        ots_write(&s->core, reg, data);
        return 0;
    }
    value = ots_read(&s->core, reg);
    trace_wear_ots_read(reg, value);
    return value;
}

static void hx_spi_realize(SSIPeripheral *obj, Error **errp)
{
    HX3507DSpi *s = HX3507D_SPI(obj);

    ots_init(DEVICE(obj), &s->core);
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

static void pat9126_init(Object *obj)
{
    OtsSensor *s = &OTS_I2C(obj)->core;

    s->product = ID_PAT9126;
    s->revision = 0;
}

static void mot5859_init(Object *obj)
{
    OTS_GPIO(obj)->core.product = ID_MOT5859;
}

static const TypeInfo chip_types[] = {
    { .name = TYPE_HX3507D, .parent = TYPE_OTS_GPIO },
    { .name = TYPE_HX3510M, .parent = TYPE_OTS_I2C },
    {
        .name = TYPE_MOT5859,
        .parent = TYPE_OTS_GPIO,
        .instance_init = mot5859_init,
    }, {
        .name = TYPE_PAT9126,
        .parent = TYPE_OTS_I2C,
        .instance_init = pat9126_init,
    },
};

static void ots_register_types(void)
{
    type_register_static(&ots_gpio_info);
    type_register_static(&ots_i2c_info);
    type_register_static(&hx_spi_info);
    type_register_static_array(chip_types, ARRAY_SIZE(chip_types));
}

type_init(ots_register_types)
