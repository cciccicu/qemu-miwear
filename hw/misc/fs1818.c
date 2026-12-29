/*
 * FS1818 speaker amplifier, I2C control plane.
 *
 * The watch registers its RPMsg pcm2p service only after the two-byte
 * identity probe. The driver resets the part and polls PLL, boost and
 * amplifier state. Report digital transitions synchronously. No analog
 * gain, DSP processing or per-unit calibration data is synthesized here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/fs1818.h"

#define REG_STATUS       0x00
#define REG_ID           0x03
#define REG_SYSTEM       0x09
#define REG_INITIALIZED  0x90
#define REG_COEFFICIENT  0xa2
#define REG_TSIGNAL      0xaf
#define REG_DIGITAL      0xbd
#define REG_BOOST        0xc0

#define SYSTEM_OFF       BIT(0)
#define SYSTEM_RESET     BIT(1)
#define SYSTEM_AMP       BIT(3)
#define TSIGNAL_ENABLE   BIT(3)
#define TSIGNAL_OFF      BIT(14)
#define PLL_LOCK         BIT(1)
#define BOOST_READY      BIT(15)

OBJECT_DECLARE_SIMPLE_TYPE(FS1818State, FS1818)

struct FS1818State {
    I2CSlave parent_obj;
    uint16_t regs[256];
    uint8_t addr;
    uint8_t msb;
    bool address;
    bool low;
};

static void fs1818_defaults(FS1818State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG_SYSTEM] = SYSTEM_OFF;
}

static int fs1818_event(I2CSlave *dev, enum i2c_event event)
{
    FS1818State *s = FS1818(dev);

    if (event == I2C_START_SEND || event == I2C_START_RECV) {
        s->address = event == I2C_START_SEND;
        s->low = false;
    }
    return 0;
}

static int fs1818_write(I2CSlave *dev, uint8_t byte)
{
    FS1818State *s = FS1818(dev);

    if (s->address) {
        s->address = false;
        s->addr = byte;
    } else if (!s->low) {
        s->msb = byte;
        s->low = true;
    } else {
        uint16_t value = (s->msb << 8) | byte;

        /* The coefficient port accepts a burst at a single address. */
        if (s->addr != REG_COEFFICIENT) {
            if (s->addr == REG_SYSTEM && (value & SYSTEM_RESET)) {
                fs1818_defaults(s);
            } else {
                s->regs[s->addr] = value;
            }
            s->addr++;
        }
        s->low = false;
    }
    return 0;
}

static uint8_t fs1818_read(I2CSlave *dev)
{
    FS1818State *s = FS1818(dev);
    uint16_t value = s->regs[s->addr];
    bool on = !(s->regs[REG_SYSTEM] & SYSTEM_OFF);

    switch (s->addr) {
    case REG_ID:
        value = 0x0600;
        break;
    case REG_INITIALIZED:
        value = 3;
        break;
    case REG_STATUS:
        value = on ? PLL_LOCK : 0;
        break;
    case REG_TSIGNAL:
        value = (value & ~TSIGNAL_OFF) |
                (value & TSIGNAL_ENABLE ? 0 : TSIGNAL_OFF);
        break;
    case REG_DIGITAL:
        value = on && (s->regs[REG_SYSTEM] & SYSTEM_AMP) ? BIT(1) : 0;
        break;
    case REG_BOOST:
        value = (value & ~BOOST_READY) | (on ? BOOST_READY : 0);
        break;
    }
    s->low = !s->low;
    if (s->low) {
        return value >> 8;
    }
    s->addr++;
    return value;
}

static void fs1818_reset(Object *obj, ResetType type)
{
    FS1818State *s = FS1818(obj);

    fs1818_defaults(s);
    s->addr = 0;
    s->address = s->low = false;
}

static void fs1818_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = fs1818_reset;
    sc->recv = fs1818_read;
    sc->send = fs1818_write;
    sc->event = fs1818_event;
}

static const TypeInfo fs1818_types[] = {
    {
        .name = TYPE_FS1818,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(FS1818State),
        .class_init = fs1818_class_init,
    },
};
DEFINE_TYPES(fs1818_types)
