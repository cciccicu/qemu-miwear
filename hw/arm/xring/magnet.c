/*
 * AK09919C on the XRING sensor processor's I2C bus.
 * AKM AK09919 specification 200300034-E-00, sections 9 to 11.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "qobject/qdict.h"
#include "t1.h"

#define TYPE_XR_MAG "xring-ak09919"
OBJECT_DECLARE_SIMPLE_TYPE(XRingMag, XR_MAG)

#define MAG_DEPTH 16
#define MAG_FIFO BIT(7)
#define MAG_DOR BIT(1)
#define MAG_INV BIT(2)
#define MAG_HOFL BIT(3)

struct XRingMag {
    I2CSlave parent;
    bool pointer, overrun, ready, locked;
    uint8_t addr, ctrl1, ctrl2;
    unsigned head, used;
    uint8_t fifo[MAG_DEPTH][8], data[8];
    int32_t nt[3];
    int64_t next_us;
    uint64_t samples, consumed, reads, writes;
};

static void mag_clear(XRingMag *m)
{
    m->locked = m->overrun = m->ready = false;
    m->head = m->used = 0;
    m->next_us = 0;
    memset(m->data, 0, sizeof(m->data));
    m->data[7] = MAG_INV;
}

static void mag_reset(Object *obj, ResetType type)
{
    XRingMag *m = XR_MAG(obj);

    m->addr = m->ctrl1 = m->ctrl2 = 0;
    m->samples = m->consumed = m->reads = m->writes = 0;
    m->pointer = false;
    mag_clear(m);
}

static void mag_encode(XRingMag *m, uint8_t *p)
{
    unsigned total = 0;

    for (unsigned i = 0; i < 3; i++) {
        int value = m->nt[i];

        total += abs(value);
        stw_be_p(p + 2 * i, (value + (value < 0 ? -75 : 75)) / 150);
    }
    p[6] = 0;
    p[7] = total >= 4912000 ? MAG_HOFL : 0;
}

/*
 * The 4-pin part is polled. Settle elapsed samples before a field change
 * or a read. Bound work to one FIFO even after a long period of sleep.
 */
static void mag_update(XRingMag *m)
{
    static const int period_us[32] = {
        [2] = 100000, [4] = 50000, [6] = 20000, [8] = 10000, [14] = 200000,
    };
    int mode = m->ctrl2 & 31;
    int64_t now = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    uint64_t count;

    if (!m->next_us || m->next_us > now) {
        return;
    }
    if (mode == 1) {
        count = 1;
        m->ctrl2 = 0;
        m->next_us = 0;
    } else if (period_us[mode]) {
        count = 1 + (now - m->next_us) / period_us[mode];
        m->next_us += count * period_us[mode];
    } else {
        return;
    }
    m->samples += count;
    if (!(m->ctrl2 & MAG_FIFO)) {
        m->overrun |= m->locked || m->ready || count > 1;
        if (!m->locked) {
            mag_encode(m, m->data);
            m->data[7] |= MAG_INV;
            m->ready = true;
        }
        return;
    }
    m->overrun |= count + m->used > MAG_DEPTH;
    for (unsigned i = 0; i < MIN(MAG_DEPTH, count); i++) {
        if (m->used == MAG_DEPTH) {
            m->head = (m->head + 1) % MAG_DEPTH;
            m->used--;
        }
        mag_encode(m, m->fifo[(m->head + m->used) % MAG_DEPTH]);
        m->used++;
    }
}

static int mag_event(I2CSlave *dev, enum i2c_event event)
{
    XRingMag *m = XR_MAG(dev);

    if (event == I2C_START_SEND) {
        m->pointer = true;
    } else if (event == I2C_START_RECV) {
        mag_update(m);
    }
    return 0;
}

static uint8_t mag_addr(XRingMag *m)
{
    uint8_t addr = m->addr++;

    if (addr == 3) {
        m->addr = 0x10;
    } else if (addr == 0x18) {
        m->addr = (m->ctrl2 & MAG_FIFO) ? 0x11 : 0;
    } else if (addr == 0x32) {
        m->addr = 0x30;
    }
    return addr;
}

static int mag_write(I2CSlave *dev, uint8_t val)
{
    XRingMag *m = XR_MAG(dev);
    uint8_t addr;

    if (m->pointer) {
        m->addr = val;
        m->pointer = false;
        return 0;
    }
    addr = mag_addr(m);
    m->writes++;
    qemu_log_mask(LOG_UNIMP, "xring-mag W %02x %02x\n", addr, val);
    switch (addr) {
    case 0x30:
        m->ctrl1 = val & 0x6f;
        break;
    case 0x31:
        mag_update(m);
        mag_clear(m);
        m->ctrl2 = val;
        switch (val & 31) {
        case 1:
        case 2:
        case 4:
        case 6:
        case 8:
        case 14:
            m->next_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 7200;
            break;
        default: /* No self-test coil or I3C transport. */
            m->ctrl2 &= ~31;
            break;
        }
        break;
    case 0x32:
        if (val & 1) {
            mag_clear(m);
            m->ctrl1 = m->ctrl2 = 0;
        }
        break;
    }
    return 0;
}

static uint8_t mag_read(I2CSlave *dev)
{
    XRingMag *m = XR_MAG(dev);
    uint8_t addr = mag_addr(m), value = 0;
    bool fifo = m->ctrl2 & MAG_FIFO;

    m->reads++;
    switch (addr) {
    case 0:
        value = 0x48;
        break;
    case 1:
        value = 0x0e;
        break;
    case 0x10:
        value = fifo ? (m->used << 2) | (m->used > (m->ctrl1 & 15)) :
                       m->ready;
        value |= m->overrun ? MAG_DOR : 0;
        break;
    case 0x11 ... 0x18:
        if (fifo && addr == 0x11 && !m->locked) {
            if (m->used) {
                memcpy(m->data, m->fifo[m->head], sizeof(m->data));
                m->locked = true;
            } else {
                for (unsigned i = 0; i < 3; i++) {
                    stw_be_p(m->data + 2 * i, 0x7fff);
                }
                m->data[7] = MAG_INV;
            }
        }
        if (!fifo) {
            m->locked |= m->ready;
            m->overrun = m->ready = false;
        }
        value = m->data[addr - 0x11];
        if (addr == 0x18 && m->locked) {
            if (fifo) {
                m->head = (m->head + 1) % MAG_DEPTH;
                m->used--;
                m->overrun = false;
            }
            m->consumed++;
            m->locked = false;
        }
        break;
    case 0x30:
        value = m->ctrl1;
        break;
    case 0x31:
        value = m->ctrl2;
        break;
    }
    qemu_log_mask(LOG_UNIMP, "xring-mag R %02x %02x\n", addr, value);
    return value;
}

static void mag_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = mag_reset;
    sc->recv = mag_read;
    sc->send = mag_write;
    sc->event = mag_event;
}

static const TypeInfo mag_types[] = {
    {
        .name = TYPE_XR_MAG,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(XRingMag),
        .class_init = mag_class_init,
    },
};
DEFINE_TYPES(mag_types)

void xring_mag_field(XRingState *s, const int32_t nt[3])
{
    XRingMag *m = s->sensor.mag;

    mag_update(m);
    memcpy(m->nt, nt, sizeof(m->nt));
}

void xring_mag_status(XRingState *s, QDict *d)
{
    XRingMag *m = s->sensor.mag;

    xring_axes(d, "magnetic_nt", m ? m->nt : NULL);
    qdict_put_int(d, "mag_reads", m ? m->reads : 0);
    qdict_put_int(d, "mag_writes", m ? m->writes : 0);
    qdict_put_int(d, "mag_samples", m ? m->samples : 0);
    qdict_put_int(d, "mag_consumed", m ? m->consumed : 0);
}

void xring_mag_init(XRingState *s, I2CBus *bus)
{
    I2CSlave *dev = i2c_slave_new(TYPE_XR_MAG, 0x0e);
    XRingMag *m = XR_MAG(dev);

    s->sensor.mag = m;
    m->nt[1] = 30000;
    m->nt[2] = -36000;
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
}
