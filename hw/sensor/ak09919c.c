/*
 * AK09919C three-axis magnetometer, clocked by the guest's measurement
 * mode. The FIFO retains conversions across changes in field strength. No electrical
 * self-test or external trigger. Register layout: AK09919C, Compass 8
 * click and the sensor hub's ST1 / HXH..ST2 burst transactions.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/sensor/bes-input.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/ak09919c.h"
#include "migration/vmstate.h"
#include "trace.h"

#define ST1     0x10
#define HXH     0x11
#define ST2     0x18
#define CNTL1   0x30
#define CNTL2   0x31
#define CNTL3   0x32
#define FIFO_EN 0x80

OBJECT_DECLARE_SIMPLE_TYPE(AK09919CState, AK09919C)

struct AK09919CState {
    I2CSlave parent_obj;
    uint8_t reg;
    bool addressed;
    uint8_t control1;
    uint8_t control2;
    uint8_t pending;
    bool overrun;
    int64_t last_ns;
    int32_t nt[3];
    uint8_t fifo[16 * 8];
    uint64_t samples, consumed;
};

static void ak09919c_init(Object *obj)
{
    AK09919CState *s = AK09919C(obj);

    s->nt[0] = 24000;
    s->nt[2] = -48000;
}

static void ak09919c_reset(DeviceState *dev)
{
    AK09919CState *s = AK09919C(dev);

    s->reg = 0;
    s->addressed = false;
    s->control1 = s->control2 = 0;
    s->pending = 0;
    s->overrun = false;
    s->last_ns = 0;
}

static void ak09919c_sample(AK09919CState *s)
{
    static const unsigned hz[32] = {
        [1] = 200, [2] = 10, [4] = 20, [6] = 50, [8] = 100, [14] = 5,
    };
    unsigned mode = s->control2 & 31;
    unsigned capacity = s->control2 & FIFO_EN ? 16 : 1;
    int64_t elapsed, period, count;

    if (!hz[mode]) {
        return;
    }
    elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->last_ns;
    period = NANOSECONDS_PER_SECOND / hz[mode];
    count = elapsed / period;
    if (count <= 0) {
        return;
    }
    if (mode == 1) {
        count = 1;
        s->control2 &= ~31;
    }
    s->last_ns += count * period;
    s->overrun |= s->pending + count > capacity;
    s->samples += count;
    /* Preserve unread samples until a newer conversion displaces them. */
    count = MIN(count, capacity);
    if (s->pending + count > capacity) {
        unsigned skip = s->pending + count - capacity;
        s->pending -= skip;
        memmove(s->fifo, s->fifo + 8 * skip, 8 * s->pending);
    }
    for (unsigned j = 0; j < count; j++) {
        uint8_t *row = &s->fifo[8 * s->pending++];
        int32_t total = 0;

        for (unsigned i = 0; i < 3; i++) {
            int32_t n = s->nt[i];

            stw_be_p(row + 2 * i, (n + (n < 0 ? -75 : 75)) / 150);
            total += abs(n);
        }
        row[6] = 0;
        row[7] = total >= 4912000 ? 8 : 0;
    }
}

void ak09919c_field(Object *obj, const int32_t nt[3])
{
    AK09919CState *s = AK09919C(obj);

    ak09919c_sample(s);
    memcpy(s->nt, nt, sizeof(s->nt));
}

void ak09919c_status(Object *obj, QDict *d)
{
    AK09919CState *s = AK09919C(obj);

    bes_input_axes(d, "magnetic_nt", s->nt);
    qdict_put_int(d, "mag_samples", s->samples);
    qdict_put_int(d, "mag_consumed", s->consumed);
}

static int ak09919c_event(I2CSlave *dev, enum i2c_event event)
{
    AK09919CState *s = AK09919C(dev);

    if (event == I2C_START_SEND) {
        s->addressed = false;
    } else if (event == I2C_START_RECV) {
        ak09919c_sample(s);
    }
    return 0;
}

static int ak09919c_send(I2CSlave *dev, uint8_t data)
{
    AK09919CState *s = AK09919C(dev);

    if (!s->addressed) {
        s->reg = data;
        s->addressed = true;
        return 0;
    }
    trace_ak09919c_write(s->reg, data);
    switch (s->reg++) {
    case CNTL1:
        s->control1 = data & 0x63;
        break;
    case CNTL2:
        s->control2 = data;
        s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->pending = 0;
        s->overrun = false;
        break;
    case CNTL3:
        if (data & 1) {
            ak09919c_reset(DEVICE(dev));
        }
        break;
    }
    return 0;
}

static uint8_t ak09919c_recv(I2CSlave *dev)
{
    /* Signed MSB-first axes, followed by temperature and ST2. */
    AK09919CState *s = AK09919C(dev);
    uint8_t reg = s->reg++;
    uint8_t value = 0;

    switch (reg) {
    case 0:
        value = 0x48;
        break;
    case 1:
        value = 0x0e;
        break;
    case ST1:
        value = (s->pending != 0) | (s->overrun << 1);
        if (s->control2 & FIFO_EN) {
            value |= s->pending << 2;
        }
        break;
    case HXH ... ST2:
        if (s->pending) {
            value = s->fifo[reg - HXH];
            if (reg == ST2) {
                s->pending--;
                s->consumed++;
                memmove(s->fifo, s->fifo + 8, 8 * s->pending);
                s->overrun = false;
            }
        }
        if (reg == ST2 && (s->control2 & FIFO_EN)) {
            s->reg = HXH;
        }
        break;
    case CNTL1:
        value = s->control1;
        break;
    case CNTL2:
        value = s->control2;
        break;
    }
    trace_ak09919c_read(reg, value);
    return value;
}

static const VMStateDescription vmstate_ak09919c = {
    .name = TYPE_AK09919C,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, AK09919CState),
        VMSTATE_UINT8(reg, AK09919CState),
        VMSTATE_BOOL(addressed, AK09919CState),
        VMSTATE_UINT8(control1, AK09919CState),
        VMSTATE_UINT8(control2, AK09919CState),
        VMSTATE_UINT8(pending, AK09919CState),
        VMSTATE_BOOL(overrun, AK09919CState),
        VMSTATE_INT64(last_ns, AK09919CState),
        VMSTATE_INT32_ARRAY(nt, AK09919CState, 3),
        VMSTATE_UINT8_ARRAY(fifo, AK09919CState, 16 * 8),
        VMSTATE_UINT64(samples, AK09919CState),
        VMSTATE_UINT64(consumed, AK09919CState),
        VMSTATE_END_OF_LIST()
    },
};

static void ak09919c_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->event = ak09919c_event;
    k->send = ak09919c_send;
    k->recv = ak09919c_recv;
    device_class_set_legacy_reset(dc, ak09919c_reset);
    dc->vmsd = &vmstate_ak09919c;
}

static const TypeInfo ak09919c_info = {
    .name = TYPE_AK09919C,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(AK09919CState),
    .instance_init = ak09919c_init,
    .class_init = ak09919c_class_init,
};

static void ak09919c_register_types(void)
{
    type_register_static(&ak09919c_info);
}

type_init(ak09919c_register_types)
