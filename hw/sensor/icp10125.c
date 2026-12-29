/*
 * TDK ICP-10125 pressure and temperature sensor. Commands, conversion
 * times and compensation model from the ICP-10125 data sheet.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/i2c/i2c.h"
#include "hw/sensor/bes-input.h"
#include "migration/vmstate.h"

#define TYPE_ICP10125 "icp10125"
OBJECT_DECLARE_SIMPLE_TYPE(ICP10125State, ICP10125)

struct ICP10125State {
    I2CSlave parent_obj;
    uint8_t command[5], response[9];
    uint8_t tx, rx, len, otp;
    int32_t pa, centi_c;
    int64_t ready_us;
    uint64_t samples;
};

static void icp10125_update(ICP10125State *s)
{
    if (s->ready_us && qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) >= s->ready_us) {
        s->samples++;
        s->ready_us = 0;
    }
}

void icp10125_environment(Object *obj, int32_t pa, int32_t centi_c)
{
    ICP10125State *s = ICP10125(obj);

    s->pa = pa;
    s->centi_c = centi_c;
}

void icp10125_status(Object *obj, QDict *d)
{
    ICP10125State *s = ICP10125(obj);

    icp10125_update(s);
    qdict_put_int(d, "baro_pa", s->pa);
    qdict_put_int(d, "baro_centi_c", s->centi_c);
    qdict_put_int(d, "baro_samples", s->samples);
}

static void icp10125_reset(DeviceState *dev)
{
    ICP10125State *s = ICP10125(dev);

    s->tx = s->rx = s->len = s->otp = 0;
    s->ready_us = 0;
}

/* Each big-endian word on the wire carries its own CRC-8. */
static void icp10125_word(ICP10125State *s, uint16_t value)
{
    uint8_t *out = s->response + s->len;
    uint8_t crc = 0xff;

    stw_be_p(out, value);
    for (unsigned i = 0; i < 2; i++) {
        crc ^= out[i];
        for (unsigned bit = 0; bit < 8; bit++) {
            crc = (crc << 1) ^ ((crc & 0x80) ? 0x31 : 0);
        }
    }
    out[2] = crc;
    s->len += 3;
}

/*
 * Synthetic OTP trim with no temperature cross-sensitivity. The guest
 * interpolates through (3.5, 45), (7.5, 80), (11.5, 105) in 2^20 counts
 * and kPa. Invert P = 255000 - 4200000 / (16.5 + ADC / 2^20) in Pa.
 * Sample at command acceptance, then hold both channels through readout.
 */
static void icp10125_measure(ICP10125State *s, bool temp_first, int delay_us)
{
    int32_t denom = 255000 - s->pa;
    uint32_t pressure = ((INT64_C(4200000) << 20) + denom / 2) / denom -
                        (33 << 19);
    uint16_t temp = ((s->centi_c + 4500) * 65536 + 8750) / 17500;

    if (temp_first) {
        icp10125_word(s, temp);
    }
    icp10125_word(s, pressure >> 8);
    icp10125_word(s, pressure << 8);
    if (!temp_first) {
        icp10125_word(s, temp);
    }
    s->ready_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + delay_us;
}

static void icp10125_command(ICP10125State *s)
{
    static const uint16_t trim[] = { 0, 0, 0, 3840 };
    static const struct {
        uint16_t t_first, p_first;
        int delay_us;
    } modes[] = {
        { 0x609c, 0x401a, 1600 },
        { 0x6825, 0x48a3, 5600 },
        { 0x70df, 0x5059, 20800 },
        { 0x7866, 0x58e0, 83200 },
    };
    uint16_t cmd = lduw_be_p(s->command);

    switch (cmd) {
    case 0x805d:
        icp10125_reset(DEVICE(s));
        break;
    case 0xefc8:
        icp10125_word(s, 0x0008);
        break;
    case 0xc595:
        if (s->tx == 5 && lduw_be_p(s->command + 2) == 0x0066 &&
            s->command[4] == 0x9c) {
            s->otp = 0;
        }
        break;
    case 0xc7f7:
        if (s->otp < ARRAY_SIZE(trim)) {
            icp10125_word(s, trim[s->otp++]);
        }
        break;
    default:
        for (size_t i = 0; i < ARRAY_SIZE(modes); i++) {
            bool t_first = cmd == modes[i].t_first;

            if (t_first || cmd == modes[i].p_first) {
                icp10125_measure(s, t_first, modes[i].delay_us);
                return;
            }
        }
    }
}

static int icp10125_event(I2CSlave *dev, enum i2c_event event)
{
    ICP10125State *s = ICP10125(dev);

    icp10125_update(s);
    if (event == I2C_START_SEND) {
        s->tx = s->len = s->rx = 0;
        s->ready_us = 0;
    } else if (event == I2C_START_RECV && (s->ready_us || !s->len)) {
        return 1;
    }
    return 0;
}

static int icp10125_send(I2CSlave *dev, uint8_t value)
{
    ICP10125State *s = ICP10125(dev);

    if (s->tx >= sizeof(s->command)) {
        return 1;
    }
    s->command[s->tx++] = value;
    if (s->tx == 2 || (s->tx == 5 && lduw_be_p(s->command) == 0xc595)) {
        icp10125_command(s);
    }
    return 0;
}

static uint8_t icp10125_recv(I2CSlave *dev)
{
    ICP10125State *s = ICP10125(dev);

    return s->rx < MIN(s->len, sizeof(s->response)) ?
           s->response[s->rx++] : 0xff;
}

static void icp10125_init(Object *obj)
{
    icp10125_environment(obj, 101325, 2500);
}

static const VMStateDescription vmstate_icp10125 = {
    .name = TYPE_ICP10125,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, ICP10125State),
        VMSTATE_UINT8_ARRAY(command, ICP10125State, 5),
        VMSTATE_UINT8_ARRAY(response, ICP10125State, 9),
        VMSTATE_UINT8(tx, ICP10125State),
        VMSTATE_UINT8(rx, ICP10125State),
        VMSTATE_UINT8(len, ICP10125State),
        VMSTATE_UINT8(otp, ICP10125State),
        VMSTATE_INT32(pa, ICP10125State),
        VMSTATE_INT32(centi_c, ICP10125State),
        VMSTATE_INT64(ready_us, ICP10125State),
        VMSTATE_UINT64(samples, ICP10125State),
        VMSTATE_END_OF_LIST()
    },
};

static void icp10125_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->event = icp10125_event;
    sc->send = icp10125_send;
    sc->recv = icp10125_recv;
    dc->vmsd = &vmstate_icp10125;
    device_class_set_legacy_reset(dc, icp10125_reset);
}

static const TypeInfo icp10125_types[] = {
    {
        .name = TYPE_ICP10125,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(ICP10125State),
        .instance_init = icp10125_init,
        .class_init = icp10125_class_init,
    },
};

DEFINE_TYPES(icp10125_types)
