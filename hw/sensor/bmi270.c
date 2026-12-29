/*
 * Bosch BMI270, four-wire SPI. Register definitions and frame layout per
 * the BMI270 data sheet and Bosch Sensortec's BMI270 SensorAPI. The host
 * supplies acceleration and angular rate before chip range selection.
 * The embedded feature processor is not run.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/sensor/bes-input.h"
#include "qemu/fifo8.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/sensor/bmi270.h"
#include "migration/vmstate.h"
#include "trace.h"

#define CHIP_ID         0x00
#define STATUS          0x03
#define ACC_DATA        0x0c
#define GYR_DATA        0x12
#define SENSORTIME      0x18
#define EVENT           0x1b
#define INT_STATUS1     0x1d
#define INTERNAL_STATUS 0x21
#define TEMPERATURE     0x22
#define FIFO_LENGTH     0x24
#define FIFO_DATA       0x26
#define ACC_CONF        0x40
#define ACC_RANGE       0x41
#define GYR_CONF        0x42
#define GYR_RANGE       0x43
#define FIFO_DOWNS      0x45
#define FIFO_WTM        0x46
#define FIFO_CONFIG0    0x48
#define FIFO_CONFIG1    0x49
#define INT1_IO_CTRL    0x53
#define INT_MAP_DATA    0x58
#define INIT_CTRL       0x59
#define INIT_ADDR0      0x5b
#define INIT_ADDR1      0x5c
#define INIT_DATA       0x5e
#define PWR_CONF        0x7c
#define PWR_CTRL        0x7d
#define CMD             0x7e

#define CONFIG_SIZE     8192
#define CMD_READY       0x10
#define ACC_ENABLE      0x04
#define GYR_ENABLE      0x02

typedef enum BMI270Phase {
    BMI_COMMAND,
    BMI_DUMMY,
    BMI_READ,
    BMI_WRITE,
} BMI270Phase;

OBJECT_DECLARE_SIMPLE_TYPE(BMI270State, BMI270)

struct BMI270State {
    SSIPeripheral parent_obj;
    qemu_irq int1;
    uint8_t chip_id;
    uint8_t regs[128];
    uint8_t phase;
    uint8_t addr;
    uint16_t config_addr;
    uint16_t loaded;
    bool load_error;
    int64_t start_ns;
    Fifo8 fifo;
    QEMUTimer *timer;
    int64_t next_acc, next_gyr;
    uint8_t acc_ticks, gyr_ticks;
    uint8_t pending, changed, partial;
    int32_t mg[3], mdps[3];
    uint64_t accel_samples, gyro_samples, fifo_bytes;
};

void bmi270_motion(Object *obj, const int32_t *mg, const int32_t *mdps)
{
    BMI270State *s = BMI270(obj);

    if (mg) {
        memcpy(s->mg, mg, sizeof(s->mg));
    }
    if (mdps) {
        memcpy(s->mdps, mdps, sizeof(s->mdps));
    }
}

void bmi270_status(Object *obj, QDict *d)
{
    BMI270State *s = BMI270(obj);

    bes_input_axes(d, "acceleration_mg", s->mg);
    bes_input_axes(d, "angular_rate_mdps", s->mdps);
    qdict_put_int(d, "imu_samples", s->accel_samples);
    qdict_put_int(d, "gyro_samples", s->gyro_samples);
    qdict_put_int(d, "imu_fifo_bytes", s->fifo_bytes);
}

static void bmi270_sample_axes(uint8_t *dst, const int32_t v[3], int fs)
{
    for (unsigned i = 0; i < 3; i++) {
        int scaled = (int64_t)v[i] * 32768 / fs;

        stw_le_p(dst + 2 * i, CLAMP(scaled, INT16_MIN, INT16_MAX));
    }
}

static void bmi270_irq(BMI270State *s)
{
    uint8_t *r = s->regs;
    unsigned count = fifo8_num_used(&s->fifo);
    unsigned watermark = r[FIFO_WTM] | ((r[FIFO_WTM + 1] & 0x3f) << 8);
    unsigned sources = 0;
    bool active;

    if (fifo8_num_free(&s->fifo) < 13) {
        sources |= 1;
    }
    if (watermark && count >= watermark) {
        sources |= 2;
    }
    r[INT_STATUS1] = sources | (r[STATUS] & 0xc0);
    if (r[STATUS] & 0xc0) {
        sources |= 4;
    }
    active = (sources & r[INT_MAP_DATA]) != 0;
    qemu_set_irq(s->int1, (r[INT1_IO_CTRL] & 8) &&
                 (active == !!(r[INT1_IO_CTRL] & 2)));
}

/* FIFO input control frames (BMI270 4.7). A new stream starts with its
 * own config frame even when there are no range or ODR changes. */
#define ACC_FLAGS 3
#define GYR_FLAGS 12

static uint8_t bmi270_streams(const uint8_t *r)
{
    if (!(r[FIFO_CONFIG1] & 0x10)) {
        return 0;
    }
    return ((r[FIFO_CONFIG1] & 0x40) && (r[PWR_CTRL] & ACC_ENABLE) ? ACC_FLAGS : 0)
           | ((r[FIFO_CONFIG1] & 0x80) && (r[PWR_CTRL] & GYR_ENABLE) ? GYR_FLAGS : 0);
}

static uint32_t bmi270_time(BMI270State *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->start_ns,
                    25600, NANOSECONDS_PER_SECOND);
}

static unsigned bmi270_frame_size(BMI270State *s)
{
    uint8_t header = fifo8_peek(&s->fifo);

    if (!(s->regs[FIFO_CONFIG1] & 0x10)) {
        return 6;
    }
    if (header == 0x48) {
        return 5;
    }
    return (header & 0x0c) == 0x0c ? 13 : 7;
}

static void bmi270_queue(BMI270State *s, bool accel, bool gyro)
{
    uint8_t *r = s->regs;
    uint8_t frame[18] = { 0 };
    uint8_t selected;
    unsigned n = 0;

    accel &= (r[FIFO_CONFIG1] & 0x40) != 0;
    gyro &= (r[FIFO_CONFIG1] & 0x80) != 0;
    if (!accel && !gyro) {
        return;
    }
    selected = (accel ? ACC_FLAGS : 0) | (gyro ? GYR_FLAGS : 0);
    if (s->pending & selected) {
        uint32_t stamp = bmi270_time(s);

        frame[n++] = 0x48;
        frame[n++] = s->changed & selected;
        stw_le_p(frame + n, stamp);
        n += 2;
        frame[n++] = stamp >> 16;
    }
    if (r[FIFO_CONFIG1] & 0x10) {
        frame[n++] = 0x80 | (accel << 2) | (gyro << 3);
    }
    if (gyro) {
        memcpy(frame + n, r + GYR_DATA, 6);
        n += 6;
    }
    if (accel) {
        memcpy(frame + n, r + ACC_DATA, 6);
        n += 6;
    }
    while (fifo8_num_free(&s->fifo) < n) {
        if ((r[FIFO_CONFIG0] & 1) || s->partial) {
            return; /* stop_on_full */
        }
        fifo8_drop(&s->fifo, bmi270_frame_size(s));
    }
    s->pending &= ~selected;
    s->changed &= ~selected;
    fifo8_push_all(&s->fifo, frame, n);
    trace_bmi270_sample(accel, gyro, fifo8_num_used(&s->fifo));
}

static int64_t bmi270_period(uint8_t conf, unsigned min_odr, unsigned max_odr)
{
    unsigned odr = conf & 15;

    if (odr < min_odr || odr > max_odr) {
        return 0;
    }
    /* ODR 8 = 100 Hz. Each consecutive code doubles the rate. */
    return INT64_C(1280000000) >> (odr - 1);
}

static void bmi270_schedule(BMI270State *s)
{
    int64_t due = MIN(s->next_acc, s->next_gyr);

    if (due == INT64_MAX) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, due);
    }
}

static void bmi270_start(BMI270State *s)
{
    uint8_t *r = s->regs;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t acc = bmi270_period(r[ACC_CONF], 1, 12);
    int64_t gyr = bmi270_period(r[GYR_CONF], 6, 13);

    s->next_acc = (r[PWR_CTRL] & ACC_ENABLE) && acc ? now + acc : INT64_MAX;
    s->next_gyr = (r[PWR_CTRL] & GYR_ENABLE) && gyr ? now + gyr : INT64_MAX;
    s->acc_ticks = s->gyr_ticks = 0;
    r[STATUS] = CMD_READY;
    memset(r + ACC_DATA, 0, 12);
    bmi270_schedule(s);
}

static void bmi270_tick(void *opaque)
{
    BMI270State *s = opaque;
    uint8_t *r = s->regs;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool accel = false, gyro = false;

    if (now >= s->next_acc) {
        bmi270_sample_axes(r + ACC_DATA, s->mg, 2000 << (r[ACC_RANGE] & 3));
        s->accel_samples++;
        r[STATUS] |= 0x80;
        s->next_acc = now + bmi270_period(r[ACC_CONF], 1, 12);
        accel = !(s->acc_ticks++ & ((1u << ((r[FIFO_DOWNS] >> 4) & 7)) - 1));
    }
    if (now >= s->next_gyr) {
        unsigned fs = MIN(r[GYR_RANGE] & 7, 4);

        bmi270_sample_axes(r + GYR_DATA, s->mdps, 2000000 >> fs);
        s->gyro_samples++;
        r[STATUS] |= 0x40;
        s->next_gyr = now + bmi270_period(r[GYR_CONF], 6, 13);
        gyro = !(s->gyr_ticks++ & ((1u << (r[FIFO_DOWNS] & 7)) - 1));
    }
    bmi270_queue(s, accel, gyro);
    bmi270_irq(s);
    bmi270_schedule(s);
}

static void bmi270_reset(DeviceState *dev)
{
    BMI270State *s = BMI270(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[CHIP_ID] = s->chip_id;
    s->regs[STATUS] = CMD_READY;
    s->regs[EVENT] = 1;
    s->regs[ACC_CONF] = 0xa8;
    s->regs[ACC_RANGE] = 2;
    s->regs[GYR_CONF] = 0xa9;
    s->regs[FIFO_DOWNS] = 0x88;
    s->regs[FIFO_CONFIG0] = 0x02;
    s->regs[FIFO_CONFIG1] = 0x11;
    s->regs[PWR_CONF] = 0x03;
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->config_addr = s->loaded = 0;
    s->load_error = false;
    s->addr = 0;
    s->phase = BMI_COMMAND;
    s->pending = s->changed = s->partial = 0;
    fifo8_reset(&s->fifo);
    bmi270_start(s);
    bmi270_irq(s);
}

static void bmi270_write(BMI270State *s, uint8_t reg, uint8_t data)
{
    uint8_t *r = s->regs;
    uint8_t before, active, delta, flags = 0;

    if (reg == INIT_DATA) {
        /* INIT_ADDR counts 16-bit words. A partial or discontiguous
         * upload must never set INTERNAL_STATUS.init_ok. */
        if ((r[INIT_CTRL] & 1) || s->config_addr != s->loaded ||
            s->loaded == CONFIG_SIZE) {
            s->load_error = true;
        } else {
            s->loaded++;
            s->config_addr++;
        }
        return;
    }
    trace_bmi270_write(reg, data);
    switch (reg) {
    case CMD:
        if (data == 0xb6) {
            bmi270_reset(DEVICE(s));
        } else if (data == 0xb0) {
            fifo8_reset(&s->fifo);
            bmi270_irq(s);
        }
        return;
    case INIT_CTRL:
        if (data & 1) {
            r[INTERNAL_STATUS] = !s->load_error && s->loaded == CONFIG_SIZE
                                 ? 1 : 2;
            trace_bmi270_init_config(s->loaded, r[INTERNAL_STATUS]);
        } else {
            s->config_addr = s->loaded = 0;
            s->load_error = false;
            r[INTERNAL_STATUS] = 0;
        }
        break;
    case INIT_ADDR0:
        s->config_addr = deposit32(s->config_addr, 1, 4, data) & ~1;
        break;
    case INIT_ADDR1:
        s->config_addr = (s->config_addr & 0x1e) | (data << 5);
        break;
    default:
        if (reg < 0x2f || reg >= CMD) {
            return;
        }
    }
    if (r[reg] == data) {
        return;
    }
    before = bmi270_streams(r);
    delta = r[reg] ^ data;
    r[reg] = data;
    active = bmi270_streams(r);
    if (reg >= ACC_CONF && reg <= GYR_RANGE) {
        flags = BIT(reg - ACC_CONF);
    } else if (reg == FIFO_DOWNS) {
        flags = (delta & 0xf0 ? 1 : 0) | (delta & 0x0f ? 4 : 0);
    } else if (reg == FIFO_CONFIG1 && (delta & 0x10)) {
        fifo8_reset(&s->fifo);
    }
    s->changed = (s->changed | flags) & active;
    s->pending = (s->pending | ~before | flags) & active;
    if (reg == PWR_CTRL || reg == ACC_CONF || reg == GYR_CONF) {
        bmi270_start(s);
    }
    bmi270_irq(s);
}

static uint8_t bmi270_read(BMI270State *s, uint8_t reg)
{
    uint8_t *r = s->regs;
    uint8_t data = r[reg];

    switch (reg) {
    case EVENT:
        r[EVENT] = 0;
        break;
    case SENSORTIME:
    case SENSORTIME + 1:
    case SENSORTIME + 2:
        if (reg == SENSORTIME) {
            uint32_t ticks = bmi270_time(s);

            r[SENSORTIME] = ticks;
            r[SENSORTIME + 1] = ticks >> 8;
            r[SENSORTIME + 2] = ticks >> 16;
        }
        data = r[reg];
        break;
    case ACC_DATA ... ACC_DATA + 5:
        r[STATUS] &= ~0x80;
        bmi270_irq(s);
        break;
    case GYR_DATA ... GYR_DATA + 5:
        r[STATUS] &= ~0x40;
        bmi270_irq(s);
        break;
    case FIFO_LENGTH:
        r[FIFO_LENGTH + 1] = fifo8_num_used(&s->fifo) >> 8;
        data = fifo8_num_used(&s->fifo);
        break;
    case FIFO_DATA: {
        uint8_t frame[13];
        unsigned len;

        if (fifo8_is_empty(&s->fifo)) {
            return 0x80; /* overread marker */
        }
        /* A partial read is repeated at the start of the next SPI burst. */
        len = bmi270_frame_size(s);
        fifo8_peek_buf(&s->fifo, frame, len);
        data = frame[s->partial++];
        if (s->partial == len) {
            fifo8_drop(&s->fifo, len);
            s->fifo_bytes += len;
            s->partial = 0;
        }
        bmi270_irq(s);
        break;
    }
    case TEMPERATURE + 1:
        data = r[PWR_CTRL] & 8 ? 4 : 0x80; /* 25 C or invalid */
        break;
    }
    trace_bmi270_read(reg, data);
    return data;
}

static int bmi270_cs(SSIPeripheral *dev, bool high)
{
    BMI270State *s = BMI270(dev);

    s->phase = BMI_COMMAND;
    s->partial = 0;
    return 0;
}

static uint32_t bmi270_transfer(SSIPeripheral *dev, uint32_t value)
{
    BMI270State *s = BMI270(dev);
    uint8_t reg = s->addr;
    uint8_t result = 0;

    switch (s->phase) {
    case BMI_COMMAND:
        s->addr = value & 0x7f;
        s->phase = value & 0x80 ? BMI_DUMMY : BMI_WRITE;
        return 0;
    case BMI_DUMMY:
        s->phase = BMI_READ;
        return 0;
    case BMI_READ:
        result = bmi270_read(s, reg);
        break;
    case BMI_WRITE:
        bmi270_write(s, reg, value);
        break;
    }
    if (reg != INIT_DATA && reg != FIFO_DATA) {
        s->addr = (reg + 1) & 0x7f;
    }
    return result;
}

static void bmi270_realize(SSIPeripheral *dev, Error **errp)
{
    BMI270State *s = BMI270(dev);

    qdev_init_gpio_out(DEVICE(dev), &s->int1, 1);
    s->mg[2] = 1000;
    fifo8_create(&s->fifo, 2048);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bmi270_tick, s);
}

static void bmi270_finalize(Object *obj)
{
    BMI270State *s = BMI270(obj);

    timer_free(s->timer);
    fifo8_destroy(&s->fifo);
}

static int bmi270_post_load(void *opaque, int version)
{
    BMI270State *s = opaque;

    if (s->addr >= sizeof(s->regs) || s->phase > BMI_WRITE ||
        s->loaded > CONFIG_SIZE) {
        return -EINVAL;
    }
    bmi270_irq(s);
    return 0;
}

static const VMStateDescription vmstate_bmi270 = {
    .name = TYPE_BMI270,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = bmi270_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, BMI270State),
        VMSTATE_UINT8_ARRAY(regs, BMI270State, 128),
        VMSTATE_UINT8(phase, BMI270State),
        VMSTATE_UINT8(addr, BMI270State),
        VMSTATE_UINT16(config_addr, BMI270State),
        VMSTATE_UINT16(loaded, BMI270State),
        VMSTATE_BOOL(load_error, BMI270State),
        VMSTATE_INT64(start_ns, BMI270State),
        VMSTATE_FIFO8(fifo, BMI270State),
        VMSTATE_TIMER_PTR(timer, BMI270State),
        VMSTATE_INT64(next_acc, BMI270State),
        VMSTATE_INT64(next_gyr, BMI270State),
        VMSTATE_UINT8(acc_ticks, BMI270State),
        VMSTATE_UINT8(gyr_ticks, BMI270State),
        VMSTATE_UINT8(pending, BMI270State),
        VMSTATE_UINT8(changed, BMI270State),
        VMSTATE_UINT8(partial, BMI270State),
        VMSTATE_INT32_ARRAY(mg, BMI270State, 3),
        VMSTATE_INT32_ARRAY(mdps, BMI270State, 3),
        VMSTATE_UINT64(accel_samples, BMI270State),
        VMSTATE_UINT64(gyro_samples, BMI270State),
        VMSTATE_UINT64(fifo_bytes, BMI270State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property bmi270_props[] = {
    DEFINE_PROP_UINT8("chip-id", BMI270State, chip_id, 0x24),
};

static void bmi270_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->cs_polarity = SSI_CS_LOW;
    sc->set_cs = bmi270_cs;
    sc->transfer = bmi270_transfer;
    sc->realize = bmi270_realize;
    device_class_set_props(dc, bmi270_props);
    dc->vmsd = &vmstate_bmi270;
    device_class_set_legacy_reset(dc, bmi270_reset);
}

static const TypeInfo bmi270_info = {
    .name = TYPE_BMI270,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(BMI270State),
    .instance_finalize = bmi270_finalize,
    .class_init = bmi270_class_init,
};

static void bmi270_register_types(void)
{
    type_register_static(&bmi270_info);
}

type_init(bmi270_register_types)
