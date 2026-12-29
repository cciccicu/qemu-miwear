/*
 * TDK ICM-42607-P, four-wire SPI. Register and FIFO layout per the
 * ICM-426xx rev A register map. Models the direct and FIFO paths in use
 * by the Vela sensor hub. INT2, APEX, self-test and FSYNC are not wired.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "hw/core/irq.h"
#include "hw/sensor/bes-imu.h"
#include "hw/sensor/icm42607p.h"
#include "migration/vmstate.h"
#include "trace.h"

#define MCLK_RDY          0x00
#define SIGNAL_PATH_RESET 0x02
#define INT_CONFIG        0x06
#define TEMP_DATA         0x09
#define ACCEL_DATA        0x0b
#define GYRO_DATA         0x11
#define PWR_MGMT0         0x1f
#define GYRO_CONFIG0      0x20
#define ACCEL_CONFIG0     0x21
#define FIFO_CONFIG1      0x28
#define FIFO_CONFIG2      0x29
#define FIFO_CONFIG3      0x2a
#define INT_SOURCE0       0x2b
#define FIFO_LOST_PKT     0x2f
#define INTF_CONFIG0      0x35
#define INT_STATUS_DRDY   0x39
#define INT_STATUS        0x3a
#define FIFO_COUNT        0x3d
#define FIFO_DATA         0x3f
#define WHO_AM_I          0x75
#define BLK_SEL_W         0x79
#define MADDR_W           0x7a
#define M_W               0x7b
#define BLK_SEL_R         0x7c
#define MADDR_R           0x7d
#define M_R               0x7e

/* MREG1 */
#define TMST_CONFIG1      0x00
#define FIFO_CONFIG5      0x01
#define FIFO_CONFIG6      0x02

#define IRQ_RESET_DONE    BIT(4)
#define IRQ_DATA_READY    BIT(3)
#define IRQ_THRESHOLD     BIT(2)
#define IRQ_FULL          BIT(1)

#define FIFO_BYPASS       BIT(0)
#define FIFO_STOP_ON_FULL BIT(1)
#define FIFO_ACCEL        BIT(0)
#define FIFO_GYRO         BIT(1)
#define FIFO_HIRES        BIT(3)
#define FIFO_RESUME       BIT(4)
#define FIFO_GE           BIT(5)
#define DATA_BE           BIT(4)
#define COUNT_BE          BIT(5)
#define COUNT_RECORDS     BIT(6)
#define HEADER_EMPTY      BIT(7)
#define HEADER_ACCEL      BIT(6)
#define HEADER_GYRO       BIT(5)
#define HEADER_HIRES      BIT(4)
#define HEADER_TMST       BIT(3)

OBJECT_DECLARE_SIMPLE_TYPE(ICM42607PState, ICM42607P)

struct ICM42607PState {
    BesImuState imu;
    qemu_irq int1;
    uint8_t regs[128];
    uint8_t mreg1[256], mreg2[256], mreg3[256];
    bool command, reading;
    uint8_t addr;
    Fifo8 fifo;
    uint16_t records, lost;
    uint8_t partial;
    QEMUTimer *timer;
    int64_t next_acc, next_gyr;
};

static void icm_irq(ICM42607PState *s, bool event)
{
    uint8_t *r = s->regs;
    bool high = r[INT_CONFIG] & BIT(0);
    uint8_t status = r[INT_STATUS] |
                     (r[INT_STATUS_DRDY] ? IRQ_DATA_READY : 0);
    bool active = r[INT_SOURCE0] & status;

    if (r[INT_CONFIG] & BIT(2)) {
        qemu_set_irq(s->int1, active ? high : !high);
    } else {
        /* GPIO captures the edge even for a pulse shorter than one ODR. */
        if (event && active) {
            qemu_set_irq(s->int1, high);
        }
        qemu_set_irq(s->int1, !high);
    }
}

static void icm_flush(ICM42607PState *s)
{
    fifo8_reset(&s->fifo);
    s->records = s->partial = s->lost = 0;
    s->regs[INT_STATUS] &= ~(IRQ_FULL | IRQ_THRESHOLD);
    icm_irq(s, false);
}

static void icm_reset(DeviceState *dev)
{
    ICM42607PState *s = ICM42607P(dev);

    timer_del(s->timer);
    s->next_acc = s->next_gyr = INT64_MAX;
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->mreg1, 0, sizeof(s->mreg1));
    memset(s->mreg2, 0, sizeof(s->mreg2));
    memset(s->mreg3, 0, sizeof(s->mreg3));
    s->regs[WHO_AM_I] = 0x60;
    s->regs[INT_STATUS] = IRQ_RESET_DONE;
    s->regs[GYRO_CONFIG0] = s->regs[ACCEL_CONFIG0] = 6;
    s->regs[FIFO_CONFIG1] = FIFO_BYPASS;
    s->mreg1[FIFO_CONFIG5] = FIFO_GE;
    s->command = true;
    s->addr = 0;
    icm_flush(s);
}

static void icm_store(uint8_t *dst, uint16_t val, bool be)
{
    if (be) {
        stw_be_p(dst, val);
    } else {
        stw_le_p(dst, val);
    }
}

static void icm_convert(uint8_t *dst, const int32_t v[3], int fs, bool be)
{
    for (unsigned i = 0; i < 3; i++) {
        int scaled = (int64_t)v[i] * 32768 / fs;

        /* -32768 marks an unavailable sample. */
        icm_store(dst + i * 2, CLAMP(scaled, -32767, 32767), be);
    }
}

static unsigned icm_packet_size(uint8_t header)
{
    if (header & HEADER_HIRES) {
        return 20;
    }
    return (header & HEADER_ACCEL) && (header & HEADER_GYRO) ? 16 : 8;
}

static unsigned icm_count(ICM42607PState *s)
{
    return s->regs[INTF_CONFIG0] & COUNT_RECORDS ?
           s->records : fifo8_num_used(&s->fifo);
}

static void icm_queue(ICM42607PState *s, bool accel, bool gyro, int64_t now)
{
    uint8_t *r = s->regs;
    uint8_t config = s->mreg1[FIFO_CONFIG5];
    unsigned watermark = r[FIFO_CONFIG2] | ((r[FIFO_CONFIG3] & 0x0f) << 8);
    bool be = r[INTF_CONFIG0] & DATA_BE;
    bool hires = config & FIFO_HIRES;
    uint8_t packet[20] = { 0 };
    unsigned len;

    accel &= (config & FIFO_ACCEL) != 0;
    gyro &= (config & FIFO_GYRO) != 0;
    if ((!accel && !gyro) || (r[FIFO_CONFIG1] & FIFO_BYPASS)) {
        return;
    }
    if (accel) {
        packet[0] |= HEADER_ACCEL;
        memcpy(packet + 1, r + ACCEL_DATA, 6);
    }
    if (gyro) {
        packet[0] |= HEADER_GYRO;
        memcpy(packet + ((accel || hires) ? 7 : 1), r + GYRO_DATA, 6);
    }
    if (hires) {
        packet[0] |= HEADER_HIRES;
    }
    if (hires || (accel && gyro)) {
        unsigned tick = s->mreg1[TMST_CONFIG1] & BIT(3) ? 16000 : 1000;

        /* Nominal 25 C (zero). Fine bits are zero at 16-bit precision. */
        if (s->mreg1[TMST_CONFIG1] & BIT(0)) {
            packet[0] |= HEADER_TMST;
            icm_store(packet + (hires ? 15 : 14), now / tick, be);
        }
    }
    len = icm_packet_size(packet[0]);
    while (fifo8_num_free(&s->fifo) < len) {
        r[INT_STATUS] |= IRQ_FULL;
        if (s->lost != UINT16_MAX) {
            s->lost++;
        }
        if (r[FIFO_CONFIG1] & FIFO_STOP_ON_FULL) {
            return;
        }
        fifo8_drop(&s->fifo, icm_packet_size(fifo8_peek(&s->fifo)));
        s->records--;
        s->partial = 0;
    }
    fifo8_push_all(&s->fifo, packet, len);
    s->records++;
    if (watermark && (icm_count(s) == watermark ||
        ((config & FIFO_GE) && icm_count(s) > watermark))) {
        r[INT_STATUS] |= IRQ_THRESHOLD;
    }
    trace_icm42607p_queue(packet[0], s->records, fifo8_num_used(&s->fifo));
}

static int64_t icm_next(uint8_t cfg, bool enabled, int max_odr, int64_t now)
{
    int code = cfg & 0xf;

    /* 5..15 = 1600 Hz through 1.5625 Hz, halved at each step. */
    return enabled && code >= 5 && code <= max_odr ?
           now + (INT64_C(625000) << (code - 5)) : INT64_MAX;
}

static void icm_schedule(ICM42607PState *s)
{
    int64_t due = MIN(s->next_acc, s->next_gyr);

    if (due == INT64_MAX) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, due);
    }
}

static void icm_tick(void *opaque)
{
    ICM42607PState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint8_t *r = s->regs;
    bool accel = s->next_acc <= now, gyro = s->next_gyr <= now;
    bool be = r[INTF_CONFIG0] & DATA_BE;

    if (accel) {
        uint8_t cfg = r[ACCEL_CONFIG0];
        icm_convert(r + ACCEL_DATA, s->imu.mg, 16000 >> ((cfg >> 5) & 3), be);
        s->imu.accel_samples++;
        s->next_acc = icm_next(cfg, true, 15, now);
    }
    if (gyro) {
        uint8_t cfg = r[GYRO_CONFIG0];
        icm_convert(r + GYRO_DATA, s->imu.mdps, 2000000 >> ((cfg >> 5) & 3), be);
        s->imu.gyro_samples++;
        s->next_gyr = icm_next(cfg, true, 12, now);
    }
    r[INT_STATUS_DRDY] = 1;
    icm_queue(s, accel, gyro, now);
    icm_irq(s, true);
    icm_schedule(s);
}

static uint8_t *icm_block(ICM42607PState *s, uint8_t block)
{
    switch (block) {
    case 0x00:
        return s->mreg1;
    case 0x28:
        return s->mreg2;
    case 0x50:
        return s->mreg3;
    default:
        return NULL;
    }
}

static uint8_t icm_read(ICM42607PState *s, uint8_t reg)
{
    uint8_t *r = s->regs;
    uint8_t data;

    switch (reg) {
    case MCLK_RDY:
        return r[PWR_MGMT0] & 0x1f ? BIT(3) : 0;
    case M_R: {
        uint8_t *block = icm_block(s, r[BLK_SEL_R]);
        return block ? block[r[MADDR_R]++] : 0;
    }
    case INT_STATUS_DRDY:
    case INT_STATUS:
        data = r[reg];
        r[reg] = 0;
        icm_irq(s, false);
        return data;
    case FIFO_COUNT:
        icm_store(r + reg, icm_count(s), r[INTF_CONFIG0] & COUNT_BE);
        break;
    case FIFO_LOST_PKT:
        icm_store(r + reg, s->lost, r[INTF_CONFIG0] & COUNT_BE);
        break;
    case FIFO_DATA: {
        uint8_t packet[20];
        unsigned len;

        if (fifo8_is_empty(&s->fifo)) {
            return (s->mreg1[FIFO_CONFIG6] & BIT(4)) ? 0 : HEADER_EMPTY;
        }
        len = icm_packet_size(fifo8_peek(&s->fifo));
        fifo8_peek_buf(&s->fifo, packet, len);
        data = packet[s->partial++];
        if (s->partial == len) {
            fifo8_drop(&s->fifo, len);
            s->imu.fifo_bytes += len;
            s->records--;
            s->partial = 0;
        }
        return data;
    }
    }
    return r[reg];
}

static void icm_write(ICM42607PState *s, uint8_t reg, uint8_t value)
{
    uint8_t *r = s->regs;

    switch (reg) {
    case SIGNAL_PATH_RESET:
        if (value & BIT(4)) {
            icm_reset(DEVICE(s));
        } else if (value & BIT(2)) {
            icm_flush(s);
        }
        return; /* self-clearing */
    case M_W: {
        uint8_t *block = icm_block(s, r[BLK_SEL_W]);
        if (block) {
            block[r[MADDR_W]++] = value;
        }
        return;
    }
    case MCLK_RDY:
    case WHO_AM_I:
    case TEMP_DATA ... GYRO_DATA + 5:
    case INT_STATUS_DRDY ... FIFO_DATA:
        return;
    case PWR_MGMT0:
    case GYRO_CONFIG0:
    case ACCEL_CONFIG0: {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        uint8_t change = r[reg] ^ value;

        r[reg] = value;
        if (reg == ACCEL_CONFIG0 || (reg == PWR_MGMT0 && (change & 3))) {
            s->next_acc = icm_next(r[ACCEL_CONFIG0], r[PWR_MGMT0] & 2, 15, now);
        }
        if (reg == GYRO_CONFIG0 || (reg == PWR_MGMT0 && (change & 12))) {
            s->next_gyr = icm_next(r[GYRO_CONFIG0],
                                   (r[PWR_MGMT0] & 12) == 12, 12, now);
        }
        icm_schedule(s);
        return;
    }
    }
    r[reg] = value;
    if (reg == INT_SOURCE0 || reg == INT_CONFIG) {
        icm_irq(s, false);
    }
}

static int icm_cs(SSIPeripheral *dev, bool high)
{
    ICM42607PState *s = ICM42607P(dev);

    s->command = true;
    if (!(s->mreg1[FIFO_CONFIG5] & FIFO_RESUME)) {
        s->partial = 0;
    }
    return 0;
}

static uint32_t icm_transfer(SSIPeripheral *dev, uint32_t value)
{
    ICM42607PState *s = ICM42607P(dev);
    uint8_t reg = s->addr;

    if (s->command) {
        s->command = false;
        s->addr = value & 0x7f;
        s->reading = value & 0x80;
        return 0;
    }
    if (reg != FIFO_DATA && reg != M_R && reg != M_W) {
        s->addr = (reg + 1) & 0x7f;
    }
    if (s->reading) {
        return icm_read(s, reg);
    }
    icm_write(s, reg, value);
    return 0;
}

static void icm_realize(SSIPeripheral *dev, Error **errp)
{
    ICM42607PState *s = ICM42607P(dev);

    qdev_init_gpio_out(DEVICE(dev), &s->int1, 1);
    fifo8_create(&s->fifo, 2048);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, icm_tick, s);
}

static void icm_finalize(Object *obj)
{
    ICM42607PState *s = ICM42607P(obj);

    timer_free(s->timer);
    fifo8_destroy(&s->fifo);
}

static int icm_post_load(void *opaque, int version)
{
    ICM42607PState *s = opaque;
    uint8_t packets[2048];
    unsigned bytes = fifo8_peek_buf(&s->fifo, packets, sizeof(packets));
    unsigned i = 0, count = 0;

    if (s->addr >= sizeof(s->regs) ||
        (s->partial && (!bytes || s->partial >= icm_packet_size(packets[0])))) {
        return -EINVAL;
    }
    while (i < bytes) {
        i += icm_packet_size(packets[i]);
        count++;
    }
    if (i != bytes || count != s->records) {
        return -EINVAL;
    }
    icm_irq(s, false);
    return 0;
}

static const VMStateDescription vmstate_icm = {
    .name = TYPE_ICM42607P,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = icm_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(imu.parent_obj, ICM42607PState),
        VMSTATE_BES_IMU_INPUT(imu, ICM42607PState),
        VMSTATE_UINT8_ARRAY(regs, ICM42607PState, 128),
        VMSTATE_UINT8_ARRAY(mreg1, ICM42607PState, 256),
        VMSTATE_UINT8_ARRAY(mreg2, ICM42607PState, 256),
        VMSTATE_UINT8_ARRAY(mreg3, ICM42607PState, 256),
        VMSTATE_BOOL(command, ICM42607PState),
        VMSTATE_BOOL(reading, ICM42607PState),
        VMSTATE_UINT8(addr, ICM42607PState),
        VMSTATE_FIFO8(fifo, ICM42607PState),
        VMSTATE_UINT16(records, ICM42607PState),
        VMSTATE_UINT16(lost, ICM42607PState),
        VMSTATE_UINT8(partial, ICM42607PState),
        VMSTATE_TIMER_PTR(timer, ICM42607PState),
        VMSTATE_INT64(next_acc, ICM42607PState),
        VMSTATE_INT64(next_gyr, ICM42607PState),
        VMSTATE_END_OF_LIST()
    },
};

static void icm_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->cs_polarity = SSI_CS_LOW;
    sc->set_cs = icm_cs;
    sc->transfer = icm_transfer;
    sc->realize = icm_realize;
    dc->vmsd = &vmstate_icm;
    device_class_set_legacy_reset(dc, icm_reset);
}

static const TypeInfo icm_types[] = {
    {
        .name = TYPE_ICM42607P,
        .parent = TYPE_BES_IMU,
        .instance_size = sizeof(ICM42607PState),
        .instance_finalize = icm_finalize,
        .class_init = icm_class_init,
    },
};

DEFINE_TYPES(icm_types)
