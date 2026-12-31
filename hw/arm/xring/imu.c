/*
 * Sensor processor SPI inertial sensors. Host-independent register model.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "t1.h"
#include "hw/sensor/bmi270-fifo.h"
#include "hw/sensor/icm42607p-regs.h"

#define ICM_INT1 48
#define BMI_INT_GPIO 48
#define BMI_INT_PORT 0

static void fifo_clear(XRingIMU *m)
{
    m->head = m->used = m->records = m->partial = 0;
    m->skipped = 0;
    m->skip_header = false;
}

static void fifo_append(XRingIMU *m, const uint8_t *packet, unsigned bytes)
{
    if (m->used + bytes > sizeof(m->fifo)) {
        m->dropped++;
        return;
    }
    for (unsigned i = 0; i < bytes; i++) {
        m->fifo[(m->head + m->used++) % sizeof(m->fifo)] = packet[i];
    }
}

static void icm_pop(XRingIMU *m, unsigned len)
{
    m->head = (m->head + len) % sizeof(m->fifo);
    m->used -= len;
    m->records--;
    m->partial = 0;
}

static uint8_t icm_fifo_byte(XRingIMU *m)
{
    unsigned len;
    uint8_t byte;

    if (!m->used) {
        return (m->bank[FIFO_CONFIG6] & BIT(4)) ? 0 : HEADER_EMPTY;
    }
    len = icm_packet_size(m->fifo[m->head]);
    byte = m->fifo[(m->head + m->partial++) % sizeof(m->fifo)];
    if (m->partial == len) {
        icm_pop(m, len);
        m->drained += len;
    }
    return byte;
}

static void imu_store(uint8_t *p, int value, bool big)
{
    value = CLAMP(value, INT16_MIN + 1, INT16_MAX);
    if (big) {
        stw_be_p(p, value);
    } else {
        stw_le_p(p, value);
    }
}

/* FS_SEL divides the 2000 dps range by powers of two on both parts. */
static void gyro_sample(XRingIMU *m, uint8_t *data, unsigned fs, bool big)
{
    int32_t range = 2000000 >> fs;

    for (int i = 0; i < 3; i++) {
        int64_t scaled = (int64_t)m->omega[i] * 32768;

        imu_store(data + 2 * i, scaled / range, big);
    }
    m->gyro_samples++;
}

static unsigned icm_count(XRingIMU *m)
{
    return m->regs[INTF_CONFIG0] & COUNT_RECORDS ? m->records : m->used;
}

static void icm_sample(XRingState *s)
{
    XRingIMU *m = &s->sensor.imu;
    uint8_t *r = m->regs;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool accel = m->next_acc <= now, gyro = m->next_gyr <= now;
    bool big = r[INTF_CONFIG0] & DATA_BE;
    unsigned watermark = r[FIFO_CONFIG2] | ((r[FIFO_CONFIG3] & 15) << 8);
    uint8_t data[20] = { 0 };
    unsigned size;

    if (accel) {
        uint8_t cfg = r[ACCEL_CONFIG0];

        icm_convert(r + ACCEL_DATA, m->gravity, 16000 >> ((cfg >> 5) & 3), big);
        m->next_acc = icm_next(cfg, true, 15, now);
        m->samples++;
    }
    if (gyro) {
        uint8_t cfg = r[GYRO_CONFIG0];

        icm_convert(r + GYRO_DATA, m->omega, 2000000 >> ((cfg >> 5) & 3), big);
        m->next_gyr = icm_next(cfg, true, 12, now);
        m->gyro_samples++;
    }
    r[INT_STATUS_DRDY] = 1;
    size = icm_packet(r, m->bank, accel, gyro, now, data);
    if (!size) {
        return;
    }
    while (m->used + size > sizeof(m->fifo)) {
        m->dropped++;
        r[INT_STATUS] |= IRQ_FULL;
        if (r[FIFO_CONFIG1] & FIFO_STOP_ON_FULL) {
            goto irq;
        }
        icm_pop(m, icm_packet_size(m->fifo[m->head]));
    }
    fifo_append(m, data, size);
    m->records++;
    if (watermark && (icm_count(m) == watermark ||
        ((m->bank[FIFO_CONFIG5] & FIFO_GE) && icm_count(m) > watermark))) {
        r[INT_STATUS] |= IRQ_THRESHOLD;
    }
irq:
    if (r[INT_SOURCE0] & r[INT_STATUS] & (IRQ_THRESHOLD | IRQ_FULL)) {
        xring_gpio_set(s, ICM_INT1, true);
    }
}

/* BMI270. DATAX/Y/Z, FIFO and sensor time share a 25.6 kHz timebase. */
static uint32_t bmi_time(void)
{
    return muldiv64(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL), 16, 625);
}

static void bmi_irq(XRingState *s)
{
    XRingIMU *m = &s->sensor.imu;
    const uint8_t *r = m->regs;
    uint8_t io = r[0x53 + BMI_INT_PORT];
    uint8_t map = r[0x58] >> (4 * BMI_INT_PORT);
    uint8_t status = (r[0x1d] & 3) | ((r[0x1d] & 0xc0) ? BIT(2) : 0);
    bool active = map & status;
    bool high = io & BIT(1);

    if (io & BIT(3)) {
        xring_gpio_set(s, BMI_INT_GPIO, active == high);
    }
}

static unsigned bmi_rate(const uint8_t *r, bool gyro)
{
    uint8_t mask = gyro ? BIT(1) : BIT(2);
    unsigned rate = r[gyro ? 0x42 : 0x40] & 15;

    return (r[0x7d] & mask) && rate <= 13 ? rate : 0;
}

/* BST-BMI270-DS000-08 section 4.7.3: a common time grid. */
static bool bmi_due(uint32_t phase, unsigned highest, unsigned rate,
                    unsigned down)
{
    return rate && !(phase & (BIT(highest - rate + down) - 1));
}

/*
 * BMI270 FIFO input configuration (BST-BMI270-DS000-08, section 4.7).
 * Schedule a control frame even for a newly enabled source, in which
 * case its two change flags are both zero. A decimated stream can have
 * its first sample later than the other, so track the sources separately.
 */
#define BMI_ACC_FLAGS 0x03
#define BMI_GYR_FLAGS 0x0c

static uint8_t bmi_streams(const uint8_t *r)
{
    uint8_t mask = 0;

    if (r[0x49] & BIT(4)) {
        if ((r[0x49] & BIT(6)) && (r[0x7d] & BIT(2))) {
            mask |= BMI_ACC_FLAGS;
        }
        if ((r[0x49] & BIT(7)) && (r[0x7d] & BIT(1))) {
            mask |= BMI_GYR_FLAGS;
        }
    }
    return mask;
}

static void bmi_config_write(XRingIMU *m, unsigned addr, uint8_t val)
{
    uint8_t before = bmi_streams(m->regs);
    uint8_t diff = m->regs[addr] ^ val;
    uint8_t active, flags = 0;

    m->regs[addr] = val;
    active = bmi_streams(m->regs);
    if (diff && addr >= 0x40 && addr <= 0x43) {
        flags = BIT(addr - 0x40);
    } else if (addr == 0x45) {
        flags = (diff & 0xf0 ? BIT(0) : 0) | (diff & 0x0f ? BIT(2) : 0);
    }
    m->config_changed = (m->config_changed | flags) & active;
    m->config_pending = (m->config_pending | ~before | flags) & active;
}

static unsigned bmi_frame_size(const XRingIMU *m)
{
    return bmi270_fifo_size(m->regs[0x49], m->regs[0x7d], m->fifo[m->head]);
}

static void bmi_lost_sample(XRingIMU *m)
{
    m->dropped++;
    if ((m->regs[0x49] & BIT(4)) && m->skipped < UINT8_MAX) {
        m->skipped++;
    }
}

/*
 * A skip frame is synthesized on read and counts toward FIFO_LENGTH
 * but occupies no SRAM. Never advance the read pointer mid-burst.
 */
static bool bmi_reserve(XRingState *s, unsigned needed)
{
    XRingIMU *m = &s->sensor.imu;
    bool reading = m->command == (BIT(7) | 0x26) &&
                   s->sensor.ssi[XRING_IMU_SSI].frame > 2;

    while (m->used + needed > sizeof(m->fifo)) {
        unsigned n = bmi_frame_size(m);

        if (!(m->regs[0x48] & BIT(0)) && reading) {
            m->regs[0x02] |= BIT(6);
        }
        if ((m->regs[0x48] & BIT(0)) || reading || !n || n > m->used) {
            bmi_lost_sample(m);
            return false;
        }
        if (n != 5) { /* discarded data, not a control frame */
            bmi_lost_sample(m);
        }
        m->head = (m->head + n) % sizeof(m->fifo);
        m->used -= n;
    }
    return true;
}

static void bmi_queue_sample(XRingState *s, const uint8_t *data, unsigned size,
                             bool accel, bool gyro)
{
    XRingIMU *m = &s->sensor.imu;
    uint8_t selected = (accel ? BMI_ACC_FLAGS : 0) |
                       (gyro ? BMI_GYR_FLAGS : 0);
    bool changed = m->config_pending & selected;
    uint8_t config[5] = { 0x48, m->config_changed & selected };

    if (!bmi_reserve(s, size + (changed ? sizeof(config) : 0))) {
        return;
    }
    if (changed) {
        uint32_t stamp = bmi_time();

        stw_le_p(config + 2, stamp);
        config[4] = stamp >> 16;
        fifo_append(m, config, sizeof(config));
        m->config_changed &= ~selected;
        m->config_pending &= ~selected;
        m->config_frames++;
    }
    fifo_append(m, data, size);
}

static unsigned bmi_level(const XRingIMU *m)
{
    return m->used + (m->skipped ? 2 : 0);
}

static uint8_t bmi_fifo_flags(const XRingIMU *m)
{
    unsigned mark = lduw_le_p(m->regs + 0x46) & 0x1fff;
    unsigned max_frame = ctpop8(m->regs[0x49] & 0xc0) * 6 +
                         !!(m->regs[0x49] & BIT(4));
    uint8_t flags = m->used + 2 * max_frame > sizeof(m->fifo) ? BIT(0) : 0;

    if (mark && bmi_level(m) >= mark) {
        flags |= BIT(1);
    }
    return flags;
}

static void bmi_sample(XRingState *s)
{
    XRingIMU *m = &s->sensor.imu;
    uint8_t *r = m->regs;
    unsigned a = bmi_rate(r, false), g = bmi_rate(r, true);
    unsigned highest = MAX(a, g);
    uint32_t phase = ++m->phase;
    bool accel = bmi_due(phase, highest, a, 0);
    bool gyro = bmi_due(phase, highest, g, 0);
    bool fifo_acc = (r[0x49] & BIT(6)) &&
                    bmi_due(phase, highest, a, (r[0x45] >> 4) & 7);
    bool fifo_gyr = (r[0x49] & BIT(7)) &&
                    bmi_due(phase, highest, g, r[0x45] & 7);
    int scale = 16384 >> (r[0x41] & 3);
    uint8_t data[13] = { 0x80 };
    unsigned size = (r[0x49] & BIT(4)) ? 1 : 0;

    if (accel) {
        for (int i = 0; i < 3; i++) {
            imu_store(r + 0x0c + i * 2, m->gravity[i] * scale / 1000, false);
        }
        m->samples++;
    }
    if (gyro) {
        gyro_sample(m, r + 0x12, MIN(r[0x43] & 7, 4), false);
        r[3] |= BIT(6);
        r[0x1d] |= BIT(6);
    }
    if (accel) {
        r[3] |= BIT(7);
        r[0x1d] |= BIT(7);
    }
    if (!size && (fifo_gyr || fifo_acc)) {
        /* Headerless mode uses fixed-size samples. */
        unsigned axes = bmi270_fifo_axes(r[0x49], r[0x7d]);

        fifo_gyr = axes & BIT(7);
        fifo_acc = axes & BIT(6);
    }
    if (fifo_gyr) {
        if (size) {
            data[0] |= BIT(3);
        }
        memcpy(data + size, r + 0x12, 6);
        size += 6;
    }
    if (fifo_acc) {
        if (r[0x49] & BIT(4)) {
            data[0] |= BIT(2);
        }
        memcpy(data + size, r + 0x0c, 6);
        size += 6;
    }
    if (size >= 6) {
        bmi_queue_sample(s, data, size, fifo_acc, fifo_gyr);
        r[0x1d] |= bmi_fifo_flags(m);
    }
    bmi_irq(s);
}

/*
 * A partial frame must be repeated, including its header, at the start
 * of the next SPI burst (4.7.2). Only commit complete frames.
 */
static uint8_t bmi_fifo_byte(XRingIMU *m)
{
    unsigned size = bmi_frame_size(m);
    uint8_t value = m->fifo[(m->head + m->partial) % sizeof(m->fifo)];

    if (!size || size > m->used) {
        /* Incomplete data after an unsupported configuration change. */
        fifo_clear(m);
        m->regs[0x02] |= BIT(6);
        return 0x80;
    }
    if (++m->partial >= size) {
        m->head = (m->head + size) % sizeof(m->fifo);
        m->used -= size;
        m->drained += size;
        m->partial = 0;
    }
    return value;
}

static uint8_t bmi_read(XRingIMU *m, unsigned addr, uint32_t offset)
{
    uint8_t *r = m->regs;
    uint8_t val;
    uint32_t stamp;

    switch (addr) {
    case 0x02:
        val = r[addr];
        r[addr] &= ~BIT(6);
        return val;
    case 0x41:
        m->range_reads++;
        break;
    case 0x11:
        r[3] &= ~BIT(7);
        break;
    case 0x17:
        m->gyro_data_reads++;
        r[3] &= ~BIT(6);
        break;
    case 0x18:
        stamp = bmi_time();
        stw_le_p(r + 0x18, stamp);
        r[0x1a] = stamp >> 16;
        break;
    case 0x1d:
        val = r[addr];
        r[addr] = bmi_fifo_flags(m);
        return val;
    case 0x24:
        stw_le_p(r + 0x24, bmi_level(m));
        break;
    case 0x26:
        if (!offset) {
            m->partial = m->tail_pos = 0;
            m->skip_header = m->skipped != 0;
            if (m->skip_header) {
                return 0x40;
            }
        } else if (m->skip_header) {
            val = m->skipped;
            m->skipped = 0;
            m->skip_header = false;
            m->drained += 2;
            return val;
        }
        if (m->used) {
            return bmi_fifo_byte(m);
        }
        /*
         * Header mode can append a time frame after the last data
         * packet. These bytes are excluded from FIFO_LENGTH.
         */
        if ((r[0x49] & BIT(4)) && (r[0x48] & BIT(1)) && m->tail_pos < 4) {
            if (!m->tail_pos) {
                m->tail_time = bmi_time();
                m->tail_pos = 1;
                return 0x44;
            }
            return m->tail_time >> (8 * (m->tail_pos++ - 1));
        }
        if (!(r[0x49] & BIT(4))) {
            return (m->tail_pos++ & 1) ? 0x80 : 0;
        }
        return 0x80;
    }
    return r[addr];
}

static int64_t bmi_period(const uint8_t *r)
{
    unsigned rate = MAX(bmi_rate(r, false), bmi_rate(r, true));

    return rate ? 1280000000LL >> (rate - 1) : 0;
}

static void imu_schedule(XRingState *s)
{
    XRingIMU *m = &s->sensor.imu;
    QEMUTimer *timer = &s->sensor.sample;
    int64_t due;

    if (s->board->bmi270) {
        int64_t period = bmi_period(m->regs);

        due = period ? qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period
                     : INT64_MAX;
    } else {
        due = MIN(m->next_acc, m->next_gyr);
    }
    if (due != INT64_MAX) {
        timer_mod(timer, due);
    } else {
        timer_del(timer);
        if (!s->board->bmi270) {
            xring_gpio_set(s, ICM_INT1, false);
        }
    }
}

static void imu_tick(void *opaque)
{
    XRingState *s = opaque;

    if (s->board->bmi270) {
        bmi_sample(s);
    } else {
        icm_sample(s);
    }
    imu_schedule(s);
}

enum {
    ACCEL_MG,
    RATE_MDPS,
    FIELD_NT,
    N_VECTORS,
};

typedef struct MotionInput {
    const char *name;
    unsigned first, count;
} MotionInput;

/*
 * Validate every axis before changing any device. A combined input
 * describes one instant, even when the sensors have different ODRs.
 * Never schedule a sample or a wake-up on behalf of the guest.
 */
static void motion_set(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    static const int32_t limits[N_VECTORS] = { 16000, 2000000, 4912000 };
    const MotionInput *input = opaque;
    XRingState *s = XRING_MACHINE(obj);
    XRingIMU *m = &s->sensor.imu;
    g_autoptr(int32List) values = NULL;
    int32List *p;
    int32_t data[N_VECTORS][3];
    unsigned end = input->first + input->count;

    if (!visit_type_int32List(v, name, &values, errp)) {
        return;
    }
    p = values;
    for (unsigned i = input->first; i < end; i++) {
        for (unsigned axis = 0; axis < 3; axis++) {
            if (!p || p->value < -limits[i] || p->value > limits[i]) {
                error_setg(errp, "%s: missing or out-of-range axis "
                           "(vector %u, limit %d)", name, i, limits[i]);
                return;
            }
            data[i][axis] = p->value;
            p = p->next;
        }
    }
    if (p) {
        error_setg(errp, "%s expects %u values", name, 3 * input->count);
        return;
    }
    if (input->first == ACCEL_MG) {
        memcpy(m->gravity, data[ACCEL_MG], sizeof(m->gravity));
    }
    if (input->first <= RATE_MDPS && end > RATE_MDPS) {
        memcpy(m->omega, data[RATE_MDPS], sizeof(m->omega));
    }
    if (end > FIELD_NT) {
        xring_mag_field(s, data[FIELD_NT]);
    }
}

void xring_imu_init(XRingState *s)
{
    static MotionInput inputs[] = {
        { "acceleration-mg", ACCEL_MG, 1 },
        { "angular-rate-mdps", RATE_MDPS, 1 },
        { "magnetic-nt", FIELD_NT, 1 },
        { "motion-sample", ACCEL_MG, N_VECTORS },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(inputs); i++) {
        object_property_add(OBJECT(s), inputs[i].name, "int32List", NULL,
                            motion_set, NULL, &inputs[i]);
    }
    timer_init_ns(&s->sensor.sample, QEMU_CLOCK_VIRTUAL, imu_tick, s);
}

static void icm_reset(XRingIMU *m)
{
    fifo_clear(m);
    memset(m->regs, 0, sizeof(m->regs));
    m->next_acc = m->next_gyr = INT64_MAX;
    memset(m->bank, 0, sizeof(m->bank));
    m->bank[FIFO_CONFIG5] = FIFO_GE;
    m->regs[0x01] = 4;
    m->regs[0x20] = m->regs[0x21] = 6;
    m->regs[0x28] = 1;
    m->regs[0x3a] = BIT(4); /* reset done */
    m->regs[0x75] = 0x60;   /* ICM-42607-P */
}

static void bmi_reset(XRingIMU *m)
{
    fifo_clear(m);
    memset(m->regs, 0, sizeof(m->regs));
    m->regs[0] = 0x24;
    m->regs[3] = BIT(4);
    m->regs[0x40] = 0xa8;
    m->regs[0x41] = 2;
    m->regs[0x42] = 0xa9;
    m->regs[0x45] = 0x88; /* filtered inputs, no decimation */
    m->regs[0x48] = 2;
    m->regs[0x49] = 0x10;
    m->regs[0x7c] = 3;
    m->init_bytes = 0;
    m->config_pending = m->config_changed = 0;
}

void xring_imu_reset(XRingState *s)
{
    XRingIMU *m = &s->sensor.imu;

    timer_del(&s->sensor.sample);
    memset(m, 0, sizeof(*m));
    m->gravity[2] = 1000;
    if (s->board->bmi270) {
        bmi_reset(m);
    } else {
        icm_reset(m);
    }
}

static uint8_t icm_access(XRingIMU *m, unsigned addr, bool read, uint8_t val)
{
    uint8_t *r = m->regs;

    if (read) {
        val = r[addr];
        switch (addr) {
        case 0:
            return (r[0x1f] & 0x1f) ? BIT(3) : 0;
        case 0x16:
            m->gyro_data_reads++;
            break;
        case 0x39:
        case 0x3a: /* INT_STATUS */
            r[addr] = 0;
            break;
        case 0x3d:
            /* The first byte latches the complete counter. */
            icm_store(r + FIFO_COUNT, icm_count(m), r[INTF_CONFIG0] & COUNT_BE);
            return r[addr];
        case 0x3f:
            return icm_fifo_byte(m);
        case 0x7e: /* M_R */
            return m->bank[(r[0x7c] << 8) | r[0x7d]++];
        }
        return val;
    }
    switch (addr) {
    case PWR_MGMT0:
    case GYRO_CONFIG0:
    case ACCEL_CONFIG0:
        icm_set_rate(r, addr, val, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                     &m->next_acc, &m->next_gyr);
        break;
    case 0x02: /* SIGNAL_PATH_RESET */
        if (val & BIT(2)) {
            fifo_clear(m);
        }
        if (val & BIT(4)) {
            icm_reset(m);
        }
        break;
    case 0x25:
        /*
         * APEX init and memory reset are self-clearing commands.
         * The model does not execute DMP code or produce APEX events.
         */
        r[addr] = val & ~(BIT(0) | BIT(2));
        break;
    case 0x7b: /* M_W */
        m->bank[(r[0x79] << 8) | r[0x7a]++] = val;
        break;
    default:
        if (addr != 0x75) {
            r[addr] = val;
        }
    }
    return 0xff;
}

/*
 * BMI270: the initialization file is delivered by the guest at power-up,
 * not embedded in the device model. INIT_ADDR is in 16-bit words.
 */
static uint8_t bmi_access(XRingIMU *m, unsigned addr, bool read,
                          uint8_t val, uint32_t offset)
{
    uint8_t *r = m->regs;
    unsigned start = ((r[0x5b] & 15) | (r[0x5c] << 4)) * 2;

    if (addr == 0x5e && offset < 8192 - start) {
        if (read) {
            return m->bank[start + offset];
        }
        m->bank[start + offset] = val;
        if (start + offset == m->init_bytes) {
            m->init_bytes++;
        }
    } else if (read) {
        return bmi_read(m, addr, offset);
    } else if (addr == 0x7e) {
        if (val == 0xb6) {
            bmi_reset(m);
        } else if (val == 0xb0) {
            fifo_clear(m);
            r[0x1d] &= ~3;
        }
    } else if (addr == 0x59) {
        if (!(val & 1)) {
            m->init_bytes = 0;
        }
        r[0x21] = (val & 1) && m->init_bytes == 8192;
        r[addr] = val;
    } else if (addr != 0 && addr != 0x21) {
        uint8_t changed = r[addr] ^ val;

        if (bmi270_fifo_reconfigured(r[0x49], addr, changed)) {
            /* FIFO resets defined by section 4.7.6. */
            fifo_clear(m);
            r[0x1d] &= ~3;
        }
        bmi_config_write(m, addr, val);
    }
    return 0xff;
}

uint8_t xring_imu_transfer(XRingSSI *bus, uint8_t value, uint32_t frame)
{
    XRingState *s = bus->soc;
    XRingIMU *m = &s->sensor.imu;
    unsigned addr;
    bool read;
    uint8_t result;

    if (!frame) {
        if (!s->board->bmi270 && !(m->bank[FIFO_CONFIG5] & FIFO_RESUME)) {
            m->partial = 0;
        }
        m->command = value;
        return 0xff;
    }
    addr = m->command & 0x7f;
    read = m->command & 0x80;
    frame--;
    if (s->board->bmi270 && read) {
        if (!frame) {
            return 0xff; /* one dummy byte before the first response */
        }
        frame--;
    }
    if (read) {
        m->reads++;
    } else {
        m->writes++;
    }
    if (s->board->bmi270) {
        if (addr != 0x5e && addr != 0x26) {
            addr = (addr + frame) & 0x7f;
        }
        result = bmi_access(m, addr, read, value, frame);
        if (!read && (addr == 0x40 || addr == 0x42 ||
                      addr == 0x7d || addr == 0x7e)) {
            m->phase = 0;
            imu_schedule(s);
        }
        if ((read && addr == 0x1d) ||
            (!read && ((addr >= 0x53 && addr <= 0x58) || addr == 0x7e))) {
            bmi_irq(s);
        }
    } else {
        if (addr != 0x7b && addr != 0x7e && addr != 0x3f) {
            addr = (addr + frame) & 0x7f;
        }
        result = icm_access(m, addr, read, value);
        if (!read && (addr == 2 || (addr >= 0x1f && addr <= 0x21))) {
            imu_schedule(s);
        }
        if ((read && addr == 0x3a) || (!read && addr == 0x02)) {
            xring_gpio_set(s, ICM_INT1, false);
        }
    }
    if (!frame && addr != 0x5e && addr != 0x7b && addr != 0x7e) {
        qemu_log_mask(LOG_UNIMP, "xring-imu %c %02x %02x\n",
                      read ? 'R' : 'W', addr, read ? result : value);
    }
    return result;
}
