/*
 * Partial AW86225 haptic actuator controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register facts cross-checked with Apache NuttX drivers/input/aw86225*.
 * Models the controller, waveform memory and completion timing, not audio
 * or a mechanical motor. The waveform table comes from the guest.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/i2c/i2c.h"
#include "qobject/qdict.h"
#include "hw/misc/aw86225.h"

OBJECT_DECLARE_SIMPLE_TYPE(AW86225State, AW86225)

struct AW86225State {
    I2CSlave parent;
    QEMUTimer timer;
    bool pointer;
    uint8_t addr, reg[256], ram[4096];
    uint8_t wave, gain;
    uint64_t written, readback, effects, completed, errors;
    int64_t duration;
    int64_t start_us, elapsed_us;
    uint64_t stopped;
};

enum {
    AW_ID = 0x00,
    AW_SYSINT = 0x02,
    AW_GAIN = 0x07,
    AW_MODE = 0x08,
    AW_PLAY = 0x09,
    AW_SEQUENCE = 0x0a,
    AW_LOOP = 0x12,
    AW_F0 = 0x25,
    AW_CONT_F0 = 0x27,
    AW_BASE = 0x2d,
    AW_RTP = 0x32,
    AW_STATE = 0x3f,
    AW_ADDR = 0x40,
    AW_DATA = 0x42,
    AW_CONTROL = 0x44,
    AW_DETECT = 0x52,
    AW_BATTERY = 0x55,
    AW_REVISION = 0x64,
};

/* Finish a RAM effect once. Continuous calibration is not a vibration. */
static void haptic_end_effect(AW86225State *h, bool stopped)
{
    if (h->reg[AW_STATE] != 7) {
        return;
    }
    h->elapsed_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) - h->start_us;
    if (stopped) {
        h->stopped++;
    } else {
        h->completed++;
    }
}

static void haptic_done(void *opaque)
{
    AW86225State *h = opaque;

    haptic_end_effect(h, false);
    h->reg[AW_STATE] = 0;
    h->reg[AW_SYSINT] |= BIT(0);
}

static void haptic_standby(AW86225State *h)
{
    timer_del(&h->timer);
    haptic_end_effect(h, true);
    h->reg[AW_STATE] = 0;
}

/*
 * RAM playback: entries are big-endian pairs of sample addresses.
 * Repeat 0xf runs until STOP. Unsupported entries do not play.
 */
static int64_t haptic_duration(AW86225State *h)
{
    static const int rate[] = { 24000, 48000, 12000, 12000 };
    const uint8_t *r = h->reg;
    unsigned base = lduw_be_p(r + AW_BASE) & 0xfff;
    int64_t samples = 0;

    for (int i = 0; i < 8; i++) {
        unsigned index = r[AW_SEQUENCE + i] & 0x7f;
        unsigned off, first, last, repeat;

        if (!index || (r[AW_SEQUENCE + i] & 0x80)) {
            break;
        }
        off = base + 1 + (index - 1) * 4;
        if (off + 4 > sizeof(h->ram)) {
            return 0;
        }
        first = lduw_be_p(h->ram + off);
        last = lduw_be_p(h->ram + off + 2);
        if (first < off + 4 || first > last || last >= sizeof(h->ram)) {
            return 0;
        }
        repeat = (r[AW_LOOP + i / 2] >> (i % 2 ? 0 : 4)) & 15;
        if (repeat == 15) {
            return -1;
        }
        samples += (last - first + 1) * (repeat + 1);
    }
    return samples * NANOSECONDS_PER_SECOND / rate[r[AW_CONTROL] & 3];
}

static void haptic_start(AW86225State *h)
{
    unsigned mode = h->reg[AW_MODE] & 3;
    int64_t duration;

    haptic_standby(h);
    switch (mode) {
    case 0:
        duration = haptic_duration(h);
        if (!duration) {
            h->errors++;
            return;
        }
        h->reg[AW_STATE] = 7;
        h->duration = duration < 0 ? -1 : duration / SCALE_US;
        h->effects++;
        h->start_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
        h->elapsed_us = 0;
        h->wave = h->reg[AW_SEQUENCE] & 0x7f;
        h->gain = h->reg[AW_GAIN];
        break;
    case 2:
        /* Continuous-mode calibration, approximate observation window. */
        h->reg[AW_STATE] = 6;
        duration = 20 * SCALE_MS;
        break;
    case 3: /* STOP mode, including diagnostic triggers */
        return;
    default:
        h->errors++;
        return;
    }
    h->reg[AW_SYSINT] &= ~BIT(0);
    if (duration > 0) {
        timer_mod(&h->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + duration);
    }
    qemu_log_mask(LOG_UNIMP,
                  "aw86225 mode=%u index=%u gain=%u ns=%" PRId64 "\n",
                  mode, h->reg[AW_SEQUENCE], h->reg[AW_GAIN], duration);
}

static unsigned haptic_next(AW86225State *h)
{
    unsigned pos = lduw_be_p(h->reg + AW_ADDR) & 0xfff;

    stw_be_p(h->reg + AW_ADDR, (pos + 1) & 0xfff);
    return pos;
}

static void haptic_reset(AW86225State *h)
{
    haptic_standby(h);
    memset(h->reg, 0, sizeof(h->reg));
    memset(h->ram, 0, sizeof(h->ram));
    /* Nominal resonance and battery voltage; no analog feedback. */
    stw_be_p(h->reg + AW_F0, 384000 / 175);
    stw_be_p(h->reg + AW_CONT_F0, 384000 / 175);
    h->reg[AW_BATTERY] = 672 >> 2;
    h->reg[AW_REVISION] = 0x80; /* AW8622x silicon variant */
}

static uint8_t haptic_reg_read(AW86225State *h, uint8_t addr)
{
    uint8_t data = h->reg[addr];

    if (addr == AW_DATA) {
        h->readback++;
        return h->ram[haptic_next(h)];
    }
    if (addr == AW_SYSINT) {
        h->reg[addr] = 0;
    }
    return data;
}

static void haptic_reg_write(AW86225State *h, uint8_t addr, uint8_t data)
{
    switch (addr) {
    case AW_ID:
        if (data == 0xaa) {
            haptic_reset(h);
        }
        break;
    case AW_DATA:
        h->ram[haptic_next(h)] = data;
        h->written++;
        break;
    case AW_PLAY:
        if (data & BIT(1)) {
            haptic_standby(h);
        } else if (data & BIT(0)) {
            haptic_start(h);
        }
        break;
    case AW_CONTROL:
        if (data & BIT(6)) {
            haptic_standby(h);
        }
        h->reg[addr] = data;
        break;
    case AW_DETECT:
        h->reg[addr] = data & ~3;
        break;
    case AW_REVISION:
    case AW_RTP:
    case AW_STATE:
    case AW_SYSINT:
        break;
    default:
        h->reg[addr] = data;
        break;
    }
}

static int haptic_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        AW86225(dev)->pointer = true;
    }
    return 0;
}

static uint8_t haptic_addr(AW86225State *h)
{
    if (h->addr != AW_DATA && h->addr != AW_RTP) {
        return h->addr++;
    }
    return h->addr;
}

static int haptic_write(I2CSlave *dev, uint8_t byte)
{
    AW86225State *h = AW86225(dev);
    uint8_t addr;

    if (h->pointer) {
        h->pointer = false;
        h->addr = byte;
        return 0;
    }
    addr = haptic_addr(h);
    if (addr != AW_DATA && addr != AW_RTP) {
        qemu_log_mask(LOG_UNIMP, "aw86225 W %02x %02x\n", addr, byte);
    }
    haptic_reg_write(h, addr, byte);
    return 0;
}

static uint8_t haptic_read(I2CSlave *dev)
{
    AW86225State *h = AW86225(dev);
    uint8_t addr = haptic_addr(h);
    uint8_t data = haptic_reg_read(h, addr);

    if (addr != AW_DATA && addr != AW_RTP) {
        qemu_log_mask(LOG_UNIMP, "aw86225 R %02x %02x\n", addr, data);
    }
    return data;
}

static void haptic_init(Object *obj)
{
    AW86225State *h = AW86225(obj);

    timer_init_ns(&h->timer, QEMU_CLOCK_VIRTUAL, haptic_done, h);
}

static void haptic_power_on(Object *obj, ResetType type)
{
    AW86225State *h = AW86225(obj);

    haptic_reset(h);
    h->addr = h->wave = h->gain = 0;
    h->pointer = false;
    h->duration = 0;
    h->written = h->readback = h->effects = h->completed = h->errors = 0;
    h->start_us = h->elapsed_us = h->stopped = 0;
}

static void haptic_finalize(Object *obj)
{
    timer_deinit(&AW86225(obj)->timer);
}

static void haptic_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(oc);

    RESETTABLE_CLASS(oc)->phases.hold = haptic_power_on;
    sc->recv = haptic_read;
    sc->send = haptic_write;
    sc->event = haptic_event;
}

static const TypeInfo haptic_types[] = {
    {
        .name = TYPE_AW86225,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(AW86225State),
        .instance_init = haptic_init,
        .instance_finalize = haptic_finalize,
        .class_init = haptic_class_init,
    },
};
DEFINE_TYPES(haptic_types)

void aw86225_status(Object *obj, QDict *d)
{
    AW86225State *h = AW86225(obj);
    bool active = h->reg[AW_STATE] == 7;
    int64_t elapsed = active
        ? qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) - h->start_us
        : h->elapsed_us;

    qdict_put_bool(d, "haptic_active", active);
    qdict_put_int(d, "haptic_stopped", h->stopped);
    qdict_put_int(d, "haptic_start_us", h->start_us);
    qdict_put_int(d, "haptic_elapsed_us", elapsed);
    qdict_put_int(d, "haptic_ram_bytes", h->written);
    qdict_put_int(d, "haptic_ram_reads", h->readback);
    qdict_put_int(d, "haptic_effects", h->effects);
    qdict_put_int(d, "haptic_completed", h->completed);
    qdict_put_int(d, "haptic_duration_us", h->duration);
    qdict_put_int(d, "haptic_wave", h->wave);
    qdict_put_int(d, "haptic_gain", h->gain);
    qdict_put_int(d, "haptic_errors", h->errors);
}
