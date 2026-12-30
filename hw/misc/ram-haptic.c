/*
 * I2C haptic controllers with a big-endian waveform table.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"
#include "hw/misc/ram-haptic.h"

static void end_effect(RamHapticState *s, bool stopped)
{
    if (!s->active) {
        return;
    }
    s->active = false;
    s->elapsed_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) - s->start_us;
    if (stopped) {
        s->stopped++;
    } else {
        s->completed++;
    }
}

static void haptic_done(void *opaque)
{
    RamHapticState *s = opaque;

    end_effect(s, false);
    RAM_HAPTIC_GET_CLASS(s)->done(s);
}

void ram_haptic_stop(RamHapticState *s)
{
    timer_del(&s->timer);
    end_effect(s, true);
}

/* Keep the most recent failure independent of successful playback. */
void ram_haptic_reject(RamHapticState *s, const char *reason, uint8_t wave)
{
    s->errors++;
    s->last_error = reason;
    s->rejected_wave = wave;
    s->error_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
}

/*
 * Each entry is an inclusive range in waveform RAM. Repeat 15 runs
 * until STOP. The wait unit and the outer loop are chip-specific.
 */
static int64_t duration_ns(RamHapticState *s, unsigned rate,
                           unsigned loops, unsigned wait_ns)
{
    RamHapticClass *c = RAM_HAPTIC_GET_CLASS(s);
    unsigned base = lduw_be_p(s->reg + c->base) & c->ram_mask;
    int64_t samples = 0, waits = 0;

    for (int i = 0; i < 8; i++) {
        unsigned seq = s->reg[c->sequence + i];
        unsigned index = seq & 0x7f;
        unsigned off, first, last, repeat, table_end;

        if (seq & 0x80) {
            if (!wait_ns) {
                break;
            }
            waits += index;
            continue;
        }
        if (!index) {
            break;
        }
        off = base + 1 + (index - 1) * 4;
        /* The first waveform address also marks the end of the table. */
        if (off + 3 > c->ram_mask) {
            ram_haptic_reject(s, "table-out-of-range", index);
            return 0;
        }
        table_end = lduw_be_p(s->ram + base + 1);
        if (off + 4 > table_end) {
            ram_haptic_reject(s, "missing-wave", index);
            return 0;
        }
        first = lduw_be_p(s->ram + off);
        last = lduw_be_p(s->ram + off + 2);
        if (first < table_end || first > last || last > c->ram_mask) {
            ram_haptic_reject(s, "invalid-samples", index);
            return 0;
        }
        repeat = (s->reg[c->loop + i / 2] >> (i % 2 ? 0 : 4)) & 15;
        if (repeat == 15) {
            return -1;
        }
        samples += (last - first + 1) * (repeat + 1);
    }
    if (!samples) {
        ram_haptic_reject(s, "empty-sequence", 0);
        return 0;
    }
    if (loops == 15) {
        return -1;
    }
    return (samples * NANOSECONDS_PER_SECOND / rate + waits * wait_ns)
           * (loops + 1);
}

bool ram_haptic_play(RamHapticState *s, unsigned rate, unsigned loops,
                     unsigned wait_ns)
{
    RamHapticClass *c = RAM_HAPTIC_GET_CLASS(s);
    int64_t ns;

    ram_haptic_stop(s);
    if (!rate) {
        ram_haptic_reject(s, "unsupported-rate", 0);
        return false;
    }
    ns = duration_ns(s, rate, loops, wait_ns);
    if (!ns) {
        return false;
    }
    s->active = true;
    s->duration = ns < 0 ? -1 : ns / SCALE_US;
    s->effects++;
    s->start_us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    s->elapsed_us = 0;
    s->wave = s->reg[c->sequence] & 0x7f;
    s->gain = s->reg[c->gain];
    if (ns > 0) {
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    }
    return true;
}

void ram_haptic_reset(RamHapticState *s)
{
    ram_haptic_stop(s);
    memset(s->reg, 0, sizeof(s->reg));
    memset(s->ram, 0, sizeof(s->ram));
    RAM_HAPTIC_GET_CLASS(s)->defaults(s);
}

static unsigned ram_next(RamHapticState *s, RamHapticClass *c)
{
    unsigned pos = lduw_be_p(s->reg + c->ram_addr) & c->ram_mask;

    stw_be_p(s->reg + c->ram_addr, (pos + 1) & c->ram_mask);
    return pos;
}

static int haptic_event(I2CSlave *dev, enum i2c_event event)
{
    if (event == I2C_START_SEND) {
        RAM_HAPTIC(dev)->pointer = true;
    }
    return 0;
}

static int haptic_write(I2CSlave *dev, uint8_t byte)
{
    RamHapticState *s = RAM_HAPTIC(dev);
    RamHapticClass *c = RAM_HAPTIC_GET_CLASS(s);

    if (s->pointer) {
        s->pointer = false;
        s->addr = byte;
    } else if (s->addr == c->ram_data) {
        s->ram[ram_next(s, c)] = byte;
        s->written++;
    } else if (s->addr != c->rtp) {
        qemu_log_mask(LOG_UNIMP, "%s W %02x %02x\n",
                      object_get_typename(OBJECT(s)), s->addr, byte);
        c->write(s, s->addr++, byte);
    }
    return 0;
}

static uint8_t haptic_read(I2CSlave *dev)
{
    RamHapticState *s = RAM_HAPTIC(dev);
    RamHapticClass *c = RAM_HAPTIC_GET_CLASS(s);
    uint8_t data;

    if (s->addr == c->ram_data) {
        s->readback++;
        return s->ram[ram_next(s, c)];
    }
    if (s->addr == c->rtp) {
        return 0;
    }
    data = c->read(s, s->addr);
    qemu_log_mask(LOG_UNIMP, "%s R %02x %02x\n",
                  object_get_typename(OBJECT(s)), s->addr, data);
    s->addr++;
    return data;
}

static void haptic_init(Object *obj)
{
    RamHapticState *s = RAM_HAPTIC(obj);

    s->supply_mv = 4000;
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, haptic_done, s);
}

static void haptic_power_on(Object *obj, ResetType type)
{
    RamHapticState *s = RAM_HAPTIC(obj);

    ram_haptic_reset(s);
    s->addr = s->wave = s->gain = 0;
    s->pointer = false;
    s->duration = 0;
    s->last_error = NULL;
    s->error_us = s->rejected_wave = 0;
    s->written = s->readback = s->effects = s->completed = s->errors = 0;
    s->start_us = s->elapsed_us = s->stopped = 0;
}

static void haptic_finalize(Object *obj)
{
    timer_deinit(&RAM_HAPTIC(obj)->timer);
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
        .name = TYPE_RAM_HAPTIC,
        .parent = TYPE_I2C_SLAVE,
        .abstract = true,
        .instance_size = sizeof(RamHapticState),
        .class_size = sizeof(RamHapticClass),
        .instance_init = haptic_init,
        .instance_finalize = haptic_finalize,
        .class_init = haptic_class_init,
    },
};
DEFINE_TYPES(haptic_types)

void ram_haptic_status(Object *obj, QDict *d)
{
    RamHapticState *s = RAM_HAPTIC(obj);
    int64_t elapsed = s->active
        ? qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) - s->start_us
        : s->elapsed_us;

    qdict_put_bool(d, "haptic_active", s->active);
    qdict_put_int(d, "haptic_stopped", s->stopped);
    qdict_put_int(d, "haptic_start_us", s->start_us);
    qdict_put_int(d, "haptic_elapsed_us", elapsed);
    qdict_put_int(d, "haptic_ram_bytes", s->written);
    qdict_put_int(d, "haptic_ram_reads", s->readback);
    qdict_put_int(d, "haptic_effects", s->effects);
    qdict_put_int(d, "haptic_completed", s->completed);
    qdict_put_int(d, "haptic_duration_us", s->duration);
    qdict_put_int(d, "haptic_wave", s->wave);
    qdict_put_int(d, "haptic_gain", s->gain);
    qdict_put_int(d, "haptic_errors", s->errors);
    if (s->last_error) {
        qdict_put_str(d, "haptic_last_error", s->last_error);
        qdict_put_int(d, "haptic_rejected_wave", s->rejected_wave);
        qdict_put_int(d, "haptic_error_us", s->error_us);
    }
}
