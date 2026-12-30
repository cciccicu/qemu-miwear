/*
 * Partial AW86225 haptic actuator controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register facts cross-checked with Apache NuttX drivers/input/aw86225*.
 * Models the controller, waveform memory and completion timing, not audio
 * or a mechanical motor. The waveform table comes from the guest.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/misc/ram-haptic.h"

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

static void aw_done(RamHapticState *s)
{
    s->reg[AW_STATE] = 0;
    s->reg[AW_SYSINT] |= BIT(0);
}

static void aw_standby(RamHapticState *s)
{
    ram_haptic_stop(s);
    s->reg[AW_STATE] = 0;
}

static void aw_start(RamHapticState *s)
{
    static const unsigned rate[] = { 24000, 48000, 12000, 12000 };

    aw_standby(s);
    switch (s->reg[AW_MODE] & 3) {
    case 0:
        if (!ram_haptic_play(s, rate[s->reg[AW_CONTROL] & 3], 0, 0)) {
            return;
        }
        s->reg[AW_STATE] = 7;
        break;
    case 2:
        /* Continuous-mode calibration, approximate observation window. */
        s->reg[AW_STATE] = 6;
        timer_mod(&s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20 * SCALE_MS);
        break;
    case 3: /* STOP mode, including diagnostic triggers */
        return;
    default:
        ram_haptic_reject(s, "unsupported-mode", 0);
        return;
    }
    s->reg[AW_SYSINT] &= ~BIT(0);
}

static void aw_defaults(RamHapticState *s)
{
    /* Nominal resonance and battery voltage; no analog feedback. */
    stw_be_p(s->reg + AW_F0, 384000 / 175);
    stw_be_p(s->reg + AW_CONT_F0, 384000 / 175);
    s->reg[AW_BATTERY] = 672 >> 2;
    s->reg[AW_REVISION] = 0x80; /* AW8622x silicon variant */
}

static uint8_t aw_read(RamHapticState *s, uint8_t addr)
{
    uint8_t data = s->reg[addr];

    if (addr == AW_SYSINT) {
        s->reg[addr] = 0;
    }
    return data;
}

static void aw_write(RamHapticState *s, uint8_t addr, uint8_t data)
{
    switch (addr) {
    case AW_ID:
        if (data == 0xaa) {
            ram_haptic_reset(s);
        }
        break;
    case AW_PLAY:
        if (data & BIT(1)) {
            aw_standby(s);
        } else if (data & BIT(0)) {
            aw_start(s);
        }
        break;
    case AW_CONTROL:
        if (data & BIT(6)) {
            aw_standby(s);
        }
        s->reg[addr] = data;
        break;
    case AW_DETECT:
        s->reg[addr] = data & ~3;
        break;
    case AW_REVISION:
    case AW_STATE:
    case AW_SYSINT:
        break;
    default:
        s->reg[addr] = data;
        break;
    }
}

static void aw_class_init(ObjectClass *oc, const void *data)
{
    RamHapticClass *c = RAM_HAPTIC_CLASS(oc);

    c->ram_mask = 0xfff;
    c->base = AW_BASE;
    c->sequence = AW_SEQUENCE;
    c->loop = AW_LOOP;
    c->gain = AW_GAIN;
    c->ram_addr = AW_ADDR;
    c->ram_data = AW_DATA;
    c->rtp = AW_RTP;
    c->defaults = aw_defaults;
    c->done = aw_done;
    c->read = aw_read;
    c->write = aw_write;
}

static const TypeInfo aw_types[] = {
    {
        .name = TYPE_AW86225,
        .parent = TYPE_RAM_HAPTIC,
        .class_init = aw_class_init,
    },
};
DEFINE_TYPES(aw_types)
