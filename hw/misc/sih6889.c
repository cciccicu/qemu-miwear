/*
 * SIH6889 I2C linear resonant actuator controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register layout cross-checked against the public si_haptic driver.
 * Only RAM effects are rendered. No RTP, external triggers or analog loop.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/misc/ram-haptic.h"

enum {
    SIH_ID = 0x00,
    SIH_INT = 0x02,
    SIH_CONTROL = 0x04,
    SIH_DETECT = 0x05,
    SIH_GAIN = 0x07,
    SIH_STATUS = 0x0e,
    SIH_GO = 0x0f,
    SIH_SEQ = 0x10,
    SIH_LOOP = 0x18,
    SIH_MAIN = 0x1c,
    SIH_BASE = 0x20,
    SIH_ADDRESS = 0x28,
    SIH_DATA = 0x2a,
    SIH_RTP = 0x2b,
    SIH_PWM = 0x34,
    SIH_ADC_HI = 0x58,
    SIH_ADC_VBAT = 0x59,
};

#define INT_DONE BIT(2)
#define SYS_STANDBY BIT(0)
#define SYS_RAM BIT(2)
#define CTRL_RAM_INIT BIT(7)

static void sih_defaults(RamHapticState *s)
{
    s->reg[SIH_ID] = 0x89;
    s->reg[SIH_STATUS] = SYS_STANDBY;
}

static void sih_done(RamHapticState *s)
{
    s->reg[SIH_GO] &= ~BIT(0);
    s->reg[SIH_STATUS] = SYS_STANDBY;
    s->reg[SIH_INT] |= INT_DONE;
}

static void sih_go(RamHapticState *s, uint8_t data)
{
    static const unsigned rates[] = { 48000, 24000, 0, 12000 };
    static const unsigned wait_ns[] = {
        20 * SCALE_US, 160 * SCALE_US, SCALE_MS, 10 * SCALE_MS
    };
    unsigned rate = rates[(s->reg[SIH_PWM] >> 1) & 3];
    unsigned wait = wait_ns[(s->reg[SIH_MAIN] >> 4) & 3];

    ram_haptic_stop(s);
    s->reg[SIH_GO] = data & BIT(4);
    s->reg[SIH_STATUS] = SYS_STANDBY;
    if (data & BIT(3)) {
        return;
    }
    if (data & (BIT(1) | BIT(2))) {
        ram_haptic_reject(s, "unsupported-mode", 0);
        return;
    }
    if ((data & BIT(0)) &&
        ram_haptic_play(s, rate, s->reg[SIH_MAIN] & 15, wait)) {
        s->reg[SIH_INT] &= ~INT_DONE;
        s->reg[SIH_GO] |= BIT(0);
        s->reg[SIH_STATUS] = SYS_RAM;
    }
}

static uint8_t sih_read(RamHapticState *s, uint8_t addr)
{
    uint8_t data = s->reg[addr];

    if (addr == SIH_INT) {
        s->reg[addr] = 0;
    }
    return data;
}

static void sih_write(RamHapticState *s, uint8_t addr, uint8_t data)
{
    switch (addr) {
    case SIH_ID:
    case SIH_STATUS:
    case SIH_INT:
    case SIH_ADC_HI:
    case SIH_ADC_VBAT:
        break;
    case SIH_GO:
        sih_go(s, data);
        break;
    case SIH_DETECT:
        if (data & BIT(0)) {
            /* Latch the cell voltage at conversion time, 6.4 V / 2048. */
            unsigned adc = (s->supply_mv * 2048 + 3200) / 6400;

            s->reg[SIH_ADC_HI] = (adc >> 4) & 0xf0;
            s->reg[SIH_ADC_VBAT] = adc;
            s->reg[SIH_INT] |= INT_DONE;
        }
        s->reg[addr] = data & ~BIT(0);
        break;
    case SIH_CONTROL:
        /* The guest reopens RAM access to read the waveform header. */
        if ((data & CTRL_RAM_INIT) && !(s->reg[addr] & CTRL_RAM_INIT)) {
            stw_be_p(s->reg + SIH_ADDRESS, lduw_be_p(s->reg + SIH_BASE));
        }
        s->reg[addr] = data;
        break;
    default:
        s->reg[addr] = data;
        break;
    }
}

static void sih_class_init(ObjectClass *oc, const void *data)
{
    RamHapticClass *c = RAM_HAPTIC_CLASS(oc);

    c->ram_mask = 0x1fff;
    c->base = SIH_BASE;
    c->sequence = SIH_SEQ;
    c->loop = SIH_LOOP;
    c->gain = SIH_GAIN;
    c->ram_addr = SIH_ADDRESS;
    c->ram_data = SIH_DATA;
    c->rtp = SIH_RTP;
    c->defaults = sih_defaults;
    c->done = sih_done;
    c->read = sih_read;
    c->write = sih_write;
}

static const TypeInfo sih_types[] = {
    {
        .name = TYPE_SIH6889,
        .parent = TYPE_RAM_HAPTIC,
        .class_init = sih_class_init,
    },
};
DEFINE_TYPES(sih_types)
