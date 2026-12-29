/*
 * BEST1502 I2S0 master, speaker TX via AUDMA.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Observe samples before the external amplifier. The watch HAL duplicates
 * a mono source into two 16-bit serial slots. No receive path, analog
 * processing or connection to the host sound card.
 */
#include "qemu/osdep.h"
#include "hw/core/qdev-clock.h"
#include "hw/misc/bes_i2s.h"
#include "qemu/timer.h"

#define IER     0x000
#define ITER    0x008
#define CER     0x00c
#define TER0    0x02c
#define TCR0    0x034
#define TFF0    0x054
#define DMA_CTL 0x1c8
#define TXDMA   0x240

static void i2s_tick(void *opaque)
{
    BesI2sState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    bes_audio_grant(&s->tx, MIN(now - s->last_tick, 4 * BES_AUDIO_TICK_NS));
    s->last_tick = now;
    if (s->tx.format.channels) {
        timer_mod(s->timer, now + BES_AUDIO_TICK_NS);
    }
}

static void i2s_update(void *opaque, ClockEvent event)
{
    BesI2sState *s = opaque;
    uint32_t *r = s->regs;
    WearPcmFormat fmt = { 0 };
    bool dma = r[DMA_CTL / 4] & BIT(1);
    bool flush = r[TFF0 / 4] & 1;
    /* One 16-bit slot for each side of the serial frame. */
    unsigned rate = (clock_get_hz(s->bclk) + 16) / 32;

    if ((r[IER / 4] & r[ITER / 4] & r[CER / 4] & r[TER0 / 4] & 1) &&
        dma && (r[TCR0 / 4] & 7) == 2 && rate >= 8000 && rate <= 96000) {
        fmt = (WearPcmFormat) { .rate = rate, .channels = 2, .bits = 16 };
    }
    r[TFF0 / 4] = 0;
    bes_audio_configure(&s->tx, s->pcm, true, fmt, dma, flush);
    if (!fmt.channels) {
        timer_del(s->timer);
    } else if (!timer_pending(s->timer)) {
        s->last_tick = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->timer, s->last_tick + BES_AUDIO_TICK_NS);
    }
}

static uint64_t i2s_read(void *opaque, hwaddr offset, unsigned size)
{
    BesI2sState *s = opaque;

    return s->regs[offset / 4];
}

static void i2s_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    BesI2sState *s = opaque;

    if (offset == TXDMA) {
        bes_audio_push(&s->tx, s->pcm, value, size);
    } else {
        s->regs[offset / 4] = value;
        i2s_update(s, ClockUpdate);
    }
}

static const MemoryRegionOps i2s_ops = {
    .read = i2s_read,
    .write = i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 2,
    .valid.max_access_size = 4,
};

static void i2s_reset(Object *obj, ResetType type)
{
    BesI2sState *s = BES_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
    i2s_update(s, ClockUpdate);
    wear_pcm_reset(s->pcm);
}

static void i2s_init(Object *obj)
{
    BesI2sState *s = BES_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, TYPE_BES_I2S,
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->tx.request);
    s->pcm = wear_pcm_new();
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_tick, s);
    s->bclk = qdev_init_clock_in(DEVICE(obj), "bclk", i2s_update, s,
                                 ClockUpdate);
}

static void i2s_finalize(Object *obj)
{
    BesI2sState *s = BES_I2S(obj);

    timer_free(s->timer);
    wear_pcm_free(s->pcm);
}

static void i2s_class_init(ObjectClass *oc, const void *data)
{
    RESETTABLE_CLASS(oc)->phases.hold = i2s_reset;
}

static const TypeInfo i2s_types[] = {
    {
        .name = TYPE_BES_I2S,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BesI2sState),
        .instance_init = i2s_init,
        .instance_finalize = i2s_finalize,
        .class_init = i2s_class_init,
    },
};
DEFINE_TYPES(i2s_types)
