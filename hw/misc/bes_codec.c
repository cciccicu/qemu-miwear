/*
 * BES internal CODEC and AUDMA handshakes
 *
 * The transfer boundary is the digital FIFO, before DAC mixing or gain
 * and after ADC processing. There is no host audio device. Virtual time
 * paces the peripheral. Only real FIFO transfers consume or produce PCM.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/bes_codec.h"
#include "qemu/bitops.h"
#include "qemu/timer.h"
#include "trace.h"

#define CODEC_CTRL       0x000
#define CODEC_FLUSH      0x004
#define CODEC_FIFO       0x01c
#define CODEC_RX_MODE    0x040
#define CODEC_TX_MODE    0x044
#define CODEC_ADC        0x084
#define CODEC_ECHO       0x098
#define CODEC_DAC        0x0b0
#define CODEC_RESAMPLE   0x0e4
#define CODEC_TX_PHASE   0x0ec
#define CODEC_RX_PHASE   0x0f0

/*
 * Resampler phases are 2.30, relative to the 24 MHz crystal. The
 * 48 kHz family uses 24.576 MHz (TX ratio 1.024, RX reciprocal).
 * The 44.1 kHz family uses 22.5792 MHz. Ignore small PLL adjustments;
 * without a configured resampler assume the nominal 48 kHz family.
 */
static unsigned base_rate(BesCodecState *s, bool playback)
{
    uint32_t enable = BIT(playback ? 0 : (s->best1502 ? 4 : 3));
    uint32_t phase = s->regs[(playback ? CODEC_TX_PHASE : CODEC_RX_PHASE) / 4];

    if ((s->regs[CODEC_RESAMPLE / 4] & enable) && phase &&
        (playback ? phase < BIT(30) : phase > BIT(30))) {
        return 44100;
    }
    return 48000;
}

static WearPcmFormat adc_format(BesCodecState *s)
{
    static const unsigned divider[] = { 3, 6, 1, 0 };
    uint32_t ctrl = s->regs[CODEC_CTRL / 4];
    uint32_t mode = s->regs[CODEC_RX_MODE / 4];
    unsigned map = extract32(ctrl, 2, s->best1502 ? 7 : 4);
    unsigned microphones = s->best1502 ? 5 : 3;
    unsigned ch, shift, reg, div, bypass;

    if ((ctrl & 3) != 3 || !map) {
        return (WearPcmFormat) { 0 };
    }
    /*
     * All enabled channels share the FIFO sample clock. The last
     * channel(s) have a different register layout for the echo path.
     */
    ch = ctz32(map);
    if (ch < microphones) {
        reg = s->regs[CODEC_ADC / 4 + ch];
        shift = 4;
    } else {
        reg = s->regs[CODEC_ECHO / 4 + ch - microphones];
        shift = s->best1502 ? 2 : 1;
    }
    div = divider[extract32(reg, shift, 2)];
    bypass = ctpop32(extract32(reg, shift + 2, 3));
    if (!div) {
        return (WearPcmFormat) { 0 };
    }
    return (WearPcmFormat) {
        .rate = (base_rate(s, false) << bypass) / div,
        .channels = ctpop32(map),
        .bits = mode & BIT(0) ? 16 : mode & BIT(2) ? 32 : 24,
    };
}

static WearPcmFormat dac_format(BesCodecState *s)
{
    static const unsigned divider[] = { 2, 3, 4, 6, 1, 0, 0, 0 };
    uint32_t ctrl = s->regs[CODEC_CTRL / 4];
    uint32_t mode = s->regs[CODEC_TX_MODE / 4];
    uint32_t reg = s->regs[CODEC_DAC / 4];
    unsigned shift = s->best1502 ? 15 : 14;
    unsigned div = divider[extract32(reg, shift, 3)];
    unsigned bypass = ctpop32(extract32(reg, shift - 3, 3));

    if (!(ctrl & BIT(0)) || !(ctrl & BIT(s->best1502 ? 9 : 6)) || !div) {
        return (WearPcmFormat) { 0 };
    }
    return (WearPcmFormat) {
        .rate = (base_rate(s, true) << bypass) / div,
        .channels = mode & BIT(0) ? 2 : 1,
        .bits = mode & BIT(2) ? 16 : mode & BIT(3) ? 32 : 24,
    };
}

static void update_request(BesCodecFifo *f)
{
    /*
     * Raising this line can run a complete DMA descriptor synchronously.
     * Lower it in the MMIO handler on the final sample, including for
     * circular DMA lists.
     */
    qemu_set_irq(f->request, f->dma && f->credits);
}

void bes_audio_grant(BesCodecFifo *f, int64_t elapsed)
{
    uint64_t units;
    unsigned frames;

    if (!f->format.channels) {
        return;
    }
    units = elapsed * f->format.rate + f->fraction;
    frames = units / NANOSECONDS_PER_SECOND;
    /*
     * A word access may transfer two 16-bit samples. End each grant
     * at both a frame and a word boundary and carry any remainder.
     */
    if (f->format.bits == 16 && (f->format.channels & 1)) {
        frames &= ~1u;
    }
    f->fraction = units - (uint64_t)frames * NANOSECONDS_PER_SECOND;
    /* Do not accumulate idle time into a burst when DMA resumes. */
    f->credits = frames * f->format.channels;
    update_request(f);
}

static void bes_codec_tick(void *opaque)
{
    BesCodecState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t elapsed = MIN(now - s->last_tick, 4 * BES_AUDIO_TICK_NS);

    s->last_tick = now;
    bes_audio_grant(&s->rx, elapsed);
    bes_audio_grant(&s->tx, elapsed);
    if (s->rx.format.channels || s->tx.format.channels) {
        timer_mod(s->timer, now + BES_AUDIO_TICK_NS);
    }
}

void bes_audio_configure(BesCodecFifo *f, WearPcm *pcm, bool playback,
                         WearPcmFormat fmt, bool dma, bool flush)
{
    if (flush || !wear_pcm_same(f->format, fmt)) {
        f->credits = 0;
        f->fraction = 0;
        if (flush) {
            wear_pcm_flush(pcm, playback);
        }
        wear_pcm_configure(pcm, playback, fmt);
        f->format = fmt;
    }
    f->dma = dma;
    update_request(f);
}

static void bes_codec_update(BesCodecState *s)
{
    uint32_t ctrl = s->regs[CODEC_CTRL / 4];
    uint32_t flush = s->regs[CODEC_FLUSH / 4];
    uint32_t tx_flush = BIT(s->best1502 ? 7 : 4);
    uint32_t rx_dma = BIT(s->best1502 ? 11 : 8);

    bes_audio_configure(&s->rx, s->pcm, false, adc_format(s), ctrl & rx_dma,
                        flush & (tx_flush - 1));
    bes_audio_configure(&s->tx, s->pcm, true, dac_format(s),
                        ctrl & (rx_dma << 1), flush & tx_flush);
    if (!s->rx.format.channels && !s->tx.format.channels) {
        timer_del(s->timer);
    } else if (!timer_pending(s->timer)) {
        s->last_tick = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->timer, s->last_tick + BES_AUDIO_TICK_NS);
    }
}

static uint64_t bes_codec_read(void *opaque, hwaddr offset, unsigned size)
{
    BesCodecState *s = opaque;
    BesCodecFifo *f = &s->rx;
    uint32_t value;

    if (offset != CODEC_FIFO) {
        return extract32(s->regs[offset / 4], (offset & 3) * 8, size * 8);
    }
    if (!f->credits) {
        return 0;
    }
    value = wear_pcm_read(s->pcm);
    f->credits--;
    if (size == 4 && f->format.bits == 16 && f->credits) {
        value |= wear_pcm_read(s->pcm) << 16;
        f->credits--;
    }
    if (!f->credits) {
        update_request(f);
    }
    return value;
}

void bes_audio_push(BesCodecFifo *f, WearPcm *pcm, uint32_t value,
                    unsigned size)
{
    unsigned count = size == 4 && f->format.bits == 16 ? 2 : 1;

    if (f->dma) {
        count = MIN(count, f->credits);
    }
    for (unsigned i = 0; i < count; i++) {
        wear_pcm_write(pcm, value >> (16 * i));
    }
    f->credits -= MIN(f->credits, count);
    if (!f->credits) {
        update_request(f);
    }
}

static void bes_codec_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    BesCodecState *s = opaque;
    BesCodecFifo *f = &s->tx;
    uint32_t *reg = &s->regs[offset / 4];

    if (offset == CODEC_FIFO) {
        bes_audio_push(f, s->pcm, value, size);
        return;
    }
    trace_bes_codec_config(offset, value);
    *reg = deposit32(*reg, (offset & 3) * 8, size * 8, value);
    if (offset < CODEC_RX_PHASE + 4) {
        bes_codec_update(s);
    }
}

static const MemoryRegionOps bes_codec_ops = {
    .read = bes_codec_read,
    .write = bes_codec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 2,
    .impl.max_access_size = 4,
};

static void bes_codec_reset(DeviceState *dev)
{
    BesCodecState *s = BES_CODEC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    bes_codec_update(s);
    wear_pcm_reset(s->pcm);
}

static void bes_codec_init(Object *obj)
{
    BesCodecState *s = BES_CODEC(obj);

    memory_region_init_io(&s->iomem, obj, &bes_codec_ops, s, TYPE_BES_CODEC,
                          BES_CODEC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->rx.request, "dma-rx-req", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->tx.request, "dma-tx-req", 1);
    s->pcm = wear_pcm_new();
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bes_codec_tick, s);
}

static void bes_codec_finalize(Object *obj)
{
    BesCodecState *s = BES_CODEC(obj);

    timer_free(s->timer);
    wear_pcm_free(s->pcm);
}

static const Property bes_codec_props[] = {
    DEFINE_PROP_BOOL("best1502", BesCodecState, best1502, false),
};

static void bes_codec_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, bes_codec_props);
    device_class_set_legacy_reset(dc, bes_codec_reset);
}

static const TypeInfo bes_codec_info = {
    .name = TYPE_BES_CODEC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BesCodecState),
    .instance_init = bes_codec_init,
    .instance_finalize = bes_codec_finalize,
    .class_init = bes_codec_class_init,
};

static void bes_codec_register_types(void)
{
    type_register_static(&bes_codec_info);
}

type_init(bes_codec_register_types)
