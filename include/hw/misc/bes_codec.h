/*
 * BES internal CODEC and AUDMA handshakes
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_BES_CODEC_H
#define HW_MISC_BES_CODEC_H

#include "hw/core/sysbus.h"
#include "hw/misc/wear_pcm.h"
#include "qom/object.h"

#define TYPE_BES_CODEC "bes.codec"
OBJECT_DECLARE_SIMPLE_TYPE(BesCodecState, BES_CODEC)

#define BES_CODEC_MMIO_SIZE 0x1000
#define BES_AUDIO_TICK_NS (5 * SCALE_MS)

typedef struct BesCodecFifo {
    qemu_irq request;
    WearPcmFormat format;
    uint32_t credits;
    uint32_t fraction;
    bool dma;
} BesCodecFifo;

/* Shared CODEC and I2S DMA pacing. Only FIFO accesses transfer samples. */
void bes_audio_grant(BesCodecFifo *f, int64_t elapsed);
void bes_audio_push(BesCodecFifo *f, WearPcm *pcm, uint32_t value,
                    unsigned size);
void bes_audio_configure(BesCodecFifo *f, WearPcm *pcm, bool playback,
                         WearPcmFormat fmt, bool dma, bool flush);

struct BesCodecState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[BES_CODEC_MMIO_SIZE / 4];
    bool best1502;
    WearPcm *pcm;
    BesCodecFifo rx, tx;
    QEMUTimer *timer;
    int64_t last_tick;
};

#endif
