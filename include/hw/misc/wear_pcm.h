/*
 * Bounded, headless PCM input and output for wearable audio peripherals.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_WEAR_PCM_H
#define HW_MISC_WEAR_PCM_H

#include "qom/object.h"

#define WEAR_PCM_CHANNELS 8

/* Interleaved signed little-endian PCM. A 24-bit sample occupies 4 bytes. */
typedef struct WearPcmFormat {
    uint32_t rate;
    uint8_t channels;
    uint8_t bits;
} WearPcmFormat;

typedef struct WearPcm WearPcm;

static inline unsigned wear_pcm_width(WearPcmFormat f)
{
    return f.bits == 16 ? 2 : 4;
}

static inline bool wear_pcm_same(WearPcmFormat a, WearPcmFormat b)
{
    return a.rate == b.rate && a.channels == b.channels && a.bits == b.bits;
}

WearPcm *wear_pcm_new(void);
void wear_pcm_free(WearPcm *pcm);
void wear_pcm_reset(WearPcm *pcm);
void wear_pcm_attach(WearPcm *pcm, Object *machine);
void wear_pcm_attach_speaker(WearPcm *pcm, Object *machine);

/*
 * A zero channel count stops that direction. Sample counters advance on
 * guest FIFO transfers only, never from clock ticks or host requests.
 */
void wear_pcm_configure(WearPcm *pcm, bool playback, WearPcmFormat fmt);
void wear_pcm_flush(WearPcm *pcm, bool playback);
uint32_t wear_pcm_read(WearPcm *pcm);
void wear_pcm_write(WearPcm *pcm, uint32_t value);

#endif
