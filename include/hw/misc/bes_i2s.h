/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_MISC_BES_I2S_H
#define HW_MISC_BES_I2S_H

#include "hw/misc/bes_codec.h"

#define TYPE_BES_I2S "bes.i2s"
OBJECT_DECLARE_SIMPLE_TYPE(BesI2sState, BES_I2S)

struct BesI2sState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[0x400 / 4];
    Clock *bclk;
    WearPcm *pcm;
    BesCodecFifo tx;
    QEMUTimer *timer;
    int64_t last_tick;
};

#endif
