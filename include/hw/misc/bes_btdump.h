/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_MISC_BES_BTDUMP_H
#define HW_MISC_BES_BTDUMP_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_BES_BTDUMP "bes.btdump"
OBJECT_DECLARE_SIMPLE_TYPE(BesBtDumpState, BES_BTDUMP)

struct BesBtDumpState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    QEMUTimer timer;
    qemu_irq request;
    uint32_t enable;
    uint32_t dma;
    unsigned available;
};

#endif
