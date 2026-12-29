/*
 * BES PSC (power sequence controller) for best1503
 *
 * This code is licensed under the GPL version 2 or later.
 */

#ifndef HW_MISC_BES_PSC_H
#define HW_MISC_BES_PSC_H

#include "hw/core/sysbus.h"

#define TYPE_BES_PSC "bes.psc"
OBJECT_DECLARE_SIMPLE_TYPE(BesPscState, BES_PSC)

typedef struct BesPscDomain {
    uint64_t cpuid;
    QEMUTimer *wake_timer;
    const uint32_t *vtor;
    bool off;
} BesPscDomain;

struct BesPscState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    BesPscDomain mcu;
    BesPscDomain sens;

    uint32_t regs[0x100 / 4];
};

void bes_psc_connect_sens(BesPscState *psc, uint64_t cpuid,
                          const uint32_t *vtor);

#endif
