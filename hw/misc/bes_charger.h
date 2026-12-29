/*
 * AC_ON detector shared by the BES PMU and the integrated ISPI variants.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_BES_CHARGER_H
#define HW_MISC_BES_CHARGER_H

/* charger detection, SDK reg_pmu_best1503.h */
#define BES_PMU_REG_CHARGER_CFG 0x05
#define BES_PMU_AC_ON_IN_EN     0x0200
#define BES_PMU_AC_ON_OUT_EN    0x0400
#define BES_PMU_CHARGE_IN_MSK   0x0800
#define BES_PMU_CHARGE_OUT_MSK  0x1000
#define BES_PMU_AC_ON           0x0004
#define BES_PMU_AC_ON_DET_IN    0x0001
#define BES_PMU_AC_ON_DET_OUT   0x0002

static inline uint16_t bes_charger_edge(uint16_t cfg, bool level)
{
    if (level && (cfg & BES_PMU_AC_ON_IN_EN)) {
        return BES_PMU_AC_ON_DET_IN;
    }
    if (!level && (cfg & BES_PMU_AC_ON_OUT_EN)) {
        return BES_PMU_AC_ON_DET_OUT;
    }
    return 0;
}

/* latched plug edges the firmware unmasked, as 0x5E bits 3 (in) / 4 (out) */
static inline uint16_t bes_charger_masked(uint16_t cfg, uint16_t events)
{
    uint16_t v = 0;

    if ((events & BES_PMU_AC_ON_DET_IN) &&
        (cfg & BES_PMU_CHARGE_IN_MSK)) {
        v |= 1 << 3;
    }
    if ((events & BES_PMU_AC_ON_DET_OUT) &&
        (cfg & BES_PMU_CHARGE_OUT_MSK)) {
        v |= 1 << 4;
    }
    return v;
}

#endif
