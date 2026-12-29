/*
 * BES ISPI (Internal SPI) master for best1700
 *
 * This code is licensed under the GPL version 2 or later.
 */

#ifndef HW_MISC_BES_ISPI_H
#define HW_MISC_BES_ISPI_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_BES_ISPI "bes.ispi"
OBJECT_DECLARE_SIMPLE_TYPE(BesIspiState, BES_ISPI)

#define BES_ISPI_PMU_GPIOS  60      /* 1600 pins 82..141, 1700 pins 99..130 */

/* SYS and BTH have independent master FIFOs and chip selects.
 * They address the same PMU register file. */
typedef struct BesIspiPort {
    BesIspiState *owner;
    MemoryRegion iomem;         /* register window (0x1000) */

    uint32_t regs[0x1000 / 4];  /* plain storage for non-decoded regs */

    /* transaction state (see bes_ispi.c for the provenance) */
    uint32_t tx;                /* TX command word assembly (LE byte stream) */
    int      tx_cnt;            /* bytes collected (0-3) */
    uint32_t rx;                /* RX response shift register */
    int      rx_bits;           /* RX bits not yet popped */

    uint32_t ctrl;              /* +0x04: chip select in bits [10:7] */
    uint8_t page[16];
} BesIspiPort;

struct BesIspiState {
    SysBusDevice parent_obj;
    BesIspiPort ports[2];
    time_t rtc_delta;         /* shared by both masters across reset */
    bool best1600;            /* 8-bit address and slave paging */

    /* ISPI slaves (PMU, analog PHYs): a register file per chip select */
    uint16_t regs_slave[16][0x500];

    uint64_t pmu_gpio_in;       /* PMU GPIO input levels, survive reset */
    bool ac_on;                 /* VBUS at the PMU's AC_ON detector */
    uint16_t chg_events;        /* raw PMU charger edge latches */
    uint16_t pwr_key_irq;       /* PMU power key edge latches */
    bool pwr_key;               /* PMU reg 0x5E bit 9 (hal_gpio 164) */
    QEMUTimer gpadc_timer;      /* 1600 ADC conversion / interval clock */
    uint32_t gpadc_mv[8];       /* GPADC channel inputs (mV), board wiring */
    uint64_t pmu_gpio_isr;      /* PMU GPIO interrupt status */
    qemu_irq pmu_out[BES_ISPI_PMU_GPIOS]; /* GPIO outputs on the PMU */
    qemu_irq pmu_irq;           /* the PMU's interrupt line */
};

#endif
