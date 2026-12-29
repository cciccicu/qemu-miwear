/* Shared BES Cortex-M55 application processor */
#ifndef HW_ARM_BES_M55_H
#define HW_ARM_BES_M55_H

#include "hw/core/boards.h"
#include "hw/core/clock.h"
#include "hw/arm/bes_board.h"
#include "hw/i2c/i2c.h"

#define TYPE_BEST1600_IDAU "best1600-idau"
#define TYPE_BEST1700_IDAU "best1700-idau"
DeviceState *bes_m55_create(MachineState *machine, MemoryRegion *sysmem,
                            Clock *sysclk, Clock *refclk, int num_irq,
                            const char *idau_type);
void bes_m55_system_regs(DeviceState *dev);
void bes_m55_add_mpc(MemoryRegion *parent, hwaddr offset);

void bes_m55_gpadc(const BesBoard *board, DeviceState *ispi);
void bes_m55_keys(const BesBoard *board, DeviceState *gpio, DeviceState *ispi,
                  int pmu_first, int power_pin);
void bes_m55_emmc(MemoryRegion *bus, hwaddr base, qemu_irq irq,
                  uint32_t serial, uint32_t dma_rate);

void bes_m55_display(MachineState *ms, const BesBoard *board, DeviceState *lcdc,
                     MemoryRegion *bus, hwaddr lcdc_base, hwaddr dsi_base,
                     qemu_irq lcdc_irq, qemu_irq dsi_irq, qemu_irq te_gpio);
void bes_m55_gpu(MemoryRegion *bus, hwaddr base, MemoryRegion *sysmem,
                 qemu_irq irq, uint32_t revision, uint32_t cid);

#endif
