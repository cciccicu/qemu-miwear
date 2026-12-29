/*
 * BES sensor-hub SPI and its DMA requests on BEST1502 and BEST1600.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/bes_board.h"
#include "hw/misc/bes_dma.h"
#include "hw/ssi/pl022.h"
#include "hw/ssi/ssi.h"
#include "system/address-spaces.h"

/*
 * N62 SENS hal_dma_open at 0x67e87c and o65 SENS 0x26120c90:
 * IRQ 2, RX/TX requests 6/7 for SPI0 and 8/9 for SPILCD.
 */
DeviceState *bes_sensor_dma(BesMachineState *bms, DeviceState *sens,
                            DeviceState *gpio, uint32_t dma_base,
                            uint32_t spi_base)
{
    const BesBoard *board = bms->board;
    DeviceState *dma = qdev_new(TYPE_BES_DMA);

    object_property_set_link(OBJECT(dma), "downstream",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dma), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dma), 0, dma_base);
    sysbus_connect_irq(SYS_BUS_DEVICE(dma), 0, qdev_get_gpio_in(sens, 2));
    for (int i = 0; i < 2; i++) {
        DeviceState *spi = qdev_new(TYPE_PL022);
        int req = 6 + 2 * i;

        qdev_prop_set_bit(spi, "bes-ssp", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(spi), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(spi), 0, spi_base + i * 0x1000);
        for (int j = 0; j < 2; j++) {
            qdev_connect_gpio_out_named(spi, "dma", j,
                qdev_get_gpio_in_named(dma, "dma-req", req + j));
        }
        qdev_connect_gpio_out_named(dma, "tx-done", req + 1,
            qdev_get_gpio_in_named(spi, "tx-done", 0));
        bes_gnss_spi(bms, i, gpio, spi);
        if (board->imu.type && board->imu.bus == i) {
            DeviceState *imu = qdev_new(board->imu.type);

            if (board->imu.chip_id) {
                qdev_prop_set_uint8(imu, "chip-id", board->imu.chip_id);
            }
            ssi_realize_and_unref(imu, PL022(spi)->ssi, &error_fatal);
            qemu_irq cs = qdev_get_gpio_in_named(imu, SSI_GPIO_CS, 0);
            if (board->imu.cs_gpio) {
                qdev_connect_gpio_out(gpio, board->imu.cs_gpio, cs);
            } else {
                qdev_connect_gpio_out_named(spi, "cs0", 0, cs);
            }
            qdev_connect_gpio_out(imu, 0,
                qdev_get_gpio_in(gpio, board->imu.irq_gpio));
            bms->imu_input = OBJECT(imu);
        }
    }
    return dma;
}
