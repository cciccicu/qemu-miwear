/*
 * BES sensor-hub SPI devices and the BEST1502/BEST1600 DMA requests.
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

static Object *bes_sensor_spi(Object *parent, const char *name,
                              DeviceState *gpio, DeviceState *spi,
                              const BesBoardSpi *cfg)
{
    DeviceState *sensor = qdev_new(cfg->type);
    qemu_irq cs;

    if (parent) {
        object_property_add_child(parent, name, OBJECT(sensor));
    }
    if (cfg->chip_id) {
        qdev_prop_set_uint8(sensor, "chip-id", cfg->chip_id);
    }
    ssi_realize_and_unref(sensor, PL022(spi)->ssi, &error_fatal);
    cs = qdev_get_gpio_in_named(sensor, SSI_GPIO_CS, 0);
    if (cfg->cs_gpio) {
        qdev_connect_gpio_out(gpio, cfg->cs_gpio, cs);
    } else {
        qdev_connect_gpio_out_named(spi, "cs0", 0, cs);
    }
    qdev_connect_gpio_out(sensor, 0, qdev_get_gpio_in(gpio, cfg->irq_gpio));
    return OBJECT(sensor);
}

void bes_board_sensor_spi(BesMachineState *bms, unsigned index,
                          DeviceState *gpio, DeviceState *spi)
{
    const BesBoard *board = bms->board;

    if (board->optical.type && board->optical.bus == index) {
        bes_sensor_spi(OBJECT(bms), "optical", gpio, spi, &board->optical);
    }
    if (board->imu.type && board->imu.bus == index) {
        bms->imu_input = bes_sensor_spi(NULL, NULL, gpio, spi, &board->imu);
    }
}

/*
 * N62 SENS hal_dma_open at 0x67e87c and o65 SENS 0x26120c90:
 * IRQ 2, RX/TX requests 6/7 for SPI0 and 8/9 for SPILCD.
 */
DeviceState *bes_sensor_dma(BesMachineState *bms, DeviceState *sens,
                            DeviceState *gpio, uint32_t dma_base,
                            uint32_t spi_base)
{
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
        bes_board_sensor_spi(bms, i, gpio, spi);
    }
    return dma;
}
