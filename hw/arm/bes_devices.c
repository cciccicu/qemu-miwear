/*
 * BES board wiring for the application processor and sensor hub.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "hw/arm/bes_board.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/input/gpio_keys.h"
#include "hw/misc/bes_ispi.h"
#include "hw/misc/ram-haptic.h"
#include "hw/sensor/ak09919c.h"
#include "hw/sensor/bes-input.h"
#include "hw/sensor/mspc120.h"

void bes_connect_output(DeviceState *gpio, int gpio_count,
                        DeviceState *pmu, int pmu_base, int pin, qemu_irq sink)
{
    if (pin >= 0 && pin < gpio_count) {
        qdev_connect_gpio_out(gpio, pin, sink);
    } else if (pmu && pin >= pmu_base &&
               pin - pmu_base < BES_ISPI_PMU_GPIOS) {
        qdev_connect_gpio_out_named(pmu, "pmu-gpio-out", pin - pmu_base, sink);
    }
}

static Object *bes_add_i2c_device(I2CBus *bus, const BesBoardI2C *chip)
{
    I2CSlave *dev = i2c_slave_new(chip->type, chip->addr);

    if (chip->part_no) {
        qdev_prop_set_uint8(DEVICE(dev), "chip-id", chip->part_no);
    }
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
    return OBJECT(dev);
}

static void bes_connect_crown(BesMachineState *bms, DeviceState *gpio,
                              DeviceState *touch)
{
    const BesBoard *board = bms->board;
    qemu_irq irq = qdev_get_gpio_in(gpio, board->crown.irq);
    DeviceState *ots = bms->crown;

    if (board->crown.link != BES_CROWN_GPIO && !ots) {
        /* No sensor bus without the optional hub image. */
        return;
    }
    if (board->crown.link == BES_CROWN_GPIO) {
        ots = qdev_new(board->crown.type);
        qdev_prop_set_uint8(ots, "revision", board->crown.revision);
        qdev_realize_and_unref(ots, NULL, &error_fatal);
        qdev_connect_gpio_out(gpio, board->crown.cs,
                              qdev_get_gpio_in_named(ots, "cs", 0));
        qdev_connect_gpio_out(gpio, board->crown.clk,
                              qdev_get_gpio_in_named(ots, "clk", 0));
        qdev_connect_gpio_out(gpio, board->crown.data,
                              qdev_get_gpio_in_named(ots, "sdi", 0));
        qdev_connect_gpio_out_named(ots, "sdo", 0,
                                    qdev_get_gpio_in(gpio, board->crown.data));
    }
    if (board->crown.active_low) {
        irq = qemu_irq_invert(irq);
    }
    qdev_connect_gpio_out_named(ots, "int", 0, irq);
    for (int i = 0; i < 2; i++) {
        int input = i ^ board->crown.reverse;
        qemu_irq wheel = qdev_get_gpio_in_named(ots, "wheel", input);

        qdev_connect_gpio_out_named(touch, "wheel", i, wheel);
    }
}

static DeviceState *bes_create_touch(const BesBoard *board, I2CBus *bus,
                                     DeviceState *lcdc)
{
    const BesBoardI2C *cfg = &board->touch;
    I2CSlave *tp = i2c_slave_new(cfg->type, cfg->addr);

    /* QOM links such as Hynitron's panel are immutable after realize. */
    if (lcdc && object_property_find(OBJECT(tp), "lcdc")) {
        object_property_set_link(OBJECT(tp), "lcdc", OBJECT(lcdc),
                                 &error_fatal);
    }
    qdev_prop_set_uint32(DEVICE(tp), "width", board->panel_width);
    qdev_prop_set_uint32(DEVICE(tp), "height", board->panel_height);
    if (cfg->part_no && object_property_find(OBJECT(tp), "part-no")) {
        qdev_prop_set_uint32(DEVICE(tp), "part-no", cfg->part_no);
    }
    if (cfg->part_no && object_property_find(OBJECT(tp), "hw-id")) {
        qdev_prop_set_uint32(DEVICE(tp), "hw-id", cfg->part_no);
    }
    if (object_property_find(OBJECT(tp), "reg-version") &&
        cfg->reg_version) {
        qdev_prop_set_uint32(DEVICE(tp), "reg-version", cfg->reg_version);
    }
    if (object_property_find(OBJECT(tp), "fw-version") &&
        cfg->fw_version) {
        qdev_prop_set_uint32(DEVICE(tp), "fw-version", cfg->fw_version);
    }
    if (cfg->project_id) {
        /* CST92xx: header at 0x7f60, added to the D21C info sum. */
        qdev_prop_set_uint32(DEVICE(tp), "info-header", 0x55aa55aa);
        qdev_prop_set_uint32(DEVICE(tp), "project-id", cfg->project_id);
        qdev_prop_set_uint32(DEVICE(tp), "fw-checksum", cfg->fw_checksum);
        qdev_prop_set_uint32(DEVICE(tp), "tx-num", cfg->tx);
        qdev_prop_set_uint32(DEVICE(tp), "rx-num", cfg->rx);
    }
    if (object_property_find(OBJECT(tp), "hyn92xx")) {
        qdev_prop_set_bit(DEVICE(tp), "hyn92xx", cfg->hyn92xx);
        qdev_prop_set_bit(DEVICE(tp), "swap-xy", cfg->swap_xy);
    }
    i2c_slave_realize_and_unref(tp, bus, &error_fatal);
    return DEVICE(tp);
}

static DeviceState *bes_create_nfc(const BesBoard *board, I2CBus *bus,
                                   DeviceState *gpio)
{
    I2CSlave *nfc = i2c_slave_new(board->nfc.type, board->nfc.addr);

    if (board->nfc_rom_version) {
        qdev_prop_set_uint32(DEVICE(nfc), "hw-major",
                             board->nfc_rom_version);
    }
    if (board->nfc_fw_version) {
        qdev_prop_set_uint32(DEVICE(nfc), "fw-version",
                             board->nfc_fw_version);
    }
    i2c_slave_realize_and_unref(nfc, bus, &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(nfc), "data-ready", 0,
                                qdev_get_gpio_in(gpio, board->nfc.irq_gpio));
    return DEVICE(nfc);
}

static void bes_attach_light(BesMachineState *bms, I2CBus *bus)
{
    Object *light = bes_add_i2c_device(bus, &bms->board->light);

    if (object_dynamic_cast(light, "hx322x")) {
        bms->light_input = (BesAnalogInput) {
            light, hx322x_light, hx322x_status,
        };
    } else if (object_dynamic_cast(light, "w1150.als")) {
        bms->light_input = (BesAnalogInput) {
            light, w1150_light, w1150_status,
        };
    } else if (object_dynamic_cast(light, "ltr308")) {
        bms->light_input = (BesAnalogInput) {
            light, ltr308_light, ltr308_status,
        };
    }
}

void bes_board_ap_devices(BesMachineState *bms, I2CBus **i2c, DeviceState *gpio,
                          DeviceState *lcdc, int gpio_count,
                          DeviceState *pmu, int pmu_base)
{
    const BesBoard *board = bms->board;
    const BesBoardI2C *touch = &board->touch;
    const BesBoardI2C *amp = &board->amplifier;
    const BesBoardI2C *haptic = &board->haptic;

    if (board->lcd_reset_gpio) {
        bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                           board->lcd_reset_gpio,
                           qdev_get_gpio_in_named(lcdc, "reset-n", 0));
    }
    if (touch->type) {
        DeviceState *tp = bes_create_touch(board, i2c[touch->bus], lcdc);

        if (board->crown.type) {
            bes_connect_crown(bms, gpio, tp);
        }
        if (touch->irq_gpio >= 0) {
            qemu_irq irq = qdev_get_gpio_in(gpio, touch->irq_gpio);

            qdev_connect_gpio_out_named(tp, "irq", 0, irq);
        }
        if (touch->reset_gpio >= 0) {
            bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                               touch->reset_gpio,
                               qdev_get_gpio_in_named(tp, "reset", 0));
        }
    }
    if (amp->type) {
        i2c_slave_create_simple(i2c[amp->bus], amp->type, amp->addr);
    }
    if (haptic->type) {
        bms->haptic = bes_add_i2c_device(i2c[haptic->bus], haptic);
    }
    if (board->light.type) {
        bes_attach_light(bms, i2c[board->light.bus]);
    }
    if (board->nfc.type) {
        DeviceState *nfc = bes_create_nfc(board, i2c[board->nfc.bus], gpio);

        if (board->nfc_ven_gpio >= 0) {
            bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                               board->nfc_ven_gpio,
                               qdev_get_gpio_in_named(nfc, "ven", 0));
        }
    }
}

void bes_board_sensor_i2c(BesMachineState *bms, unsigned index, I2CBus *bus)
{
    const BesBoard *board = bms->board;

    if (board->crown.link == BES_CROWN_I2C && board->crown.bus == index) {
        bms->crown = DEVICE(i2c_slave_create_simple(bus, board->crown.type,
                                                     board->crown.addr));
    }
    for (size_t i = 0; i < ARRAY_SIZE(board->sensor_i2c); i++) {
        const BesBoardI2C *chip = &board->sensor_i2c[i];
        Object *dev;

        if (!chip->type || chip->bus != index) {
            continue;
        }
        dev = bes_add_i2c_device(bus, chip);
        if (object_dynamic_cast(dev, TYPE_RAM_HAPTIC)) {
            bms->haptic = dev;
        } else if (object_dynamic_cast(dev, TYPE_AK09919C)) {
            bms->mag_input = dev;
        } else if (object_dynamic_cast(dev, TYPE_MSPC120)) {
            bms->baro_input = (BesAnalogInput) {
                dev, mspc120_environment, mspc120_status,
            };
        } else if (object_dynamic_cast(dev, "icp10125")) {
            bms->baro_input = (BesAnalogInput) {
                dev, icp10125_environment, icp10125_status,
            };
        } else if (object_dynamic_cast(dev, "dps310")) {
            bms->baro_input = (BesAnalogInput) {
                dev, dps310_environment, dps310_status,
            };
        }
    }
}

DeviceState *bes_board_create_keys(const BesBoard *board)
{
    DeviceState *dev;
    QList *qcodes;
    uint32_t active_low = 0;
    int n;

    if (!board->keys[0].name) {
        return NULL;
    }
    dev = qdev_new(TYPE_GPIO_KEYS);
    qcodes = qlist_new();
    for (n = 0; n < BES_BOARD_MAX_KEYS && board->keys[n].name; n++) {
        qlist_append_int(qcodes, board->keys[n].qcode);
        if (board->keys[n].active_low) {
            active_low |= 1u << n;
        }
    }
    qdev_prop_set_array(dev, "qcodes", qcodes);
    qdev_prop_set_uint32(dev, "active-low", active_low);
    qdev_realize_and_unref(dev, NULL, &error_fatal);
    return dev;
}
