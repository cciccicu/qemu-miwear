/* BMI270 FIFO framing shared by SPI controllers.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SENSOR_BMI270_FIFO_H
#define HW_SENSOR_BMI270_FIFO_H

/* A headerless sample always includes all enabled FIFO sources, even
 * when only one of the two sampling clocks fired this tick. */
static inline unsigned bmi270_fifo_axes(uint8_t config, uint8_t power)
{
    return ((config & BIT(6)) && (power & BIT(2)) ? BIT(6) : 0) |
           ((config & BIT(7)) && (power & BIT(1)) ? BIT(7) : 0);
}

static inline unsigned bmi270_fifo_size(uint8_t config, uint8_t power,
                                        uint8_t header)
{
    if (!(config & BIT(4))) {
        return bmi270_fifo_axes(config, power) == 0xc0 ? 12 : 6;
    }
    if (header == 0x48) {
        return 5;
    }
    return (header & 0x0c) == 0x0c ? 13 : 7;
}

static inline bool bmi270_fifo_reconfigured(uint8_t config, unsigned addr,
                                            uint8_t change)
{
    return (addr == 0x49 && (change & BIT(4))) ||
           (!(config & BIT(4)) && ((addr == 0x49 && (change & 0xc0)) ||
                                   (addr == 0x7d && (change & 6))));
}

#endif
