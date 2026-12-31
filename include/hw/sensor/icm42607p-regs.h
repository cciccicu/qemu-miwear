/* ICM-42607-P register map, sample timing and FIFO encoding.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SENSOR_ICM42607P_REGS_H
#define HW_SENSOR_ICM42607P_REGS_H

#include "qemu/bswap.h"

#define MCLK_RDY          0x00
#define SIGNAL_PATH_RESET 0x02
#define INT_CONFIG        0x06
#define TEMP_DATA         0x09
#define ACCEL_DATA        0x0b
#define GYRO_DATA         0x11
#define PWR_MGMT0         0x1f
#define GYRO_CONFIG0      0x20
#define ACCEL_CONFIG0     0x21
#define FIFO_CONFIG1      0x28
#define FIFO_CONFIG2      0x29
#define FIFO_CONFIG3      0x2a
#define INT_SOURCE0       0x2b
#define FIFO_LOST_PKT     0x2f
#define INTF_CONFIG0      0x35
#define INT_STATUS_DRDY   0x39
#define INT_STATUS        0x3a
#define FIFO_COUNT        0x3d
#define FIFO_DATA         0x3f
#define WHO_AM_I          0x75
#define BLK_SEL_W         0x79
#define MADDR_W           0x7a
#define M_W               0x7b
#define BLK_SEL_R         0x7c
#define MADDR_R           0x7d
#define M_R               0x7e

/* MREG1 */
#define TMST_CONFIG1      0x00
#define FIFO_CONFIG5      0x01
#define FIFO_CONFIG6      0x02

#define IRQ_RESET_DONE    BIT(4)
#define IRQ_DATA_READY    BIT(3)
#define IRQ_THRESHOLD     BIT(2)
#define IRQ_FULL          BIT(1)

#define FIFO_BYPASS       BIT(0)
#define FIFO_STOP_ON_FULL BIT(1)
#define FIFO_ACCEL        BIT(0)
#define FIFO_GYRO         BIT(1)
#define FIFO_HIRES        BIT(3)
#define FIFO_RESUME       BIT(4)
#define FIFO_GE           BIT(5)
#define DATA_BE           BIT(4)
#define COUNT_BE          BIT(5)
#define COUNT_RECORDS     BIT(6)
#define HEADER_EMPTY      BIT(7)
#define HEADER_ACCEL      BIT(6)
#define HEADER_GYRO       BIT(5)
#define HEADER_HIRES      BIT(4)
#define HEADER_TMST       BIT(3)

static inline void icm_store(uint8_t *dst, uint16_t val, bool be)
{
    if (be) {
        stw_be_p(dst, val);
    } else {
        stw_le_p(dst, val);
    }
}

static inline void icm_convert(uint8_t *dst, const int32_t v[3], int fs, bool be)
{
    for (unsigned i = 0; i < 3; i++) {
        int scaled = (int64_t)v[i] * 32768 / fs;

        /* -32768 marks an unavailable sample. */
        icm_store(dst + i * 2, CLAMP(scaled, -32767, 32767), be);
    }
}

static inline unsigned icm_packet_size(uint8_t header)
{
    if (header & HEADER_HIRES) {
        return 20;
    }
    return (header & HEADER_ACCEL) && (header & HEADER_GYRO) ? 16 : 8;
}

static inline int64_t icm_next(uint8_t cfg, bool enabled, int max_odr,
                               int64_t now)
{
    int code = cfg & 0xf;

    /* 5..15 = 1600 Hz through 1.5625 Hz, halved at each step. */
    return enabled && code >= 5 && code <= max_odr ?
           now + (INT64_C(625000) << (code - 5)) : INT64_MAX;
}

static inline void icm_set_rate(uint8_t *r, unsigned reg, uint8_t value,
                                int64_t now, int64_t *acc, int64_t *gyr)
{
    uint8_t change = r[reg] ^ value;

    r[reg] = value;
    if (reg == ACCEL_CONFIG0 || (reg == PWR_MGMT0 && (change & 3))) {
        *acc = icm_next(r[ACCEL_CONFIG0], r[PWR_MGMT0] & 2, 15, now);
    }
    if (reg == GYRO_CONFIG0 || (reg == PWR_MGMT0 && (change & 12))) {
        *gyr = icm_next(r[GYRO_CONFIG0], (r[PWR_MGMT0] & 12) == 12, 12, now);
    }
}

static inline unsigned icm_packet(const uint8_t *r, const uint8_t *bank,
                                  bool accel, bool gyro, int64_t now,
                                  uint8_t packet[20])
{
    uint8_t config = bank[FIFO_CONFIG5];
    bool be = r[INTF_CONFIG0] & DATA_BE;
    bool hires = config & FIFO_HIRES;

    accel &= (config & FIFO_ACCEL) != 0;
    gyro &= (config & FIFO_GYRO) != 0;
    if ((!accel && !gyro) || (r[FIFO_CONFIG1] & FIFO_BYPASS)) {
        return 0;
    }
    if (accel) {
        packet[0] |= HEADER_ACCEL;
        memcpy(packet + 1, r + ACCEL_DATA, 6);
    }
    if (gyro) {
        packet[0] |= HEADER_GYRO;
        memcpy(packet + ((accel || hires) ? 7 : 1), r + GYRO_DATA, 6);
    }
    if (hires) {
        packet[0] |= HEADER_HIRES;
    }
    if (hires || (accel && gyro)) {
        unsigned tick = bank[TMST_CONFIG1] & BIT(3) ? 16000 : 1000;

        /* Nominal 25 C (zero). Fine bits are zero at 16-bit precision. */
        if (bank[TMST_CONFIG1] & BIT(0)) {
            packet[0] |= HEADER_TMST;
            icm_store(packet + (hires ? 15 : 14), now / tick, be);
        }
    }
    return icm_packet_size(packet[0]);
}

#endif
