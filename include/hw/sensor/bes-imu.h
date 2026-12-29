/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_SENSOR_BES_IMU_H
#define HW_SENSOR_BES_IMU_H

#include "hw/ssi/ssi.h"

/*
 * A physical stimulus outlives chip resets. Each device implements its own
 * conversions, output registers, FIFO and interrupts. Count conversions
 * separately from the bytes the guest actually removed from the FIFO.
 */
#define TYPE_BES_IMU "bes-spi-imu"
OBJECT_DECLARE_SIMPLE_TYPE(BesImuState, BES_IMU)

struct BesImuState {
    SSIPeripheral parent_obj;
    int32_t mg[3], mdps[3];
    uint64_t accel_samples, gyro_samples, fifo_bytes;
};

#define VMSTATE_BES_IMU_INPUT(field, state)             \
    VMSTATE_INT32_ARRAY(field.mg, state, 3),            \
    VMSTATE_INT32_ARRAY(field.mdps, state, 3),          \
    VMSTATE_UINT64(field.accel_samples, state),         \
    VMSTATE_UINT64(field.gyro_samples, state),          \
    VMSTATE_UINT64(field.fifo_bytes, state)

#endif
