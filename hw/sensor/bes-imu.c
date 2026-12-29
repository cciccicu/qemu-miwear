/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "qemu/osdep.h"
#include "hw/sensor/bes-imu.h"
#include "hw/sensor/bes-input.h"

void bes_imu_motion(Object *obj, const int32_t *mg, const int32_t *mdps)
{
    BesImuState *s = BES_IMU(obj);

    if (mg) {
        memcpy(s->mg, mg, sizeof(s->mg));
    }
    if (mdps) {
        memcpy(s->mdps, mdps, sizeof(s->mdps));
    }
}

void bes_imu_status(Object *obj, QDict *d)
{
    BesImuState *s = BES_IMU(obj);

    bes_input_axes(d, "acceleration_mg", s->mg);
    bes_input_axes(d, "angular_rate_mdps", s->mdps);
    qdict_put_int(d, "imu_samples", s->accel_samples);
    qdict_put_int(d, "gyro_samples", s->gyro_samples);
    qdict_put_int(d, "imu_fifo_bytes", s->fifo_bytes);
}

static void bes_imu_init(Object *obj)
{
    BES_IMU(obj)->mg[2] = 1000;
}

static const TypeInfo bes_imu_types[] = {
    {
        .name = TYPE_BES_IMU,
        .parent = TYPE_SSI_PERIPHERAL,
        .instance_size = sizeof(BesImuState),
        .instance_init = bes_imu_init,
        .abstract = true,
    },
};

DEFINE_TYPES(bes_imu_types)
