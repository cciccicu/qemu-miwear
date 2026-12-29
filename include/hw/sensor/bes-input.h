/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_SENSOR_BES_INPUT_H
#define HW_SENSOR_BES_INPUT_H

#include "qobject/qdict.h"
#include "qobject/qlist.h"

/* Chip coordinates, not the screen orientation. Changes affect the next
 * conversion; no input synthesizes a measurement-ready event. */
void bes_imu_motion(Object *obj, const int32_t *mg, const int32_t *mdps);
void ak09919c_field(Object *obj, const int32_t nt[3]);
void dps310_environment(Object *obj, int32_t pa, int32_t centi_c);
void hx322x_light(Object *obj, int32_t ambient, int32_t infrared);

void bes_imu_status(Object *obj, QDict *d);
void ak09919c_status(Object *obj, QDict *d);
void dps310_status(Object *obj, QDict *d);
void hx322x_status(Object *obj, QDict *d);

void icp10125_environment(Object *obj, int32_t pa, int32_t centi_c);
void icp10125_status(Object *obj, QDict *d);
void w1150_light(Object *obj, int32_t ambient, int32_t infrared);
void w1150_status(Object *obj, QDict *d);
void ltr308_light(Object *obj, int32_t ambient, int32_t infrared);
void ltr308_status(Object *obj, QDict *d);

static inline void bes_light_status(QDict *d, uint16_t ambient,
                                    uint16_t infrared, uint64_t samples)
{
    QList *adc = qlist_new();

    qlist_append_int(adc, ambient);
    qlist_append_int(adc, infrared);
    qdict_put(d, "light_adc", adc);
    qdict_put_int(d, "light_samples", samples);
}

static inline void bes_input_axes(QDict *d, const char *name, const int32_t v[3])
{
    QList *axes = qlist_new();

    for (unsigned i = 0; i < 3; i++) {
        qlist_append_int(axes, v[i]);
    }
    qdict_put(d, name, axes);
}

#endif
