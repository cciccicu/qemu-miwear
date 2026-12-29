/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_SENSOR_MSPC120_H
#define HW_SENSOR_MSPC120_H

#define TYPE_MSPC120 "mspc120"

void mspc120_environment(Object *obj, int32_t pa, int32_t centi_c);
void mspc120_status(Object *obj, QDict *d);

#endif
