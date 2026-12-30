/*
 * BES machine properties for sensor inputs and peripheral observations.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "qemu/timer.h"
#include "hw/arm/bes_board.h"
#include "hw/misc/ram-haptic.h"
#include "hw/sensor/bes-input.h"

static void bes_haptic_status(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    QDict *d = qdict_new();
    QObject *out = QOBJECT(d);

    ram_haptic_status(BES_MACHINE(obj)->haptic, d);
    visit_type_any(v, name, &out, errp);
    qobject_unref(out);
}

static void bes_sensor_status(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    BesMachineState *bms = BES_MACHINE(obj);
    QDict *d = qdict_new();
    QObject *output = QOBJECT(d);

    qdict_put_int(d, "virtual_ms", qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL));
    if (bms->imu_input) {
        bes_imu_status(bms->imu_input, d);
    }
    if (bms->gnss) {
        bes_gnss_status(bms->gnss, d);
    }
    if (bms->mag_input) {
        ak09919c_status(bms->mag_input, d);
    }
    if (bms->baro_input.dev) {
        bms->baro_input.status(bms->baro_input.dev, d);
    }
    if (bms->light_input.dev) {
        bms->light_input.status(bms->light_input.dev, d);
    }
    visit_type_any(v, name, &output, errp);
    qobject_unref(output);
}

enum {
    MOTION_ACCEL = BIT(0),
    MOTION_GYRO = BIT(1),
    MOTION_MAG = BIT(2),
    MOTION_ALL = MOTION_ACCEL | MOTION_GYRO | MOTION_MAG,
};

static bool read_axes(int32List **cursor, int32_t axes[3], int32_t limit,
                      const char *name, Error **errp)
{
    for (int i = 0; i < 3; i++) {
        int32List *p = *cursor;

        if (!p || p->value < -limit || p->value > limit) {
            error_setg(errp, "%s expects three axes in [%d, %d]",
                       name, -limit, limit);
            return false;
        }
        axes[i] = p->value;
        *cursor = p->next;
    }
    return true;
}

static void bes_motion_set(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    BesMachineState *bms = BES_MACHINE(obj);
    unsigned fields = GPOINTER_TO_UINT(opaque);
    g_autoptr(int32List) values = NULL;
    int32List *p;
    int32_t mg[3], mdps[3], nt[3];

    /* Validate the whole sample before updating either chip. */
    if (!visit_type_int32List(v, name, &values, errp)) {
        return;
    }
    p = values;
    if ((fields & MOTION_ACCEL) &&
        !read_axes(&p, mg, 16000, "acceleration-mg", errp)) {
        return;
    }
    if ((fields & MOTION_GYRO) &&
        !read_axes(&p, mdps, 2000000, "angular-rate-mdps", errp)) {
        return;
    }
    if ((fields & MOTION_MAG) &&
        !read_axes(&p, nt, 4912000, "magnetic-nt", errp)) {
        return;
    }
    if (p) {
        error_setg(errp, "%s: too many axes", name);
        return;
    }
    if (fields & (MOTION_ACCEL | MOTION_GYRO)) {
        bes_imu_motion(bms->imu_input, fields & MOTION_ACCEL ? mg : NULL,
                       fields & MOTION_GYRO ? mdps : NULL);
    }
    if (fields & MOTION_MAG) {
        ak09919c_field(bms->mag_input, nt);
    }
}

static void bes_barometer_set(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    BesAnalogInput *input = opaque;
    g_autoptr(int32List) p = NULL;

    if (!visit_type_int32List(v, name, &p, errp)) {
        return;
    }
    if (!p || !p->next || p->next->next ||
        p->value < 30000 || p->value > 110000 ||
        p->next->value < -4000 || p->next->value > 8500) {
        error_setg(errp, "barometer expects [30000..110000 Pa, "
                   "-4000..8500 centi-degrees C]");
        return;
    }
    input->set(input->dev, p->value, p->next->value);
}

static void bes_light_set(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    BesAnalogInput *input = opaque;
    g_autoptr(int32List) p = NULL;

    if (!visit_type_int32List(v, name, &p, errp)) {
        return;
    }
    if (!p || !p->next || p->next->next ||
        p->value < 0 || p->value > UINT16_MAX ||
        p->next->value < 0 || p->next->value > UINT16_MAX) {
        error_setg(errp, "light-adc expects two unsigned 16-bit channels");
        return;
    }
    input->set(input->dev, p->value, p->next->value);
}

void bes_register_inputs(BesMachineState *bms)
{
    Object *machine = OBJECT(bms);

    if (bms->haptic) {
        object_property_add(machine, "haptic-status", "any",
                            bes_haptic_status, NULL, NULL, NULL);
    }
    if (bms->imu_input) {
        object_property_add(machine, "acceleration-mg", "int32List", NULL,
                            bes_motion_set, NULL,
                            GUINT_TO_POINTER(MOTION_ACCEL));
        object_property_add(machine, "angular-rate-mdps", "int32List", NULL,
                            bes_motion_set, NULL,
                            GUINT_TO_POINTER(MOTION_GYRO));
    }
    if (bms->mag_input) {
        object_property_add(machine, "magnetic-nt", "int32List", NULL,
                            bes_motion_set, NULL,
                            GUINT_TO_POINTER(MOTION_MAG));
    }
    if (bms->imu_input && bms->mag_input) {
        object_property_add(machine, "motion-sample", "int32List", NULL,
                            bes_motion_set, NULL,
                            GUINT_TO_POINTER(MOTION_ALL));
    }
    if (bms->baro_input.dev) {
        object_property_add(machine, "barometer", "int32List", NULL,
                            bes_barometer_set, NULL, &bms->baro_input);
    }
    if (bms->light_input.dev) {
        object_property_add(machine, "light-adc", "int32List", NULL,
                            bes_light_set, NULL, &bms->light_input);
    }
    if (bms->imu_input || bms->mag_input || bms->baro_input.dev ||
        bms->light_input.dev || bms->gnss) {
        object_property_add(machine, "sensor-status", "any",
                            bes_sensor_status, NULL, NULL, NULL);
    }
}
