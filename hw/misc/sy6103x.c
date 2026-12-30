/*
 * Silergy SY6103X single-cell battery charger (I2C)
 *
 * No datasheet; the register use is the REDMI Watch 6 (p65) AP driver's
 * (charger probe sub_C4DE158 on I2C0, address 0x07, 400 kHz):
 *   0x60     chip id, the probe (sub_C4F443C) wants 0x98
 *   0x08     status, bits [4:3] the charge state (sub_C4F3C50:
 *            0 not charging, 1 pre-charge, 2 fast charge, 3 done), bit 2
 *            power good (the Band 9 Pro driver logs its changes as "dpm",
 *            sub_C4FD340)
 *   0x00..   configuration the probe writes from its table
 *            (register, keep mask, value) and reads back
 * A register pointer write starts every transfer; reads and writes then
 * walk consecutive registers. Writes are stored.
 *
 * The input lines are the board's: "vbus" = a charger is plugged in,
 * "full" = the cell is charged (charge done instead of fast charge).
 *
 * XRING T1 drivers use bit 1 for VBUS and program the active-low
 * enable, high-impedance switch and requested current. Keep their
 * status layout separate from the externally driven charge state.
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "hw/misc/sy6103x.h"
#include "trace.h"

#define SY_CONTROL          0x01
#define SY_CURRENT          0x02
#define SY_STATUS           0x08
#define SY_STATUS_VBUS      BIT(1)
#define SY_STATUS_PG        BIT(2)
#define SY_CHRG_FAST        (2 << 3)
#define SY_CHRG_DONE        (3 << 3)
#define SY_CHIP_ID          0x60
#define SY_CHIP_ID_VAL      0x98

static void sy6103x_defaults(SY6103XState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[SY_CHIP_ID] = SY_CHIP_ID_VAL;
}

bool sy6103x_charging(SY6103XState *s)
{
    if (s->mode == SY6103X_PROGRAMMED) {
        return s->vbus && !(s->regs[SY_CONTROL] & (BIT(3) | BIT(4)));
    }
    return s->vbus && !s->full;
}

/* Requested current, before thermal and analog input limits. */
int sy6103x_current_ma(SY6103XState *s)
{
    return sy6103x_charging(s) ? ((s->regs[SY_CURRENT] & 0x3f) + 1) * 8 : 0;
}

static uint8_t sy6103x_status(SY6103XState *s)
{
    if (!s->vbus) {
        return 0;
    }
    if (s->mode == SY6103X_PROGRAMMED) {
        return SY_STATUS_VBUS | (sy6103x_charging(s) ? SY_CHRG_FAST : 0);
    }
    return SY_STATUS_PG | (s->full ? SY_CHRG_DONE : SY_CHRG_FAST);
}

static int sy6103x_event(I2CSlave *i2c, enum i2c_event event)
{
    SY6103XState *s = SY6103X(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_set = false;
    }
    return 0;
}

static uint8_t sy6103x_recv(I2CSlave *i2c)
{
    SY6103XState *s = SY6103X(i2c);
    uint8_t reg = s->ptr++;
    uint8_t v = reg == SY_STATUS ? sy6103x_status(s) : s->regs[reg];

    s->reads++;
    trace_sy6103x_read(reg, v);
    return v;
}

static int sy6103x_send(I2CSlave *i2c, uint8_t data)
{
    SY6103XState *s = SY6103X(i2c);
    uint8_t reg;

    if (!s->ptr_set) {
        s->ptr = data;
        s->ptr_set = true;
        return 0;
    }
    reg = s->ptr++;
    s->writes++;
    trace_sy6103x_write(reg, data);
    if (s->mode == SY6103X_PROGRAMMED && reg == SY_CURRENT && (data & BIT(7))) {
        sy6103x_defaults(s);
    } else if (reg != SY_CHIP_ID && reg != SY_STATUS) {
        s->regs[reg] = data;
    }
    if (s->changed) {
        s->changed(s->opaque);
    }
    return 0;
}

static void sy6103x_reset(DeviceState *dev)
{
    SY6103XState *s = SY6103X(dev);

    sy6103x_defaults(s);
    s->reads = s->writes = 0;
    s->ptr = 0;
    s->ptr_set = false;
}

static void sy6103x_vbus(void *opaque, int n, int level)
{
    SY6103X(opaque)->vbus = level;
}

static void sy6103x_full(void *opaque, int n, int level)
{
    SY6103X(opaque)->full = level;
}

static void sy6103x_init(Object *obj)
{
    qdev_init_gpio_in_named(DEVICE(obj), sy6103x_vbus, "vbus", 1);
    qdev_init_gpio_in_named(DEVICE(obj), sy6103x_full, "full", 1);
}

static void sy6103x_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = sy6103x_event;
    k->recv = sy6103x_recv;
    k->send = sy6103x_send;
    device_class_set_legacy_reset(dc, sy6103x_reset);
}

static const TypeInfo sy6103x_info = {
    .name = TYPE_SY6103X,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(SY6103XState),
    .instance_init = sy6103x_init,
    .class_init = sy6103x_class_init,
};

static void sy6103x_register_types(void)
{
    type_register_static(&sy6103x_info);
}

type_init(sy6103x_register_types)
