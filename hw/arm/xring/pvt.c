/*
 * XRING process/voltage/temperature monitor, temperature channel.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "t1.h"

#define PVT_READY      BIT(0)
#define PVT_INT_EN     (0x04 / 4)
#define PVT_INT_MASK   (0x08 / 4)
#define PVT_RAW        (0x18 / 4)
#define PVT_DATA       (0x34 / 4)

static void pvt_update(XRingPvt *p)
{
    /* The polling driver masks READY and tests the raw bit. */
    uint32_t pending = p->reg[PVT_RAW] & ~p->reg[PVT_INT_MASK];

    p->reg[0x0c / 4] = pending;
    qemu_set_irq(p->irq, (p->reg[PVT_INT_EN] & 1) && pending);
}

static void pvt_done(void *opaque)
{
    XRingPvt *p = opaque;

    p->reg[PVT_DATA] = p->sample;
    p->reg[PVT_RAW] |= PVT_READY;
    p->samples++;
    pvt_update(p);
}

uint32_t xring_pvt_read(XRingState *s, uint32_t offset)
{
    XRingPvt *p = &s->pvt;

    if (offset == 0x34) {
        p->reads++;
    }
    return p->reg[offset / 4];
}

void xring_pvt_write(XRingState *s, uint32_t offset, uint32_t value)
{
    XRingPvt *p = &s->pvt;

    switch (offset) {
    case 0x0c:
    case 0x18:
    case 0x34:
        return;
    case 0x14:
        p->reg[PVT_RAW] &= ~value;
        break;
    case 0x30:
        p->reg[PVT_RAW] &= ~PVT_READY;
        p->reg[offset / 4] = value;
        timer_del(&p->clock);
        if (value & 1) {
            /* Sample on start. Approximate single-conversion latency. */
            p->sample = p->input;
            timer_mod(&p->clock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      40 * SCALE_US);
        }
        break;
    default:
        p->reg[offset / 4] = value;
        break;
    }
    pvt_update(p);
}

void xring_pvt_reset(XRingState *s)
{
    XRingPvt *p = &s->pvt;

    timer_del(&p->clock);
    memset(p->reg, 0, sizeof(p->reg));
    p->samples = p->reads = 0;
    pvt_update(p);
}

static void pvt_set(Object *obj, Visitor *v, const char *name,
                    void *opaque, Error **errp)
{
    int64_t value;

    if (!visit_type_int(v, name, &value, errp)) {
        return;
    }
    if (value < 0 || value > 1023) {
        error_setg(errp, "expected 10-bit temperature sensor code");
        return;
    }
    XRING_MACHINE(obj)->pvt.input = value;
}

void xring_pvt_status(XRingState *s, QDict *d)
{
    XRingPvt *p = &s->pvt;

    qdict_put_int(d, "pvt_samples", p->samples);
    qdict_put_int(d, "pvt_reads", p->reads);
    qdict_put_int(d, "pvt_input", p->input);
    qdict_put_int(d, "pvt_last", p->reg[PVT_DATA]);
}

void xring_pvt_init(XRingState *s)
{
    XRingPvt *p = &s->pvt;

    p->input = 258; /* Approximately 25 C in the firmware polynomial */
    p->irq = qdev_get_gpio_in(DEVICE(&s->cpu), 69);
    timer_init_ns(&p->clock, QEMU_CLOCK_VIRTUAL, pvt_done, p);
    object_property_add(OBJECT(s), "pvt-input", "int", NULL,
                        pvt_set, NULL, NULL);
}
