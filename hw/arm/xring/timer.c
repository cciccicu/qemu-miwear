/*
 * Marconi AP TIMER64 (2 MHz) and SP DesignWare timer (32 kHz).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "t1.h"

#define ENABLE    (1u << 0)
#define MASK      (1u << 1)
#define PERIODIC  (1u << 2)
#define PERIOD_NS 500

static void tick_irq(XRingTimer *t)
{
    qemu_set_irq(t->line, t->pending && !(t->ctrl & MASK));
}

static uint64_t tick_left(XRingTimer *t)
{
    if (t->ctrl & ENABLE) {
        uint64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - t->start;
        uint64_t elapsed = t->aon ?
            muldiv64(ns, XR_AONCLK, NANOSECONDS_PER_SECOND) : ns / PERIOD_NS;
        return t->count - MIN(elapsed, t->count);
    }
    return t->count;
}

static void tick_start(XRingTimer *t)
{
    t->count = t->load;
    t->start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (t->aon) {
        uint64_t ns = DIV_ROUND_UP((t->load + 1) * NANOSECONDS_PER_SECOND,
                                   XR_AONCLK);
        timer_mod(&t->clock, t->start + ns);
    } else if (t->load < (INT64_MAX - t->start) / PERIOD_NS) {
        timer_mod(&t->clock, t->start + (t->load + 1) * PERIOD_NS);
    } else {
        timer_del(&t->clock);
    }
}

static void tick_expire(void *opaque)
{
    XRingTimer *t = opaque;
    t->pending = true;
    t->irqs++;
    if (t->ctrl & PERIODIC) {
        tick_start(t);
    } else {
        t->count = 0;
        t->ctrl &= ~ENABLE;
    }
    tick_irq(t);
}

static uint64_t tick_read(void *opaque, hwaddr reg, unsigned size)
{
    XRingTimer *t = opaque;
    switch (reg) {
    case 0x00:
        return (uint32_t)t->load;
    case 0x04:
        return t->load >> 32;
    case 0x08:
        return (uint32_t)t->latch;
    case 0x0c:
        return t->latch >> 32;
    case 0x10:
        return t->ctrl;
    case 0x14:
        return t->pending;
    case 0x20:
        /* No clock-domain crossing delay. */
        return 0;
    default:
        return 0;
    }
}

static void tick_write(void *opaque, hwaddr reg, uint64_t value, unsigned size)
{
    XRingTimer *t = opaque;
    switch (reg) {
    case 0x00:
    case 0x04:
        t->load = deposit64(t->load, reg * 8, 32, value);
        break;
    case 0x10:
        if ((value ^ t->ctrl) & ENABLE) {
            if (value & ENABLE) {
                tick_start(t);
            } else {
                t->count = tick_left(t);
                timer_del(&t->clock);
            }
        }
        t->ctrl = value;
        tick_irq(t);
        break;
    case 0x18:
        if (value & 1) {
            t->latch = tick_left(t);
        }
        break;
    case 0x1c:
        if (value & 1) {
            t->pending = false;
            tick_irq(t);
        }
        break;
    }
}

/*
 * The SP uses channel 0 of a 32-bit DW APB timer. Its MASK and MODE
 * bits are the reverse of TIMER64, and reading EOI clears the IRQ.
 */
static uint32_t dw_ctrl(uint32_t value)
{
    return (value & 1) | ((value & 2) << 1) | ((value & 4) >> 1);
}

static uint64_t dw_read(void *opaque, hwaddr reg, unsigned size)
{
    XRingTimer *t = opaque;

    switch (reg) {
    case 0x0:
        return t->load;
    case 0x4:
        return tick_left(t);
    case 0x8:
        return dw_ctrl(t->ctrl);
    case 0xc:
        t->pending = false;
        tick_irq(t);
        return 0;
    case 0x10:
        return t->pending && !(t->ctrl & MASK);
    default:
        return 0;
    }
}

static void dw_write(void *opaque, hwaddr reg, uint64_t value, unsigned size)
{
    if (!reg) {
        tick_write(opaque, 0, value, size);
    } else if (reg == 8) {
        tick_write(opaque, 0x10, dw_ctrl(value), size);
    }
}

static const MemoryRegionOps dw_ops = {
    .read = dw_read,
    .write = dw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps tick_ops = {
    .read = tick_read,
    .write = tick_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tick_reset(XRingTimer *t)
{
    timer_del(&t->clock);
    t->pending = false;
    t->ctrl = t->irqs = t->count = t->latch = t->load = 0;
    tick_irq(t);
}

void xring_timer_reset(XRingState *s)
{
    tick_reset(&s->tick);
    tick_reset(&s->secure_tick);
    if (s->sensor.enabled) {
        tick_reset(&s->sensor.tick);
    }
}

static void tick_init(XRingState *s, XRingTimer *t, const char *name,
                      hwaddr offset, unsigned irq)
{
    DeviceState *cpu = t->aon ? DEVICE(&s->sensor.cpu) : DEVICE(&s->cpu);

    t->line = qdev_get_gpio_in(cpu, irq);
    timer_init_ns(&t->clock, QEMU_CLOCK_VIRTUAL, tick_expire, t);
    memory_region_init_io(&t->iomem, OBJECT(s), t->aon ? &dw_ops : &tick_ops,
                          t, name, 0x1000);
    memory_region_add_subregion(&s->apb, offset, &t->iomem);
}

void xring_timer_init(XRingState *s)
{
    tick_init(s, &s->tick, "xring.timer64-1", 0x40000, 10);
    tick_init(s, &s->secure_tick, "xring.timer64-0", 0x30000, 4);
    if (s->sensor.enabled) {
        s->sensor.tick.aon = true;
        tick_init(s, &s->sensor.tick, "xring.sp-timer", 0xc080000, 4);
    }
}
