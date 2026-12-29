/*
 * BES BT sample capture (BTDUMP), feeding the audio DMA.
 *
 * Register layout: hal_btdump.c and the BTDUMP slot of
 * hal_dmacfg_best1502x.h. The virtual receiver has no RF input. Produce
 * signed I/Q silence in finite bursts, never a permanent DMA request.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/misc/bes_btdump.h"

#define CAPTURE_CTL  0x00
#define DMA_CTL      0x30
#define SAMPLE_FIFO  0x34
#define BURST_WORDS  64

static void btdump_fill(void *opaque)
{
    BesBtDumpState *s = opaque;

    s->available = BURST_WORDS;
    qemu_irq_raise(s->request);
}

static void btdump_update(BesBtDumpState *s)
{
    if (!(s->enable & s->dma & 1)) {
        timer_del(&s->timer);
        s->available = 0;
        qemu_irq_lower(s->request);
    } else if (!s->available && !timer_pending(&s->timer)) {
        /* Model the sample clock at 8 MHz. No work while the FIFO is full. */
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  BURST_WORDS * 125);
    }
}

static uint64_t btdump_read(void *opaque, hwaddr offset, unsigned size)
{
    BesBtDumpState *s = opaque;

    switch (offset) {
    case CAPTURE_CTL:
        return s->enable;
    case DMA_CTL:
        return s->dma;
    case SAMPLE_FIFO:
        if (s->available && !--s->available) {
            qemu_irq_lower(s->request);
            btdump_update(s);
        }
        return 0;
    default:
        return 0;
    }
}

static void btdump_write(void *opaque, hwaddr offset, uint64_t val,
                         unsigned size)
{
    BesBtDumpState *s = opaque;

    switch (offset) {
    case CAPTURE_CTL:
        s->enable = val;
        break;
    case DMA_CTL:
        s->dma = val;
        break;
    default:
        return;
    }
    btdump_update(s);
}

static const MemoryRegionOps btdump_ops = {
    .read = btdump_read,
    .write = btdump_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void btdump_reset(DeviceState *dev)
{
    BesBtDumpState *s = BES_BTDUMP(dev);

    s->dma = s->enable = 0;
    btdump_update(s);
}

static void btdump_init(Object *obj)
{
    BesBtDumpState *s = BES_BTDUMP(obj);

    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, btdump_fill, s);
    memory_region_init_io(&s->iomem, obj, &btdump_ops, s, TYPE_BES_BTDUMP,
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->request, "dma-req", 1);
}

static void btdump_finalize(Object *obj)
{
    timer_del(&BES_BTDUMP(obj)->timer);
}

static void btdump_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), btdump_reset);
}

static const TypeInfo btdump_info = {
    .name = TYPE_BES_BTDUMP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BesBtDumpState),
    .instance_init = btdump_init,
    .instance_finalize = btdump_finalize,
    .class_init = btdump_class_init,
};

static void btdump_register_types(void)
{
    type_register_static(&btdump_info);
}

type_init(btdump_register_types)
