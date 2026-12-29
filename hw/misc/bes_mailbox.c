/*
 * BES intersystem interrupts, as used by Vela's slim RPMsg transports.
 *
 * Each pair of CPUs has its own two SET/CLR windows. Firmware rings DATA
 * locally and the receiver acknowledges it by writing the sender's CLR.
 * Only an acknowledged indication produces a DONE interrupt. The payload
 * is in shared SRAM, never interpreted by this device.
 *
 * Register fields: O62 AP+0x589478 / +0x5888b8, CP+0xee3f8 / +0xee160,
 * sensor HAL 0x67b4c2 / 0x67b622. IRQs: CMSIS best1600{,_bth,_sens}.h.
 *
 * This code is licensed under the GPL version 2 or later.
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/misc/bes_mailbox.h"
#include "system/reset.h"
#include "system/memory.h"
#include "system/address-spaces.h"
#include "trace.h"

typedef struct BesMailboxPort {
    MemoryRegion io;
    struct BesMailboxPort *peer;
    unsigned channels;
    unsigned enable_shift;
    unsigned status_shift;
    uint32_t data, done, mask;
    qemu_irq rx[4], tx[4];
} BesMailboxPort;

static unsigned port_mask(BesMailboxPort *p)
{
    return (1u << p->channels) - 1;
}

static uint32_t port_pending(BesMailboxPort *p)
{
    /* BTH has more DATA channels than SENS. Keep them out of SENS DONE. */
    return (p->peer->data & port_mask(p)) | (p->done << p->channels);
}

static void port_update(BesMailboxPort *p)
{
    uint32_t pending = port_pending(p) & p->mask;
    unsigned i;

    for (i = 0; i < p->channels; i++) {
        qemu_set_irq(p->rx[i], (pending >> i) & 1);
        qemu_set_irq(p->tx[i], (pending >> (p->channels + i)) & 1);
    }
}

static uint64_t port_read(void *opaque, hwaddr addr, unsigned size)
{
    BesMailboxPort *p = opaque;
    uint32_t raw = port_pending(p);

    return p->done | (p->data << p->channels) | (p->mask << p->enable_shift) |
           (raw << (p->status_shift - 2 * p->channels)) |
           ((raw & p->mask) << p->status_shift);
}

static void port_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    BesMailboxPort *p = opaque;
    uint32_t data = (val >> p->channels) & port_mask(p);
    uint32_t mask = (val >> p->enable_shift) & ((1u << (2 * p->channels)) - 1);

    trace_bes_cmu_write(memory_region_name(&p->io), addr, val);
    if (addr == 0) {
        p->data |= data;
        p->mask |= mask;
    } else {
        p->done |= p->data & data;
        p->done &= ~val;
        p->data &= ~data;
        p->mask &= ~mask;
    }
    port_update(p);
    port_update(p->peer);
}

static const MemoryRegionOps port_ops = {
    .read = port_read,
    .write = port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void port_reset(void *opaque)
{
    BesMailboxPort *p = opaque;

    p->mask = p->data = p->done = 0;
    port_update(p);
}

static void port_init(BesMailboxPort *p, BesMailboxPort *peer, DeviceState *cpu,
                      const char *name, hwaddr base, unsigned channels,
                      unsigned enable, unsigned status, int rx, int tx)
{
    unsigned i;

    p->peer = peer;
    p->channels = channels;
    p->enable_shift = enable;
    p->status_shift = status;
    for (i = 0; i < channels; i++) {
        p->rx[i] = qdev_get_gpio_in(cpu, rx + i);
        p->tx[i] = qdev_get_gpio_in(cpu, tx + i);
    }
    memory_region_init_io(&p->io, NULL, &port_ops, p, name, 8);
    memory_region_add_subregion_overlap(get_system_memory(), base, &p->io, 1);
    qemu_register_reset(port_reset, p);
}

void best1600_mailboxes(DeviceState *ap, DeviceState *bth, DeviceState *sens)
{
    BesMailboxPort *p = g_new0(BesMailboxPort, 6);

    port_init(p, p + 1, ap, "sys2bth", 0x500000a0, 2, 13, 21, 40, 38);
    port_init(p + 1, p, bth, "bth2sys", 0x40000134, 2, 4, 13, 38, 36);
    port_init(p + 2, p + 3, ap, "sys2sens", 0x50000128, 4, 8, 24, 51, 55);
    port_init(p + 3, p + 2, sens, "sens2sys", 0x58000098, 4, 8, 24, 26, 34);
    port_init(p + 4, p + 5, bth, "bth2sens", 0x40000128, 4, 8, 24, 53, 57);
    port_init(p + 5, p + 4, sens, "sens2bth", 0x580000a0, 2, 13, 21, 24, 22);
}

void best1502_mailboxes(DeviceState *ap, DeviceState *sens, bool is_1502x)
{
    BesMailboxPort *p = g_new0(BesMailboxPort, 2);

    /*
     * Both versions share the SENS NVIC. On the AP, 1502P relocates
     * the eight mailbox lines above its additional peripheral IRQs.
     */
    port_init(p, p + 1, ap, "mcu2sens", 0x40000128, 4, 8, 24,
              is_1502x ? 53 : 79, is_1502x ? 57 : 83);
    port_init(p + 1, p, sens, "sens2mcu", 0x50000098, 4, 8, 24, 26, 34);
}
