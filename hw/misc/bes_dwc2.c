/*
 * BES USB peripheral on a charge-only cable.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * On VBUS insertion the N62 AP (4.8.0, 0x2c7c4778) resets this core
 * twice, selects device speed and clears its endpoint interrupt banks.
 * There is no data host on the other end. In particular, never schedule
 * SOFs, enumeration interrupts, endpoint transfers or DMA. QEMU's DWC2
 * HCD models the opposite role and would attach a host USB bus.
 */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/usb/dwc2-regs.h"
#include "migration/vmstate.h"

#define TYPE_BES_DWC2 "bes-dwc2-device"
OBJECT_DECLARE_SIMPLE_TYPE(BesDwc2State, BES_DWC2)

#define BES_DWC2_WORDS (0x1000 / 4)

struct BesDwc2State {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    uint32_t regs[BES_DWC2_WORDS];
};

static void bes_dwc2_reset(DeviceState *dev)
{
    BesDwc2State *s = BES_DWC2(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[GRSTCTL / 4] = GRSTCTL_AHBIDLE;
    s->regs[DCTL / 4] = DCTL_SFTDISCON;
}

static uint64_t bes_dwc2_read(void *opaque, hwaddr off, unsigned size)
{
    BesDwc2State *s = opaque;

    return s->regs[off / 4];
}

static void bes_dwc2_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    BesDwc2State *s = opaque;

    switch (off) {
    case DCTL: {
        /* N62 0x2c7b0c80 and 0x2c7b0cc0 request a global NAK before
         * flushing IN/OUT queues on unplug. Nothing is in flight. */
        uint32_t status = s->regs[DCTL / 4] &
                          (DCTL_GOUTNAKSTS | DCTL_GNPINNAKSTS);

        if (val & DCTL_SGNPINNAK) {
            status |= DCTL_GNPINNAKSTS;
        }
        if (val & DCTL_CGNPINNAK) {
            status &= ~DCTL_GNPINNAKSTS;
        }
        if (val & DCTL_SGOUTNAK) {
            status |= DCTL_GOUTNAKSTS;
        }
        if (val & DCTL_CGOUTNAK) {
            status &= ~DCTL_GOUTNAKSTS;
        }
        s->regs[DCTL / 4] =
            (val & ~(DCTL_SGNPINNAK | DCTL_CGNPINNAK | DCTL_GNPINNAKSTS |
                     DCTL_SGOUTNAK | DCTL_CGOUTNAK | DCTL_GOUTNAKSTS)) | status;
        s->regs[GINTSTS / 4] =
            (status & DCTL_GNPINNAKSTS ? GINTSTS_GINNAKEFF : 0) |
            (status & DCTL_GOUTNAKSTS ? GINTSTS_GOUTNAKEFF : 0);
        return;
    }
    case GRSTCTL:
        /* With no packets in flight, reset and flush complete immediately. */
        if (val & GRSTCTL_CSFTRST) {
            bes_dwc2_reset(DEVICE(s));
        }
        return;
    case GOTGINT:
    case GINTSTS:
    case DAINT:
    case DSTS:
        return;
    default:
        if (off >= DIEPINT(0) && off <= DOEPINT(15) &&
            (off - DIEPINT(0)) % 0x20 == 0) {
            return; /* endpoint IRQ status is W1C and always empty */
        }
        s->regs[off / 4] = val;
    }
}

static const MemoryRegionOps bes_dwc2_ops = {
    .read = bes_dwc2_read,
    .write = bes_dwc2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void bes_dwc2_init(Object *obj)
{
    BesDwc2State *s = BES_DWC2(obj);

    memory_region_init_io(&s->mmio, obj, &bes_dwc2_ops, s, TYPE_BES_DWC2,
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_bes_dwc2 = {
    .name = TYPE_BES_DWC2,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, BesDwc2State, BES_DWC2_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static void bes_dwc2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_bes_dwc2;
    device_class_set_legacy_reset(dc, bes_dwc2_reset);
}

static const TypeInfo bes_dwc2_info = {
    .name = TYPE_BES_DWC2,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BesDwc2State),
    .instance_init = bes_dwc2_init,
    .class_init = bes_dwc2_class_init,
};

static void bes_dwc2_register_types(void)
{
    type_register_static(&bes_dwc2_info);
}

type_init(bes_dwc2_register_types)
