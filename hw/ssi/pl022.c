/*
 * Arm PrimeCell PL022 Synchronous Serial Port
 *
 * Copyright (c) 2007 CodeSourcery.
 * Written by Paul Brook
 *
 * This code is licensed under the GPL.
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/pl022.h"
#include "hw/ssi/ssi.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "trace.h"

//#define DEBUG_PL022 1

#ifdef DEBUG_PL022
#define DPRINTF(fmt, ...) \
do { printf("pl022: " fmt , ## __VA_ARGS__); } while (0)
#define BADF(fmt, ...) \
do { fprintf(stderr, "pl022: error: " fmt , ## __VA_ARGS__); exit(1);} while (0)
#else
#define DPRINTF(fmt, ...) do {} while(0)
#define BADF(fmt, ...) \
do { fprintf(stderr, "pl022: error: " fmt , ## __VA_ARGS__);} while (0)
#endif

#define PL022_CR1_LBM 0x01
#define PL022_CR1_SSE 0x02
#define PL022_CR1_MS  0x04
#define PL022_CR1_SDO 0x08

#define PL022_SR_TFE  0x01
#define PL022_SR_TNF  0x02
#define PL022_SR_RNE  0x04
#define PL022_SR_RFF  0x08
#define PL022_SR_BSY  0x10

#define PL022_INT_ROR 0x01
#define PL022_INT_RT  0x02
#define PL022_INT_RX  0x04
#define PL022_INT_TX  0x08

static const unsigned char pl022_id[8] =
  { 0x22, 0x10, 0x04, 0x00, 0x0d, 0xf0, 0x05, 0xb1 };

static void pl022_tx_done(void *opaque, int line, int level)
{
    PL022State *s = opaque;

    /* All words are shifted synchronously. A DMA burst therefore ends
     * when the last word reaches DR, even if SSE stays enabled. */
    if (level) {
        qemu_irq_raise(s->cs0);
    }
}

static void pl022_update(PL022State *s)
{
    s->sr = 0;
    if (s->tx_fifo_len == 0)
        s->sr |= PL022_SR_TFE;
    if (s->tx_fifo_len != 8)
        s->sr |= PL022_SR_TNF;
    if (s->rx_fifo_len != 0)
        s->sr |= PL022_SR_RNE;
    if (s->rx_fifo_len == 8)
        s->sr |= PL022_SR_RFF;
    if (s->tx_fifo_len)
        s->sr |= PL022_SR_BSY;
    s->is &= PL022_INT_ROR;
    if (s->rx_fifo_len >= 4)
        s->is |= PL022_INT_RX;
    if (s->tx_fifo_len <= 4)
        s->is |= PL022_INT_TX;

    qemu_set_irq(s->irq, (s->is & s->im) != 0);
    if (s->bes_ssp) {
        bool enable = (s->cr1 & PL022_CR1_SSE) != 0;

        qemu_set_irq(s->dma[0], enable && (s->dmacr & 1) && s->rx_fifo_len);
        qemu_set_irq(s->dma[1], enable && (s->dmacr & 2) &&
                     (!(s->dmacr & 1) || s->rx_fifo_len < 8));
    }
}

static void pl022_xfer(PL022State *s)
{
    int i;
    int o;
    uint32_t val;

    if ((s->cr1 & PL022_CR1_SSE) == 0) {
        pl022_update(s);
        DPRINTF("Disabled\n");
        return;
    }

    DPRINTF("Maybe xfer %d/%d\n", s->tx_fifo_len, s->rx_fifo_len);
    i = (s->tx_fifo_head - s->tx_fifo_len) & 7;
    o = s->rx_fifo_head;
    /* ??? We do not emulate the line speed.
       This may break some applications.  The are two problematic cases:
        (a) A driver feeds data into the TX FIFO until it is full,
         and only then drains the RX FIFO.  On real hardware the CPU can
         feed data fast enough that the RX fifo never gets chance to overflow.
        (b) A driver transmits data, deliberately allowing the RX FIFO to
         overflow because it ignores the RX data anyway.

       We choose to support (a) by stalling the transmit engine if it would
       cause the RX FIFO to overflow.  In practice much transmit-only code
       falls into (a) because it flushes the RX FIFO to determine when
       the transfer has completed.  */
    /* BES hal_spi_send_id sends an entire write burst (including the
     * BMI270 init image) without reading DR. A full RX FIFO drops the
     * next response and latches ROR, it must not stall the TX clock. */
    while (s->tx_fifo_len && (s->bes_ssp || s->rx_fifo_len < 8)) {
        DPRINTF("xfer\n");
        val = s->tx_fifo[i];
        if (s->bes_ssp) {
            qemu_set_irq(s->cs0, (s->cr1 & 0x80) != 0);
            val |= (uint32_t)s->tx_high[i] << 16;
        }
        if (s->cr1 & PL022_CR1_LBM) {
            /* Loopback mode.  */
        } else {
            uint32_t tx = val;

            val = ssi_transfer(s->ssi, tx);
            if (s->bes_ssp) {
                trace_bes_ssp_transfer(s->iomem.addr, s->cr0, s->cr1, tx, val);
            }
        }
        i = (i + 1) & 7;
        s->tx_fifo_len--;
        if (s->rx_fifo_len == 8) {
            s->is |= PL022_INT_ROR;
            continue;
        }
        val &= s->bitmask;
        s->rx_fifo[o] = val;
        if (s->bes_ssp) {
            s->rx_high[o] = val >> 16;
        }
        o = (o + 1) & 7;
        s->rx_fifo_len++;
    }
    s->rx_fifo_head = o;
    pl022_update(s);
}

static uint64_t pl022_read(void *opaque, hwaddr offset,
                           unsigned size)
{
    PL022State *s = (PL022State *)opaque;
    uint32_t val;

    if (offset >= 0xfe0 && offset < 0x1000) {
        return pl022_id[(offset - 0xfe0) >> 2];
    }
    switch (offset) {
    case 0x00: /* CR0 */
      return s->cr0;
    case 0x04: /* CR1 */
      return s->cr1;
    case 0x08: /* DR */
        if (s->rx_fifo_len) {
            int i = (s->rx_fifo_head - s->rx_fifo_len) & 7;

            val = s->rx_fifo[i];
            if (s->bes_ssp) {
                val |= (uint32_t)s->rx_high[i] << 16;
            }
            DPRINTF("RX %02x\n", val);
            s->rx_fifo_len--;
            pl022_xfer(s);
        } else {
            val = 0;
        }
        return val;
    case 0x0c: /* SR */
        return s->sr;
    case 0x10: /* CPSR */
        return s->cpsr;
    case 0x14: /* IMSC */
        return s->im;
    case 0x18: /* RIS */
        return s->is;
    case 0x1c: /* MIS */
        return s->im & s->is;
    case 0x24: /* DMACR */
        return s->dmacr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "pl022_read: Bad offset %x\n", (int)offset);
        return 0;
    }
}

static void pl022_write(void *opaque, hwaddr offset,
                        uint64_t value, unsigned size)
{
    PL022State *s = (PL022State *)opaque;

    switch (offset) {
    case 0x00: /* CR0 */
        s->cr0 = value;
        /* Clock rate and format are ignored.  */
        /* BES reg_spi.h places DSS in bits 20:16, for up to 32 bits. */
        if (s->bes_ssp) {
            s->bitmask = MAKE_64BIT_MASK(0, extract32(value, 16, 5) + 1);
        } else {
            s->bitmask = (1 << ((value & 15) + 1)) - 1;
        }
        break;
    case 0x04: /* CR1 */
        s->cr1 = value;
        if (s->bes_ssp) {
            /* The sensor HAL selects the second slave with CR1 bit 7. */
            qemu_set_irq(s->cs0, !(value & PL022_CR1_SSE) || (value & 0x80));
        }
        if ((s->cr1 & (PL022_CR1_MS | PL022_CR1_SSE))
                   == (PL022_CR1_MS | PL022_CR1_SSE)) {
            BADF("SPI peripheral mode not implemented\n");
        }
        pl022_xfer(s);
        break;
    case 0x08: /* DR */
        if (s->tx_fifo_len < 8) {
            DPRINTF("TX %02x\n", (unsigned)value);
            value &= s->bitmask;
            s->tx_fifo[s->tx_fifo_head] = value;
            if (s->bes_ssp) {
                s->tx_high[s->tx_fifo_head] = value >> 16;
            }
            s->tx_fifo_head = (s->tx_fifo_head + 1) & 7;
            s->tx_fifo_len++;
            pl022_xfer(s);
        }
        break;
    case 0x10: /* CPSR */
        /* Prescaler.  Ignored.  */
        s->cpsr = value & 0xff;
        break;
    case 0x14: /* IMSC */
        s->im = value;
        pl022_update(s);
        break;
    case 0x20: /* ICR */
        /*
         * write-1-to-clear: bit 0 clears ROR, bit 1 clears RT;
         * RX and TX interrupts cannot be cleared this way.
         */
        value &= PL022_INT_ROR | PL022_INT_RT;
        s->is &= ~value;
        pl022_update(s);
        break;
    case 0x24: /* DMACR */
        if (s->bes_ssp) {
            s->dmacr = value & 3;
            pl022_update(s);
        } else if (value) {
            qemu_log_mask(LOG_UNIMP, "pl022: DMA not implemented\n");
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "pl022_write: Bad offset %x\n", (int)offset);
    }
}

static void pl022_reset(DeviceState *dev)
{
    PL022State *s = PL022(dev);

    s->rx_fifo_len = 0;
    s->tx_fifo_len = 0;
    s->im = 0;
    s->dmacr = 0;
    if (s->bes_ssp) {
        qemu_irq_raise(s->cs0);
        qemu_irq_lower(s->dma[0]);
        qemu_irq_lower(s->dma[1]);
    }
    s->is = PL022_INT_TX;
    s->sr = PL022_SR_TFE | PL022_SR_TNF;
}

static const MemoryRegionOps pl022_ops = {
    .read = pl022_read,
    .write = pl022_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static int pl022_post_load(void *opaque, int version_id)
{
    PL022State *s = opaque;

    if (s->tx_fifo_head < 0 ||
        s->tx_fifo_head >= ARRAY_SIZE(s->tx_fifo) ||
        s->rx_fifo_head < 0 ||
        s->rx_fifo_head >= ARRAY_SIZE(s->rx_fifo)) {
        return -1;
    }
    return 0;
}

static bool pl022_bes_needed(void *opaque)
{
    return PL022(opaque)->bes_ssp;
}

static const VMStateDescription vmstate_pl022_bes = {
    .name = "pl022_ssp/bes",
    .version_id = 2,
    .minimum_version_id = 2,
    .needed = pl022_bes_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(dmacr, PL022State),
        VMSTATE_UINT16_ARRAY(tx_high, PL022State, 8),
        VMSTATE_UINT16_ARRAY(rx_high, PL022State, 8),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_pl022 = {
    .name = "pl022_ssp",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = pl022_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr0, PL022State),
        VMSTATE_UINT32(cr1, PL022State),
        VMSTATE_UINT32(bitmask, PL022State),
        VMSTATE_UINT32(sr, PL022State),
        VMSTATE_UINT32(cpsr, PL022State),
        VMSTATE_UINT32(is, PL022State),
        VMSTATE_UINT32(im, PL022State),
        VMSTATE_INT32(tx_fifo_head, PL022State),
        VMSTATE_INT32(rx_fifo_head, PL022State),
        VMSTATE_INT32(tx_fifo_len, PL022State),
        VMSTATE_INT32(rx_fifo_len, PL022State),
        VMSTATE_UINT16(tx_fifo[0], PL022State),
        VMSTATE_UINT16(rx_fifo[0], PL022State),
        VMSTATE_UINT16(tx_fifo[1], PL022State),
        VMSTATE_UINT16(rx_fifo[1], PL022State),
        VMSTATE_UINT16(tx_fifo[2], PL022State),
        VMSTATE_UINT16(rx_fifo[2], PL022State),
        VMSTATE_UINT16(tx_fifo[3], PL022State),
        VMSTATE_UINT16(rx_fifo[3], PL022State),
        VMSTATE_UINT16(tx_fifo[4], PL022State),
        VMSTATE_UINT16(rx_fifo[4], PL022State),
        VMSTATE_UINT16(tx_fifo[5], PL022State),
        VMSTATE_UINT16(rx_fifo[5], PL022State),
        VMSTATE_UINT16(tx_fifo[6], PL022State),
        VMSTATE_UINT16(rx_fifo[6], PL022State),
        VMSTATE_UINT16(tx_fifo[7], PL022State),
        VMSTATE_UINT16(rx_fifo[7], PL022State),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_pl022_bes,
        NULL
    },
};

static const Property pl022_properties[] = {
    DEFINE_PROP_BOOL("bes-ssp", PL022State, bes_ssp, false),
};

static void pl022_realize(DeviceState *dev, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    PL022State *s = PL022(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &pl022_ops, s, "pl022", 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    if (s->bes_ssp) {
        qdev_init_gpio_out_named(dev, s->dma, "dma", 2);
        qdev_init_gpio_out_named(dev, &s->cs0, "cs0", 1);
        qdev_init_gpio_in_named(dev, pl022_tx_done, "tx-done", 1);
    }
    s->ssi = ssi_create_bus(dev, "ssi");
}

static void pl022_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, pl022_reset);
    device_class_set_props(dc, pl022_properties);
    dc->vmsd = &vmstate_pl022;
    dc->realize = pl022_realize;
}

static const TypeInfo pl022_info = {
    .name          = TYPE_PL022,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PL022State),
    .class_init    = pl022_class_init,
};

static void pl022_register_types(void)
{
    type_register_static(&pl022_info);
}

type_init(pl022_register_types)
