/*
 * XRING DesignWare SSI: polled master, 8-bit frames and a receive FIFO.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "t1.h"

#define SSI_CTRL        0x08
#define SSI_SELECT      0x10
#define SSI_RX_THRESH   0x1c
#define SSI_TX_LEVEL    0x20
#define SSI_RX_LEVEL    0x24
#define SSI_STATUS      0x28
#define SSI_MASK        0x2c
#define SSI_INT         0x30
#define SSI_RAW_INT     0x34
#define SSI_DATA        0x60

static uint64_t ssi_read(void *opaque, hwaddr off, unsigned size)
{
    XRingSSI *c = opaque;
    uint32_t raw = 1 | (c->queued > c->regs[SSI_RX_THRESH / 4] ? 16 : 0);

    switch (off) {
    case SSI_TX_LEVEL:
        return 0;
    case SSI_RX_LEVEL:
        return c->queued;
    case SSI_STATUS:
        return 6 | (c->queued ? 8 : 0) |
               (c->queued == sizeof(c->fifo) ? 16 : 0);
    case SSI_INT:
        return raw & c->regs[SSI_MASK / 4];
    case SSI_RAW_INT:
        return raw;
    case SSI_DATA:
        if (c->queued) {
            uint8_t byte = c->fifo[c->head];
            c->head = (c->head + 1) % sizeof(c->fifo);
            c->queued--;
            return byte;
        }
        return 0;
    default:
        return c->regs[off / 4];
    }
}

static void ssi_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    XRingSSI *c = opaque;
    uint8_t byte = 0xff;

    if (off == SSI_SELECT && value != c->regs[SSI_SELECT / 4]) {
        c->frame = 0;
    }
    /*
     * RXFTLR implements log2(FIFO_DEPTH) bits. The SP writes the
     * remaining length minus one, even on multi-FIFO transfers.
     */
    if (off == SSI_RX_THRESH) {
        value &= sizeof(c->fifo) - 1;
    }
    c->regs[off / 4] = value;
    if (off == SSI_CTRL && !(value & 1)) {
        c->head = c->queued = c->frame = 0;
    } else if (off == SSI_DATA && (c->regs[SSI_CTRL / 4] & 1)) {
        uint32_t cs = c->regs[SSI_SELECT / 4];

        if (!c->frame) {
            qemu_log_mask_and_addr(LOG_UNIMP, c->base,
                    "xring-ssi %08" HWADDR_PRIx " cs=%x cmd=%02x\n",
                    c->base, cs, (uint8_t)value);
        }
        if (cs == 1 && c->transfer) {
            byte = c->transfer(c, value, c->frame);
        }
        c->frame++;
        if (c->queued < sizeof(c->fifo)) {
            c->fifo[(c->head + c->queued) % sizeof(c->fifo)] = byte;
            c->queued++;
        }
    }
}

static const MemoryRegionOps ssi_ops = {
    .read = ssi_read,
    .write = ssi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

void xring_ssi_init(XRingState *s, XRingSSI *ssi, hwaddr base,
                    XRingTransfer transfer)
{
    g_autofree char *name = g_strdup_printf("xring.ssi-%" HWADDR_PRIx, base);

    ssi->soc = s;
    ssi->base = base;
    ssi->transfer = transfer;
    memory_region_init_io(&ssi->io, OBJECT(s), &ssi_ops, ssi, name, 0x100);
    memory_region_add_subregion(&s->apb, base - XR_APB, &ssi->io);
}

void xring_ssi_reset(XRingSSI *ssi)
{
    memset(ssi->regs, 0, sizeof(ssi->regs));
    ssi->head = ssi->queued = ssi->frame = 0;
}
