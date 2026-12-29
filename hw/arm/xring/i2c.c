/*
 * XRING T1 DesignWare-compatible I2C masters.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The AP polls STATUS for RFNE and TFNF and may request an implicit
 * restart by changing direction without setting DATA_CMD.RESTART.
 * Model this variant on QEMU's I2CBus. Transfers are synchronous, with
 * an empty TX FIFO and a real RX FIFO. No pin or clock stretching model.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/input/hynitron_ts.h"
#include "hw/misc/nci_nfcc.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/wear_flash.h"
#include "t1.h"

#define TYPE_XR_I2C "xring-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(XRI2C, XR_I2C)

enum {
    RX_UNDER = 1,
    RX_OVER = 2,
    RX_FULL = 4,
    TX_EMPTY = 0x10,
    TX_ABRT = 0x40,
    ACTIVITY = 0x100,
    STOP_DET = 0x200,
    START_DET = 0x400,
    RESTART_DET = 0x1000,
};

struct XRI2C {
    SysBusDevice parent;
    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;
    Fifo8 rx;
    bool active, receiving;
    uint32_t regs[64], pending;
};

static uint32_t ic_pending(XRI2C *ic)
{
    uint32_t value = ic->pending;

    if (ic->regs[0x6c / 4] & 1) {
        value |= TX_EMPTY;
        if (fifo8_num_used(&ic->rx) > ic->regs[0x38 / 4]) {
            value |= RX_FULL;
        }
    }
    return value;
}

static void ic_update(XRI2C *ic)
{
    qemu_set_irq(ic->irq, !!(ic_pending(ic) & ic->regs[0x30 / 4]));
}

static void ic_stop(XRI2C *ic)
{
    if (ic->active) {
        i2c_end_transfer(ic->bus);
        ic->active = false;
    }
}

static void ic_abort(XRI2C *ic, uint32_t why)
{
    ic_stop(ic);
    ic->regs[0x80 / 4] = why;
    ic->pending |= TX_ABRT | STOP_DET;
}

static void ic_command(XRI2C *ic, uint32_t cmd)
{
    uint8_t target = ic->regs[1] & 0x7f;
    bool read = cmd & 0x100;

    if (!(ic->regs[0x6c / 4] & 1) || (ic->pending & TX_ABRT)) {
        return;
    }
    if (!ic->active || (cmd & 0x400) || ic->receiving != read) {
        if (ic->active) {
            ic->pending |= RESTART_DET;
        }
        ic->pending |= ACTIVITY | START_DET;
        if (i2c_start_transfer(ic->bus, target, read)) {
            qemu_log_mask(LOG_UNIMP, "%s: NACK addr 0x%02x\n",
                          DEVICE(ic)->canonical_path, target);
            ic_abort(ic, 1); /* 7B_ADDR_NOACK */
            return;
        }
        ic->active = true;
        ic->receiving = read;
    }
    if (read) {
        if (fifo8_is_full(&ic->rx)) {
            ic->pending |= RX_OVER;
        } else {
            fifo8_push(&ic->rx, i2c_recv(ic->bus));
        }
    } else if (i2c_send(ic->bus, cmd)) {
        ic_abort(ic, 8); /* TXDATA_NOACK */
        return;
    }
    if (cmd & 0x200) {
        if (read) {
            i2c_nack(ic->bus);
        }
        ic_stop(ic);
        ic->pending |= STOP_DET;
    }
}

static uint64_t ic_read(void *opaque, hwaddr reg, unsigned size)
{
    XRI2C *ic = opaque;
    uint32_t value = ic->regs[reg / 4];

    switch (reg) {
    case 0x10:
        if (fifo8_is_empty(&ic->rx)) {
            ic->pending |= RX_UNDER;
            value = 0;
        } else {
            value = fifo8_pop(&ic->rx);
        }
        ic_update(ic);
        break;
    case 0x2c:
        return ic_pending(ic) & ic->regs[0x30 / 4];
    case 0x34:
        return ic_pending(ic);
    case 0x40 ... 0x68:
        if (reg == 0x40 || reg == 0x54) {
            ic->regs[0x80 / 4] = 0;
        }
        if (reg == 0x40) {
            ic->pending = 0;
        } else {
            static const uint16_t clear[] = {
                RX_UNDER, RX_OVER, 8, 32, TX_ABRT, 128, ACTIVITY, STOP_DET,
                START_DET, 2048,
            };
            ic->pending &= ~clear[(reg - 0x44) / 4];
        }
        ic_update(ic);
        return 1;
    case 0x70:
        return 6 | (ic->active ? 0x21 : 0) |
               (fifo8_is_empty(&ic->rx) ? 0 : 8) |
               (fifo8_is_full(&ic->rx) ? 0x10 : 0);
    case 0x74:
        return 0;
    case 0x78:
        return fifo8_num_used(&ic->rx);
    case 0x9c:
        return ic->regs[0x6c / 4] & 1;
    case 0xa8: /* IC_CLR_RESTART_DET */
        ic->pending &= ~RESTART_DET;
        ic_update(ic);
        return 1;
    case 0xf4:
        return 0x003f3fee; /* 64-entry FIFOs */
    case 0xfc:
        return 0x44570140;
    }
    return value;
}

static void ic_write(void *opaque, hwaddr reg, uint64_t value, unsigned size)
{
    XRI2C *ic = opaque;
    switch (reg) {
    case 0x10:
        ic_command(ic, value);
        break;
    case 0x6c:
        ic->regs[reg / 4] = value & 1;
        if (!(value & 1)) {
            ic_stop(ic);
            fifo8_reset(&ic->rx);
            ic->pending = 0;
            ic->regs[0x80 / 4] = 0;
        } else if (value & 2) {
            ic_abort(ic, 1u << 16);
        }
        break;
    case 0x38:
    case 0x3c:
        ic->regs[reg / 4] = MIN(value, 63);
        break;
    default:
        ic->regs[reg / 4] = value;
        break;
    }
    ic_update(ic);
}

static const MemoryRegionOps ic_ops = {
    .read = ic_read,
    .write = ic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void ic_init(Object *obj)
{
    XRI2C *ic = XR_I2C(obj);
    ic->bus = i2c_init_bus(DEVICE(obj), "i2c");
    memory_region_init_io(&ic->iomem, obj, &ic_ops, ic, TYPE_XR_I2C, 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &ic->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &ic->irq);
    fifo8_create(&ic->rx, 64);
}

static void ic_reset(Object *obj, ResetType type)
{
    XRI2C *ic = XR_I2C(obj);
    ic_stop(ic);
    memset(ic->regs, 0, sizeof(ic->regs));
    ic->pending = 0;
    fifo8_reset(&ic->rx);
    ic_update(ic);
}

static void ic_finalize(Object *obj)
{
    fifo8_destroy(&XR_I2C(obj)->rx);
}

static void ic_class_init(ObjectClass *oc, const void *data)
{
    RESETTABLE_CLASS(oc)->phases.hold = ic_reset;
}

static const TypeInfo ic_types[] = {
    {
        .name = TYPE_XR_I2C,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(XRI2C),
        .class_init = ic_class_init,
        .instance_init = ic_init,
        .instance_finalize = ic_finalize,
    },
};
DEFINE_TYPES(ic_types)

static void touch_init(XRingState *s, I2CBus *bus)
{
    const XRingBoard *b = s->board;
    I2CSlave *tp = i2c_slave_new(TYPE_HYNITRON_TS, 0x5a);
    DeviceState *dev = DEVICE(tp);
    size_t size;
    g_autofree uint8_t *flash = wear_flash("xring-touch", &size);
    const uint8_t *info;

    /*
     * CST9217 has 0x7f80 program bytes. The trailer precedes any
     * raw block padding and contains the chip's D204..D20F values.
     */
    if (size != ROUND_UP(0x7f80, 512) ||
        lduw_le_p(flash + 0x7f80 - 26) != 0x9217 ||
        ldl_le_p(flash + 0x7f80 - 8) != 0x88776655) {
        error_report("xring: invalid CST9217 program trailer");
        exit(1);
    }
    info = flash + 0x7f80 - 28;
    s->touch_version = ldl_le_p(info + 4);
    qdev_prop_set_uint32(dev, "width", b->width);
    qdev_prop_set_uint32(dev, "height", b->height);
    qdev_prop_set_bit(dev, "hyn92xx", true);
    qdev_prop_set_bit(dev, "native-gestures", true);
    qdev_prop_set_uint32(dev, "part-no", lduw_le_p(info + 2));
    qdev_prop_set_uint32(dev, "module-id", ldl_le_p(info + 16));
    /*
     * The four-word CST9217 information block includes a marker.
     * o65m reads D200 on the bus. o62m assumes the marker value
     * directly and reads D1FC, D204, D208 and their D21C sum.
     */
    qdev_prop_set_uint32(dev, "info-header", 0x55aa55aa);
    qdev_prop_set_uint32(dev, "project-id", lduw_le_p(info));
    qdev_prop_set_uint32(dev, "fw-version", s->touch_version);
    qdev_prop_set_uint32(dev, "fw-checksum", ldl_le_p(info + 8));
    i2c_slave_realize_and_unref(tp, bus, &error_fatal);
    s->touch_irq = qemu_allocate_irq(xring_gpio_input, s, 41);
    qdev_connect_gpio_out_named(dev, "irq", 0, s->touch_irq);
    xring_gpio_connect(s, 42, qdev_get_gpio_in_named(dev, "reset", 0));
}

static void nfc_data_ready(void *opaque, int pin, int level)
{
    XRingState *s = opaque;

    if (level && !s->nfc_ready) {
        s->nfc_ready_edges++;
    }
    s->nfc_ready = level;
    xring_gpio_input(s, pin, level);
}

static uint32_t nfc_version(bool sn220)
{
    size_t size;
    g_autofree uint8_t *flash = wear_flash("xring-nfc", &size);

    if (sn220) {
        /*
         * SN220TU CESFWU: two-byte BE record lengths. The revision
         * follows the C0 tag and subcode in the second record.
         * ROM 01 belongs to the chip, not to the file length.
         */
        size_t off = 2 + lduw_be_p(flash);

        if (off < 3 || off + 6 > size || flash[2] != 0xc1 ||
            flash[off + 2] != 0xc0 || lduw_be_p(flash + off) < 4 ||
            off + 2 + lduw_be_p(flash + off) > size) {
            error_report("xring: invalid SN220TU firmware records");
            exit(1);
        }
        return 0x010000 | lduw_le_p(flash + off + 4);
    }
    /* THN31 stores the ROM and revision in its first three bytes. */
    if (flash[0] != 0xd1) {
        error_report("xring: invalid THN31 firmware header");
        exit(1);
    }
    return (flash[0] << 16) | lduw_be_p(flash + 1);
}

static void nfc_init(XRingState *s, I2CBus *bus)
{
    I2CSlave *nfc = i2c_slave_new(TYPE_NCI_NFCC, 0x28);
    uint32_t version = nfc_version(s->board->sn220);

    s->nfc_version = version;
    qdev_prop_set_bit(DEVICE(nfc), "sn220", s->board->sn220);

    qdev_prop_set_bit(DEVICE(nfc), "strict-data-length", true);
    qdev_prop_set_uint32(DEVICE(nfc), "hw-major", version >> 16);
    qdev_prop_set_uint32(DEVICE(nfc), "fw-version", version & 0xffff);
    i2c_slave_realize_and_unref(nfc, bus, &error_fatal);
    s->nfc_irq = qemu_allocate_irq(nfc_data_ready, s, 35);
    qdev_connect_gpio_out_named(DEVICE(nfc), "data-ready", 0, s->nfc_irq);
    xring_gpio_connect(s, 37, qdev_get_gpio_in_named(DEVICE(nfc), "ven", 0));
}

static I2CBus *xr_i2c_master(XRingState *s, ARMv7MState *cpu,
                             uint32_t base, unsigned irq, const char *name)
{
    DeviceState *dev = qdev_new(TYPE_XR_I2C);
    SysBusDevice *bus = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), name, OBJECT(dev));
    sysbus_realize_and_unref(bus, &error_fatal);
    memory_region_add_subregion(&s->apb, base - XR_APB,
                                sysbus_mmio_get_region(bus, 0));
    sysbus_connect_irq(bus, 0, qdev_get_gpio_in(DEVICE(cpu), irq));
    return XR_I2C(dev)->bus;
}

void xring_i2c_init(XRingState *s)
{
    for (unsigned i = 0; i < 5; i++) {
        g_autofree char *name = g_strdup_printf("i2c%u", i);
        I2CBus *bus = xr_i2c_master(s, &s->cpu, 0x40150000 + 0x10000 * i,
                                   11 + i, name);

        if (i == (s->board->stk31850 ? 0 : 3)) {
            xring_light_init(s, bus);
        }
        if (i == 0) {
            touch_init(s, bus);
        } else if (i == 1) {
            xring_haptic_init(s, bus);
        } else if (i == 2) {
            nfc_init(s, bus);
        } else if (i == 4) {
            xring_charger_init(s, bus);
        }
    }
}

void xring_sensor_i2c_init(XRingState *s)
{
    for (unsigned i = 0; i < 5; i++) {
        g_autofree char *name = g_strdup_printf("aon-i2c%u", i);
        I2CBus *bus = xr_i2c_master(s, &s->sensor.cpu,
                                   0x4c0d0000 + 0x10000 * i, 27 + i, name);

        if (i == 1) {
            xring_mag_init(s, bus);
            if (s->board->mspc120) {
                xring_baro_init(s, bus);
            }
        }
    }
}
