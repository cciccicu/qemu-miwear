/*
 * Goodix GH3020 optical front end, four-wire SPI.
 *
 * Observed on N62 SENS (4.8.0): 0x650d5a checks the product ID and
 * scratch register, 0x654208 handles the rising edge on GPIO14. The
 * driver configures the front end, including channels and gain. Inject
 * tagged conversion words at the FIFO, leaving all signal processing
 * to SENS. There is no synthesized pulse, contact or health result.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/ssi/ssi.h"
#include "hw/core/irq.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qapi/qapi-builtin-visit.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "migration/vmstate.h"

#define TYPE_GH3020 "gh3020"
OBJECT_DECLARE_SIMPLE_TYPE(GH3020State, GH3020)

enum {
    CONVERSION = 0x0000,
    SAMPLE_RATE = 0x0004,
    FIFO_THRESHOLD = 0x000a,
    PRODUCT_ID = 0x0036,
    SLOT_SEQUENCE = 0x0100,
    SLOT_MASK = 0x0108,
    SLOT_CONFIG = 0x010a,
    SLOT_STRIDE = 0x1c,
    SLOT_FIFO_ENABLE = 0x40,
    IRQ_STATUS = 0x0508,
    FIFO_WORDS = 0x050a,
    OTP_CONTROL = 0x0700,
    OTP_READY = 0x0718,
    FIFO_PORT = 0xaaaa,
    IRQ_WATERMARK = 0x20,
    FIFO_CAPACITY = 512,
};

struct GH3020State {
    SSIPeripheral parent_obj;
    uint8_t regs[0x800];
    uint32_t address;
    uint8_t address_hi;
    bool stream;
    uint16_t remaining;
    uint8_t phase;
    uint8_t command;
    Fifo8 fifo;
    qemu_irq irq;
    uint64_t submitted, read_bytes, discarded_bytes;
};

static void gh3020_reset(DeviceState *dev)
{
    GH3020State *s = GH3020(dev);

    memset(s->regs, 0, sizeof(s->regs));
    fifo8_reset(&s->fifo);
    s->submitted = s->read_bytes = s->discarded_bytes = 0;
    s->stream = false;
    s->address_hi = 0;
    qemu_irq_lower(s->irq);
    s->remaining = s->address = s->phase = s->command = 0;
}

static uint16_t gh3020_word(GH3020State *s, unsigned offset)
{
    return lduw_be_p(&s->regs[offset]);
}

static bool gh3020_active(GH3020State *s)
{
    return (gh3020_word(s, CONVERSION) & 1) != 0;
}

static void gh3020_input(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    GH3020State *s = GH3020(obj);
    uint32List *words = NULL;
    size_t count = 0;

    if (!visit_type_uint32List(v, name, &words, errp)) {
        return;
    }
    for (uint32List *p = words; p; p = p->next) {
        count++;
    }
    if (!gh3020_active(s)) {
        error_setg(errp, "GH3020: conversion is disabled");
    } else if (!count || count > fifo8_num_free(&s->fifo) / 4) {
        error_setg(errp, "GH3020: empty or oversized sample block");
    } else {
        for (uint32List *p = words; p; p = p->next) {
            uint8_t data[4];

            stl_be_p(data, p->value);
            fifo8_push_all(&s->fifo, data, sizeof(data));
        }
        s->submitted += count;
        if (fifo8_num_used(&s->fifo) / 4 >= gh3020_word(s, FIFO_THRESHOLD)) {
            s->regs[IRQ_STATUS + 1] |= IRQ_WATERMARK;
            qemu_set_irq(s->irq, 1);
        }
    }
    qapi_free_uint32List(words);
}

/*
 * Slot sequence packs two entries per word, low nibble first. The
 * conversion tag uses bits 31:29 for the slot, 28:27 for its receiver.
 * Report the clock divider, not a rounded rate. The application can
 * change the sequence and the active receivers while we are running.
 */
static QList *gh3020_channels(GH3020State *s)
{
    unsigned base = (gh3020_word(s, SAMPLE_RATE) & 0xff) + 1;
    unsigned mask = gh3020_word(s, SLOT_MASK);
    QList *channels = qlist_new();

    for (unsigned i = 0; i < 8; i++) {
        unsigned seq = gh3020_word(s, SLOT_SEQUENCE + (i & ~1u));
        unsigned slot = (seq >> (8 * (i & 1))) & 15;
        unsigned config;

        if (slot >= 8) {
            break;
        }
        if (!(mask & BIT(slot))) {
            continue;
        }
        config = gh3020_word(s, SLOT_CONFIG + SLOT_STRIDE * slot);
        if (!(config & SLOT_FIFO_ENABLE)) {
            continue;
        }
        for (unsigned rx = 0; rx < 4; rx++) {
            QDict *item;

            if (!(config & BIT(rx + 2))) {
                continue;
            }
            item = qdict_new();
            qdict_put_int(item, "slot", slot);
            qdict_put_int(item, "rx", rx);
            qdict_put_int(item, "divider", base * ((config >> 8) + 1));
            qlist_append(channels, item);
        }
    }
    return channels;
}

static void gh3020_status(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    GH3020State *s = GH3020(obj);
    QDict *d = qdict_new();
    QObject *result = QOBJECT(d);

    qdict_put_bool(d, "enabled", gh3020_active(s));
    qdict_put_int(d, "slots", gh3020_word(s, SLOT_MASK) & 0xff);
    qdict_put(d, "channels", gh3020_channels(s));
    qdict_put_int(d, "threshold", gh3020_word(s, FIFO_THRESHOLD));
    qdict_put_int(d, "pending", gh3020_word(s, IRQ_STATUS));
    qdict_put_int(d, "words", fifo8_num_used(&s->fifo) / 4);
    qdict_put_int(d, "queued_bytes", fifo8_num_used(&s->fifo));
    qdict_put_int(d, "capacity_words", FIFO_CAPACITY);
    qdict_put_int(d, "discarded_bytes", s->discarded_bytes);
    qdict_put_int(d, "submitted", s->submitted);
    qdict_put_int(d, "read_bytes", s->read_bytes);
    visit_type_any(v, name, &result, errp);
    qobject_unref(result);
}

static void gh3020_write(GH3020State *s, unsigned reg, uint8_t val)
{
    if (reg >= sizeof(s->regs)) {
        return;
    }
    if (reg == IRQ_STATUS || reg == IRQ_STATUS + 1) {
        s->regs[reg] &= ~val; /* W1C, independent of draining the FIFO */
        if (!gh3020_word(s, IRQ_STATUS)) {
            qemu_irq_lower(s->irq);
        }
        return;
    }
    s->regs[reg] = val;
    if (reg == CONVERSION + 1 && !gh3020_active(s)) {
        s->discarded_bytes += fifo8_num_used(&s->fifo);
        fifo8_reset(&s->fifo);
        s->regs[IRQ_STATUS + 1] &= ~IRQ_WATERMARK;
        qemu_irq_lower(s->irq);
    }
}

static uint8_t gh3020_read(GH3020State *s)
{
    if (s->stream) {
        if (fifo8_is_empty(&s->fifo)) {
            return 0;
        }
        s->read_bytes++;
        return fifo8_pop(&s->fifo);
    }
    if (s->address >= sizeof(s->regs)) {
        return 0;
    }
    switch (s->address++) {
    case PRODUCT_ID:
        return 0xaa;
    case PRODUCT_ID + 1:
        return 0x55;
    case FIFO_WORDS:
        return fifo8_num_used(&s->fifo) / 4 >> 8;
    case FIFO_WORDS + 1:
        return fifo8_num_used(&s->fifo) / 4;
    case OTP_READY:
        return 0;
    case OTP_READY + 1:
        /* The analog trim fields are zero, calibration reads complete. */
        return (s->regs[OTP_CONTROL + 1] & 0x30) == 0x30;
    default:
        return s->regs[s->address - 1];
    }
}

static int gh3020_select(SSIPeripheral *dev, bool high)
{
    GH3020(dev)->phase = 0;
    return 0;
}

/*
 * F0 + address selects a register for a subsequent F1 read under
 * another CS assertion. A write continues with BE16 length and data.
 * C3/C4 bracket register access and need no wake-up delay here.
 */
static uint32_t gh3020_transfer(SSIPeripheral *dev, uint32_t data)
{
    GH3020State *s = GH3020(dev);
    uint8_t byte = data;

    if (!s->phase) {
        s->command = byte;
        s->phase = 1;
        return 0;
    }
    if (s->command == 0xf1) {
        return gh3020_read(s);
    }
    if (s->command != 0xf0) {
        return 0;
    }

    switch (s->phase) {
    case 1:
        s->address_hi = byte;
        break;
    case 2:
        s->address = s->address_hi << 8 | byte;
        s->stream = s->address == FIFO_PORT;
        break;
    case 3:
        s->remaining = byte << 8;
        break;
    case 4:
        s->remaining |= byte;
        break;
    default:
        if (s->remaining) {
            s->remaining--;
            gh3020_write(s, s->address++, byte);
        }
        return 0;
    }
    s->phase++;
    return 0;
}

static const VMStateDescription vmstate_gh3020 = {
    .name = TYPE_GH3020,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, GH3020State),
        VMSTATE_UINT8_ARRAY(regs, GH3020State, 0x800),
        VMSTATE_UINT32(address, GH3020State),
        VMSTATE_UINT8(address_hi, GH3020State),
        VMSTATE_BOOL(stream, GH3020State),
        VMSTATE_UINT16(remaining, GH3020State),
        VMSTATE_UINT8(phase, GH3020State),
        VMSTATE_UINT8(command, GH3020State),
        VMSTATE_FIFO8(fifo, GH3020State),
        VMSTATE_UINT64(submitted, GH3020State),
        VMSTATE_UINT64(read_bytes, GH3020State),
        VMSTATE_UINT64(discarded_bytes, GH3020State),
        VMSTATE_END_OF_LIST()
    },
};

static void gh3020_realize(SSIPeripheral *dev, Error **errp)
{
    GH3020State *s = GH3020(dev);

    qdev_init_gpio_out(DEVICE(dev), &s->irq, 1);
    fifo8_create(&s->fifo, FIFO_CAPACITY * 4);
}

static void gh3020_finalize(Object *obj)
{
    fifo8_destroy(&GH3020(obj)->fifo);
}

static void gh3020_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add(klass, "raw-samples", "any", NULL,
                              gh3020_input, NULL, NULL);
    object_class_property_add(klass, "status", "any", gh3020_status, NULL,
                              NULL, NULL);
    sc->cs_polarity = SSI_CS_LOW;
    sc->realize = gh3020_realize;
    sc->set_cs = gh3020_select;
    sc->transfer = gh3020_transfer;
    dc->vmsd = &vmstate_gh3020;
    device_class_set_legacy_reset(dc, gh3020_reset);
}

static const TypeInfo gh3020_info = {
    .name = TYPE_GH3020,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(GH3020State),
    .class_init = gh3020_class_init,
    .instance_finalize = gh3020_finalize,
};

static void gh3020_register_types(void)
{
    type_register_static(&gh3020_info);
}

type_init(gh3020_register_types)
