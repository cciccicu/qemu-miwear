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
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qapi/qapi-builtin-visit.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "qobject/qnum.h"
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
    CHANNELS = 8 * 4,
    SIGNAL_CAPACITY = 4096,
    CLOCK_HZ = 32000,
    TICK_NS = NANOSECONDS_PER_SECOND / CLOCK_HZ,
};

typedef struct GHChannel {
    uint8_t slot;
    uint8_t rx;
    uint32_t divider;
} GHChannel;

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
    QEMUTimer *timer;
    uint32_t signal[SIGNAL_CAPACITY];
    uint32_t rate, count;
    int64_t signal_ns, start_ns;
    uint64_t ticks, overruns;
};

static void gh3020_reset(DeviceState *dev)
{
    GH3020State *s = GH3020(dev);

    memset(s->regs, 0, sizeof(s->regs));
    fifo8_reset(&s->fifo);
    s->submitted = s->read_bytes = s->discarded_bytes = 0;
    timer_del(s->timer);
    s->count = s->rate = 0;
    s->ticks = s->overruns = 0;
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

static void gh3020_push(GH3020State *s, uint32_t word)
{
    uint8_t data[4];

    stl_be_p(data, word);
    fifo8_push_all(&s->fifo, data, sizeof(data));
    s->submitted++;
    if (fifo8_num_used(&s->fifo) / 4 >= gh3020_word(s, FIFO_THRESHOLD)) {
        s->regs[IRQ_STATUS + 1] |= IRQ_WATERMARK;
        qemu_irq_raise(s->irq);
    }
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
    if (s->count) {
        error_setg(errp, "GH3020: disable the signal before sending raw words");
    } else if (!gh3020_active(s)) {
        error_setg(errp, "GH3020: conversion is disabled");
    } else if (!count || count > fifo8_num_free(&s->fifo) / 4) {
        error_setg(errp, "GH3020: empty or oversized sample block");
    } else {
        for (uint32List *p = words; p; p = p->next) {
            gh3020_push(s, p->value);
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
static unsigned gh3020_channels(GH3020State *s, GHChannel *channels)
{
    unsigned base = (gh3020_word(s, SAMPLE_RATE) & 0xff) + 1;
    unsigned mask = gh3020_word(s, SLOT_MASK);
    unsigned count = 0;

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
            if (config & BIT(rx + 2)) {
                channels[count++] = (GHChannel) {
                    slot, rx, base * ((config >> 8) + 1)
                };
            }
        }
    }
    return count;
}

/*
 * Optional cyclic input at the ADC, before tagging. A sample is held
 * until the next source period. All receivers see the same signal.
 * Timers follow the conversion clock, including slots with different
 * dividers. Time spent with the converter off produces no FIFO words.
 */
static void gh3020_schedule(GH3020State *s, bool convert)
{
    GHChannel channels[CHANNELS];
    uint32_t words[CHANNELS];
    unsigned count, n = 0;
    uint64_t advance = UINT64_MAX;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t deadline;
    unsigned pos;

    if (!convert) {
        timer_del(s->timer);
        s->start_ns = now;
        s->ticks = 0;
    }
    if (!s->count || !gh3020_active(s)) {
        return;
    }
    count = gh3020_channels(s, channels);
    if (!count) {
        return;
    }
    deadline = s->start_ns + s->ticks * TICK_NS;
    pos = muldiv64(MAX(deadline - s->signal_ns, 0), s->rate,
                   NANOSECONDS_PER_SECOND) % s->count;
    for (unsigned i = 0; i < count; i++) {
        const GHChannel *c = &channels[i];
        unsigned rem = s->ticks % c->divider;

        if (convert && !rem) {
            words[n++] = (uint32_t)c->slot << 29 | c->rx << 27 |
                         s->signal[pos];
        }
        advance = MIN(advance, c->divider - rem);
    }
    /* Never publish half of a simultaneous conversion. */
    if (fifo8_num_free(&s->fifo) < n * 4) {
        s->overruns += n;
    } else {
        for (unsigned i = 0; i < n; i++) {
            gh3020_push(s, words[i]);
        }
    }
    s->ticks += advance;
    timer_mod(s->timer, s->start_ns + s->ticks * TICK_NS);
}

static void gh3020_tick(void *opaque)
{
    gh3020_schedule(opaque, true);
}

static void gh3020_set_signal(GH3020State *s, QDict *d, Error **errp)
{
    QList *samples = d ? qobject_to(QList, qdict_get(d, "samples")) : NULL;
    int64_t rate = d ? qdict_get_try_int(d, "rate", -1) : -1;
    g_autofree uint32_t *values = NULL;
    unsigned count = 0;
    const QListEntry *entry;

    if (d && qdict_size(d) == 1 && qdict_get_try_bool(d, "clear", false)) {
        s->rate = s->count = 0;
        timer_del(s->timer);
        return;
    }
    if (!samples || qdict_size(d) != 2 || rate < 1 || rate > CLOCK_HZ ||
        !qlist_size(samples) || qlist_size(samples) > SIGNAL_CAPACITY) {
        error_setg(errp, "GH3020: expected rate 1..%d and 1..%d samples",
                   CLOCK_HZ, SIGNAL_CAPACITY);
        return;
    }
    values = g_new(uint32_t, qlist_size(samples));
    QLIST_FOREACH_ENTRY(samples, entry) {
        QNum *num = qobject_to(QNum, qlist_entry_obj(entry));
        uint64_t sample;

        if (!num || !qnum_get_try_uint(num, &sample) || sample > 0xffffff) {
            error_setg(errp, "GH3020: expected unsigned 24-bit sample");
            return;
        }
        values[count++] = sample;
    }
    memcpy(s->signal, values, count * sizeof(values[0]));
    s->rate = rate;
    s->count = count;
    s->signal_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    /* Updating the stimulus must not postpone the next conversion. */
    if (!timer_pending(s->timer)) {
        gh3020_schedule(s, false);
    }
}

static void gh3020_signal(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    QObject *value = NULL;

    if (visit_type_any(v, name, &value, errp)) {
        gh3020_set_signal(GH3020(obj), qobject_to(QDict, value), errp);
        qobject_unref(value);
    }
}

static void gh3020_status(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    GH3020State *s = GH3020(obj);
    QDict *d = qdict_new();
    QObject *result = QOBJECT(d);
    GHChannel channels[CHANNELS];
    unsigned count = gh3020_channels(s, channels);
    QList *list = qlist_new();

    for (unsigned i = 0; i < count; i++) {
        QDict *item = qdict_new();

        qdict_put_int(item, "slot", channels[i].slot);
        qdict_put_int(item, "rx", channels[i].rx);
        qdict_put_int(item, "divider", channels[i].divider);
        qlist_append(list, item);
    }
    qdict_put_int(d, "signal_rate", s->rate);
    qdict_put_int(d, "signal_samples", s->count);
    qdict_put_int(d, "overruns", s->overruns);
    qdict_put_bool(d, "enabled", gh3020_active(s));
    qdict_put_int(d, "slots", gh3020_word(s, SLOT_MASK) & 0xff);
    qdict_put(d, "channels", list);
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
    if (s->count && (reg == CONVERSION + 1 || reg == SAMPLE_RATE + 1 ||
                     (reg >= SLOT_SEQUENCE && reg <= SLOT_MASK + 1 &&
                      (reg & 1)) ||
                     (reg >= SLOT_CONFIG &&
                      reg < SLOT_CONFIG + SLOT_STRIDE * 8 &&
                      (reg - SLOT_CONFIG) % SLOT_STRIDE == 1))) {
        gh3020_schedule(s, false);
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

static bool gh3020_valid_signal(void *opaque, int version_id)
{
    GH3020State *s = opaque;

    return s->count <= SIGNAL_CAPACITY && s->rate <= CLOCK_HZ &&
           (s->count == 0) == (s->rate == 0);
}

static const VMStateDescription vmstate_gh3020 = {
    .name = TYPE_GH3020,
    .version_id = 2,
    .minimum_version_id = 2,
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
        VMSTATE_TIMER_PTR(timer, GH3020State),
        VMSTATE_UINT32_ARRAY(signal, GH3020State, SIGNAL_CAPACITY),
        VMSTATE_UINT32(rate, GH3020State),
        VMSTATE_UINT32(count, GH3020State),
        VMSTATE_INT64(signal_ns, GH3020State),
        VMSTATE_INT64(start_ns, GH3020State),
        VMSTATE_UINT64(ticks, GH3020State),
        VMSTATE_UINT64(overruns, GH3020State),
        VMSTATE_VALIDATE("valid-signal", gh3020_valid_signal),
        VMSTATE_END_OF_LIST()
    },
};

static void gh3020_realize(SSIPeripheral *dev, Error **errp)
{
    GH3020State *s = GH3020(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gh3020_tick, s);
    qdev_init_gpio_out(DEVICE(dev), &s->irq, 1);
    fifo8_create(&s->fifo, FIFO_CAPACITY * 4);
}

static void gh3020_finalize(Object *obj)
{
    GH3020State *s = GH3020(obj);

    timer_free(s->timer);
    fifo8_destroy(&s->fifo);
}

static void gh3020_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    object_class_property_add(klass, "signal", "any", NULL,
                              gh3020_signal, NULL, NULL);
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
