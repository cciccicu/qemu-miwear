/*
 * XRING PMIC serial register window.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "qemu/cutils.h"
#include "system/rtc.h"
#include "qobject/qlist.h"
#include "hw/input/gpio_keys.h"
#include "hw/core/qdev-properties.h"
#include "t1.h"

#define ADC_DONE   (1u << 8)
#define COUL_DONE  (1u << 11)
#define READ_VALID (1u << 22)

/*
 * The AP subtracts two 48-bit counters, then applies a factor of
 * 1000 / 64 / i_a / 3600 for microampere-hours. Count 64 samples per
 * virtual second, separately for charge and discharge. Raw current
 * has 387 counts/mA and a 2071-count zero offset in both profiles.
 */
#define XR_GAUGE_GAIN 387

static void gauge_accumulate(XRingState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) * 64 / 1000;
    uint64_t ticks = MAX(now - s->gauge.tick, 0);
    int net = s->gauge.net_ma;

    s->gauge.tick = now;
    if (net < 0) {
        s->gauge.in += ticks * XR_GAUGE_GAIN * -net;
    } else {
        s->gauge.out += ticks * XR_GAUGE_GAIN * net;
    }
}

/* Call after changes to load, power input or charger configuration. */
void xring_gauge_update(XRingState *s)
{
    gauge_accumulate(s);
    s->gauge.net_ma = s->gauge.load_ma - xring_charger_ma(s);
}

static void gauge_latch(XRingState *s)
{
    uint16_t *r = s->pmic;
    int net = s->gauge.net_ma;
    uint32_t voltage = s->gauge.mv * 692 + 10620;
    uint32_t current = abs(net) * XR_GAUGE_GAIN + 2071;

    gauge_accumulate(s);
    if (net < 0) {
        current ^= 0xffffff; /* 24-bit one's complement */
    }
    r[0x164 / 4] = voltage >> 16;
    r[0x168 / 4] = voltage;
    r[0x16c / 4] = current >> 16;
    r[0x170 / 4] = current;
    for (unsigned i = 0; i < 3; i++) {
        r[0x1fc / 4 - i] = s->gauge.in >> (i * 16);
        r[0x208 / 4 - i] = s->gauge.out >> (i * 16);
    }
}

void xring_gauge_status(XRingState *s, QDict *d)
{
    qdict_put_int(d, "battery_mv", s->gauge.mv);
    qdict_put_int(d, "battery_load_ma", s->gauge.load_ma);
    qdict_put_int(d, "battery_net_ma", s->gauge.net_ma);
    qdict_put_int(d, "battery_in_raw", s->gauge.in);
    qdict_put_int(d, "battery_out_raw", s->gauge.out);
}

static void gauge_set(Object *obj, Visitor *v, const char *name,
                      void *opaque, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);
    g_autoptr(uint16List) p = NULL;

    if (!visit_type_uint16List(v, name, &p, errp)) {
        return;
    }
    if (!p || !p->next || p->next->next ||
        p->value < 3200 || p->value > 4450 || p->next->value > 600) {
        error_setg(errp, "battery expects [3200..4450 mV, 0..600 mA]");
        return;
    }
    s->gauge.mv = p->value;
    s->gauge.load_ma = p->next->value;
    xring_gauge_update(s);
}

static void pmic_update(XRingState *s)
{
    uint16_t *r = s->pmic;
    bool adc = r[0xb4 / 4] & r[0xb0 / 4] & ADC_DONE;
    r[0xcc / 4] = deposit32(r[0xcc / 4], 1, 1, adc);
    /* Key 0 and 1 edge latches feed sources 8/9 and 6/7 respectively. */
    uint16_t pending = r[0x1098 / 4];

    r[0xcc / 4] = deposit32(r[0xcc / 4], 8, 2, pending >> 2);
    r[0xcc / 4] = deposit32(r[0xcc / 4], 6, 2, pending >> 4);
    /* VBUS attach and detach have separate latches and sources. */
    r[0xcc / 4] = deposit32(r[0xcc / 4], 10, 1, pending >> 1);
    r[0xcc / 4] = deposit32(r[0xcc / 4], 11, 1, pending);
    qemu_set_irq(s->pmic_irq, !!(r[0xcc / 4] & r[0xbc / 4]));
}

void xring_pmic_vbus(XRingState *s, bool online)
{
    if (s->vbus != online) {
        s->vbus = online;
        s->pmic[0x1098 / 4] |= online ? BIT(1) : BIT(0);
        s->vbus_edges++;
        xring_gauge_update(s);
        pmic_update(s);
    }
}

static void auxadc_done(void *opaque)
{
    XRingState *s = opaque;
    uint16_t *r = s->pmic;
    unsigned ch = r[0x2a8 / 4] & 15;

    /*
     * ID resistors are on channels 3 and 4. Use the center of each
     * observed bin, leaving the quantization and board selection to
     * the AP. Other inputs retain the nominal half-reference level.
     */
    r[0x290 / 4] = (ch == 3 || ch == 4) ?
                   s->board->adc_straps[ch - 3] : 2048;
    r[0xb4 / 4] |= ADC_DONE;
    s->adc_samples++;
    pmic_update(s);
}

static void pmic_key(void *opaque, int key, int down)
{
    XRingState *s = opaque;
    unsigned shift = 2 + key * 2;

    if (s->key_down[key] != !!down) {
        s->key_down[key] = !!down;
        s->pmic[0x1098 / 4] |= (down ? 1 : 2) << shift;
        s->key_edges++;
        pmic_update(s);
    }
}

void xring_pmic_init(XRingState *s)
{
    DeviceState *keys = qdev_new(TYPE_GPIO_KEYS);
    QList *list = qlist_new();
    struct tm tm;

    /*
     * Use QEMU's -rtc base. Let virtual time advance the PMIC and the
     * guest timers at the same rate, even with instruction counting.
     */
    qemu_get_timedate(&tm, 0);
    s->rtc_epoch = mktimegm(&tm) - qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 1000;

    s->gauge.mv = 4040;
    s->gauge.load_ma = 5;
    object_property_add(OBJECT(s), "battery", "uint16List", NULL,
                        gauge_set, NULL, NULL);
    for (unsigned i = 0; i < s->board->num_keys; i++) {
        qlist_append_int(list, s->board->keys[i]);
    }
    qdev_prop_set_array(keys, "qcodes", list);
    qdev_realize_and_unref(keys, NULL, &error_fatal);
    for (unsigned i = 0; i < s->board->num_keys; i++) {
        s->key_irq[i] = qemu_allocate_irq(pmic_key, s, i);
        qdev_connect_gpio_out_named(keys, "key", i, s->key_irq[i]);
    }
    s->pmic_irq = qdev_get_gpio_in(DEVICE(&s->cpu), 82);
    timer_init_ns(&s->adc_clock, QEMU_CLOCK_VIRTUAL, auxadc_done, s);
}

uint32_t xring_pmic_read(XRingState *s, uint32_t reg)
{
    uint32_t value = s->pmic[reg >> 2];
    switch (reg) {
    case 0xb4:
        value |= COUL_DONE;
        break;
    case 0x1010:
        /* 32 kHz reference stable after oscillator enable. */
        if (s->pmic[0x1044 / 4] & 1) {
            value |= BIT(10);
        }
        break;
    case 0x50: /* Regulator update complete after buck control strobe. */
    case 0x107c:
        value |= (value & 1) << 1;
        break;
    case 0x1080:
        value = deposit32(value, 13, 1, s->vbus);
        break;
    case 0x111c:
        s->rtc_latched = s->rtc_epoch +
                         qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 1000;
        value = s->rtc_latched & 0xffff;
        break;
    case 0x1120:
        value = s->rtc_latched >> 16;
        break;
    }
    return READ_VALID | value;
}

void xring_pmic_write(XRingState *s, uint32_t reg, uint32_t value)
{
    uint16_t *r = s->pmic;
    if (reg >= 0x500 && reg < 0xa00) {
        r[(reg - 0x500) / 4] |= value;
        if (reg == 0x780 && (value & 4)) {
            timer_mod(&s->adc_clock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      30 * SCALE_US);
        }
    } else if (reg >= 0xa00 && reg < 0xf00) {
        r[(reg - 0xa00) / 4] &= ~value;
        if (reg == 0xc80 && (value & 4)) {
            timer_del(&s->adc_clock);
        }
    } else if (reg == 0x1104 && (value & 1)) {
        uint32_t time = ((uint32_t)r[0x1108 / 4] << 16) | r[0x110c / 4];
        s->rtc_epoch = time - qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 1000;
    } else if (reg == 0x10ac) {
        r[0x1098 / 4] &= ~value;
    } else if (reg == 0xb8) {
        r[0xb4 / 4] &= ~value;
        if (value & COUL_DONE) {
            gauge_latch(s);
        }
    } else {
        r[reg >> 2] = value;
    }
    pmic_update(s);
}

void xring_pmic_reset(XRingState *s)
{
    timer_del(&s->adc_clock);
    s->adc_samples = s->key_edges = s->vbus_edges = 0;
    memset(s->key_down, 0, sizeof(s->key_down));
    qemu_irq_lower(s->pmic_irq);
    memset(s->pmic, 0, sizeof(s->pmic));
    s->gauge.net_ma = 0;
    s->gauge.in = s->gauge.out = 0;
    xring_gauge_update(s);
    gauge_latch(s);
}
