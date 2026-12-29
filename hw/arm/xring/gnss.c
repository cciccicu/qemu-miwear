/*
 * XRING AG3335M, SPI3 on the sensor processor.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "hw/misc/ag3335.h"
#include "hw/arm/wear_flash.h"
#include "t1.h"

#define AG_RESET       14
#define AG_IRQ         18
#define AG_ENABLE      21

static time_t ag_utc(void *opaque)
{
    XRingState *s = opaque;

    return s->rtc_epoch + qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 1000;
}

static void ag_ready(void *opaque)
{
    XRingState *s = opaque;

    xring_gpio_input(s, AG_IRQ, 1);
    xring_gpio_input(s, AG_IRQ, 0);
}

static uint8_t ag_transfer(XRingSSI *bus, uint8_t in, uint32_t i)
{
    return ag3335_spi(bus->soc->sensor.gnss, in, i);
}

static void ag_pin(void *opaque, int pin, int level)
{
    if (pin == AG_ENABLE) {
        ag3335_enable(opaque, level);
    } else {
        ag3335_reset_n(opaque, level);
    }
}

void xring_gnss_init(XRingState *s)
{
    static const Ag3335Bus bus = {
        .utc = ag_utc, .ready = ag_ready, .stream = AG_GROUP_GST,
    };
    size_t size;
    g_autofree char *rom = wear_flash("xring-gnss", &size);
    Ag3335 *g = ag3335_new(OBJECT(s), &bus, s);

    if (!ag3335_identify(g, rom, size)) {
        error_report("xring: need a read-only xring-gnss receiver image "
                     "with one AG3335M version");
        exit(1);
    }
    s->sensor.gnss = g;
    s->sensor.ssi[2].transfer = ag_transfer;
    xring_gpio_connect(s, AG_RESET, qemu_allocate_irq(ag_pin, g, AG_RESET));
    xring_gpio_connect(s, AG_ENABLE, qemu_allocate_irq(ag_pin, g, AG_ENABLE));
}

void xring_gnss_reset(XRingState *s)
{
    ag3335_reset(s->sensor.gnss);
    xring_gpio_input(s, AG_IRQ, 0);
}

void xring_gnss_cleanup(XRingState *s)
{
    qemu_free_irq(s->gpio[0].output[AG_RESET]);
    qemu_free_irq(s->gpio[0].output[AG_ENABLE]);
    g_clear_pointer(&s->sensor.gnss, ag3335_free);
}

void xring_gnss_status(XRingState *s, QDict *d)
{
    ag3335_status(s->sensor.gnss, d);
}
