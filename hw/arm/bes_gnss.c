/*
 * BES sensor processor links to the AG3335. The firmware owns power,
 * reset, the receive DMA ring, and publication of fixes to the AP.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "chardev/char.h"
#include "hw/arm/bes_board.h"
#include "hw/core/irq.h"
#include "hw/misc/ag3335.h"
#include "system/reset.h"
#include "system/rtc.h"

#define TYPE_BES_AG_UART "chardev-bes-gnss"
OBJECT_DECLARE_SIMPLE_TYPE(BesGnssUart, BES_AG_UART)

struct BesGnssUart {
    Chardev parent_obj;
    Ag3335 *chip;
    QEMUTimer tx;
};

struct BesGnss {
    Ag3335 *chip;
    const time_t *rtc_delta;
    qemu_irq enable, reset_n;
    Chardev *uart;
};

/* Let the CPU's PL011 and DMA controller consume one FIFO at a time.
 * Schedule outside the char callback: PL011 can call accept_input()
 * recursively on each DMA read of its data register. */
static void uart_send(void *opaque)
{
    BesGnssUart *s = opaque;
    Chardev *chr = CHARDEV(s);
    uint8_t buf[16];
    int room = qemu_chr_be_can_write(chr);

    if (room > 0) {
        size_t n = ag3335_read(s->chip, buf, MIN(room, sizeof(buf)));

        if (n) {
            qemu_chr_be_write(chr, buf, n);
        }
    }
}

static void uart_accept(Chardev *chr)
{
    BesGnssUart *s = BES_AG_UART(chr);

    if (ag3335_pending(s->chip) && !timer_pending(&s->tx)) {
        timer_mod(&s->tx, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_US);
    }
}

static int uart_write(Chardev *chr, const uint8_t *data, int len)
{
    ag3335_write(BES_AG_UART(chr)->chip, data, len);
    uart_accept(chr);
    return len;
}

static void uart_init(Object *obj)
{
    BesGnssUart *s = BES_AG_UART(obj);

    timer_init_ns(&s->tx, QEMU_CLOCK_VIRTUAL, uart_send, s);
}

static void uart_finalize(Object *obj)
{
    timer_deinit(&BES_AG_UART(obj)->tx);
}

static void uart_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->internal = true;
    cc->chr_write = uart_write;
    cc->chr_accept_input = uart_accept;
}

static const TypeInfo bes_gnss_types[] = {
    {
        .name = TYPE_BES_AG_UART,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(BesGnssUart),
        .instance_init = uart_init,
        .instance_finalize = uart_finalize,
        .class_init = uart_class_init,
    },
};
DEFINE_TYPES(bes_gnss_types)

static time_t bes_gnss_utc(void *opaque)
{
    BesGnss *s = opaque;
    struct tm tm;

    qemu_get_timedate(&tm, *s->rtc_delta);
    return mktimegm(&tm);
}

static void bes_gnss_ready(void *opaque)
{
    BesGnss *s = opaque;

    uart_accept(s->uart);
}

static void bes_gnss_pin(void *opaque, int n, int level)
{
    BesGnss *s = opaque;

    if (n == 0) {
        ag3335_enable(s->chip, level);
    } else {
        ag3335_reset_n(s->chip, level);
    }
}

static void bes_gnss_reset(void *opaque)
{
    BesGnss *s = opaque;

    ag3335_reset(s->chip);
    timer_del(&BES_AG_UART(s->uart)->tx);
}

void bes_gnss_init(BesMachineState *bms, DeviceState *gpio,
                   const time_t *rtc_delta)
{
    static const Ag3335Bus bus = {
        .utc = bes_gnss_utc,
        .ready = bes_gnss_ready,
    };
    const BesBoard *board = bms->board;
    BesGnss *s;

    if (!board->gnss.type) {
        return;
    }
    s = bms->gnss = g_new0(BesGnss, 1);
    s->rtc_delta = rtc_delta;
    s->chip = ag3335_new(OBJECT(bms), &bus, s);
    s->enable = qemu_allocate_irq(bes_gnss_pin, s, 0);
    s->reset_n = qemu_allocate_irq(bes_gnss_pin, s, 1);
    qdev_connect_gpio_out(gpio, board->gnss.enable, s->enable);
    qdev_connect_gpio_out(gpio, board->gnss.reset_n, s->reset_n);
    s->uart = qemu_chardev_new(NULL, TYPE_BES_AG_UART, NULL, NULL,
                               &error_fatal);
    BES_AG_UART(s->uart)->chip = s->chip;
    qemu_register_reset(bes_gnss_reset, s);
}

Chardev *bes_gnss_uart(BesMachineState *bms, unsigned index)
{
    if (bms->gnss && bms->board->gnss.bus == index) {
        return bms->gnss->uart;
    }
    return NULL;
}

void bes_gnss_status(BesGnss *s, QDict *d)
{
    ag3335_status(s->chip, d);
}

void bes_gnss_cleanup(BesGnss *s)
{
    if (s) {
        qemu_unregister_reset(bes_gnss_reset, s);
        qemu_free_irq(s->enable);
        qemu_free_irq(s->reset_n);
        ag3335_free(s->chip);
        g_free(s);
    }
}
