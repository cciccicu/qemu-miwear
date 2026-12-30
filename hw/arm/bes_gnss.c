/*
 * BES sensor processor links to the AG3335. The firmware owns power,
 * reset, the receive DMA ring, and publication of fixes to the AP.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "chardev/char.h"
#include "hw/arm/bes_board.h"
#include "hw/arm/wear_flash.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/pl022.h"
#include "hw/ssi/ssi.h"
#include "system/block-backend.h"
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

#define TYPE_BES_AG_SPI "bes.gnss-spi"
OBJECT_DECLARE_SIMPLE_TYPE(BesGnssSpi, BES_AG_SPI)

struct BesGnssSpi {
    SSIPeripheral parent_obj;
    Ag3335 *chip;
    uint32_t index;
};

struct BesGnss {
    Ag3335 *chip;
    const time_t *rtc_delta;
    qemu_irq enable, reset_n, irq;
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

static void spi_realize(SSIPeripheral *dev, Error **errp)
{
    if (!BES_AG_SPI(dev)->chip) {
        error_setg(errp, "AG3335 requires a connected receiver");
    }
}

static int spi_select(SSIPeripheral *dev, bool high)
{
    BES_AG_SPI(dev)->index = 0;
    return 0;
}

static uint32_t spi_transfer(SSIPeripheral *dev, uint32_t tx)
{
    BesGnssSpi *s = BES_AG_SPI(dev);

    return ag3335_spi(s->chip, tx, s->index++);
}

static void spi_class_init(ObjectClass *oc, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(oc);

    sc->realize = spi_realize;
    sc->cs_polarity = SSI_CS_LOW;
    sc->set_cs = spi_select;
    sc->transfer = spi_transfer;
    DEVICE_CLASS(oc)->user_creatable = false;
}

static const TypeInfo bes_gnss_types[] = {
    {
        .name = TYPE_BES_AG_SPI,
        .parent = TYPE_SSI_PERIPHERAL,
        .instance_size = sizeof(BesGnssSpi),
        .class_init = spi_class_init,
    },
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

    if (s->uart) {
        uart_accept(s->uart);
    } else {
        qemu_irq_pulse(s->irq);
    }
}

/* A single PMU signal can power the receiver and release reset. */
enum {
    GNSS_ENABLE = 1,
    GNSS_RESET_N = 2,
};

static void bes_gnss_pin(void *opaque, int n, int level)
{
    BesGnss *s = opaque;

    if (n & GNSS_ENABLE) {
        ag3335_enable(s->chip, level);
    }
    if (n & GNSS_RESET_N) {
        ag3335_reset_n(s->chip, level);
    }
}

static void bes_gnss_reset(void *opaque)
{
    BesGnss *s = opaque;

    ag3335_reset(s->chip);
    if (s->uart) {
        timer_del(&BES_AG_UART(s->uart)->tx);
    }
}

void bes_gnss_init(BesMachineState *bms, DeviceState *gpio, int gpio_count,
                   DeviceState *pmu, int pmu_base, const time_t *rtc_delta)
{
    const BesBoard *board = bms->board;
    const Ag3335Bus bus = {
        .utc = bes_gnss_utc,
        .ready = bes_gnss_ready,
        .power_status = board->gnss.power_status,
        .stream = board->gnss.binary_nav ? AG_EXTENDED : AG_NMEA,
    };
    BesGnss *s;

    /* Standalone QEMU can omit the optional receiver image. Never
     * substitute the version expected by the firmware in gps.conf. */
    if (!board->gnss.type ||
        (board->gnss.type == BES_GNSS_SPI && !blk_by_name("bes-gnss"))) {
        return;
    }
    s = bms->gnss = g_new0(BesGnss, 1);
    s->rtc_delta = rtc_delta;
    s->chip = ag3335_new(OBJECT(bms), &bus, s);
    if (board->gnss.enable == board->gnss.reset_n) {
        s->enable = qemu_allocate_irq(bes_gnss_pin, s,
                                      GNSS_ENABLE | GNSS_RESET_N);
    } else {
        s->enable = qemu_allocate_irq(bes_gnss_pin, s, GNSS_ENABLE);
        s->reset_n = qemu_allocate_irq(bes_gnss_pin, s, GNSS_RESET_N);
        bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                           board->gnss.reset_n, s->reset_n);
    }
    bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                       board->gnss.enable, s->enable);
    if (board->gnss.type == BES_GNSS_UART) {
        s->uart = qemu_chardev_new(NULL, TYPE_BES_AG_UART, NULL, NULL,
                                   &error_fatal);
        BES_AG_UART(s->uart)->chip = s->chip;
    } else {
        s->irq = qdev_get_gpio_in(gpio, board->gnss.irq);
    }
    if (blk_by_name("bes-gnss")) {
        size_t size;
        g_autofree char *rom = wear_flash("bes-gnss", &size);

        if (!ag3335_identify(s->chip, rom, size)) {
            error_report("bes-gnss: expected one AG3335M version");
            exit(1);
        }
    }
    qemu_register_reset(bes_gnss_reset, s);
}

void bes_gnss_spi(BesMachineState *bms, unsigned index, DeviceState *gpio,
                  DeviceState *controller)
{
    const BesBoard *board = bms->board;
    DeviceState *dev;

    if (!bms->gnss || board->gnss.type != BES_GNSS_SPI ||
        board->gnss.bus != index) {
        return;
    }
    dev = qdev_new(TYPE_BES_AG_SPI);
    BES_AG_SPI(dev)->chip = bms->gnss->chip;
    qdev_prop_set_uint8(dev, "cs", 1);
    ssi_realize_and_unref(dev, PL022(controller)->ssi, &error_fatal);
    qdev_connect_gpio_out(gpio, board->gnss.cs,
                          qdev_get_gpio_in_named(dev, SSI_GPIO_CS, 0));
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
