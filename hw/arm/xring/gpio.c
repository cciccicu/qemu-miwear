/*
 * XRING T1 AP and always-on GPIO banks.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "t1.h"

enum {
    DATA = 0x00 / 4,
    DIRECTION = 0x04 / 4,
    CLEAR = 0x08 / 4,
    INTEN = 0x30 / 4,
    MASK = 0x34 / 4,
    EDGE = 0x38 / 4,
    POL = 0x3c / 4,
    STATUS = 0x40 / 4,
    RAW = 0x44 / 4,
    EOI = 0x4c / 4,
    GPIO_EXT_PORT = 0x50 / 4,
    BOTH = 0x68 / 4,
};

static uint32_t gpio_raw(XRingGPIO *g)
{
    /*
     * INT_BOTHEDGE overrides INTTYPE_LEVEL on these DW GPIO banks.
     * The S4 programs both edges for GPIO4 without setting EDGE.
     */
    uint32_t edge = g->regs[EDGE] | g->regs[BOTH];
    uint32_t level = ~(g->pins ^ g->regs[POL]);
    return ((level & ~edge) | g->edges) & g->regs[INTEN];
}

static uint32_t gpio_status(XRingGPIO *g)
{
    return gpio_raw(g) & ~g->regs[MASK];
}

static void gpio_update(XRingGPIO *g)
{
    uint32_t status = gpio_status(g);

    qemu_set_irq(g->irq, !!(status & g->mask));
    if (g->sensor_irq) {
        qemu_set_irq(g->sensor_irq, !!(status & ~g->mask));
    }
}

void xring_gpio_set(XRingState *s, unsigned pin, bool state)
{
    XRingGPIO *g;
    uint32_t change;

    assert(pin < XR_NGPIO * 32);
    g = &s->gpio[pin / 32];
    change = g->pins;
    g->pins = deposit32(g->pins, pin % 32, 1, state);
    change ^= g->pins;
    g->edges |= change & g->regs[INTEN] &
                ((g->regs[EDGE] & ~(g->pins ^ g->regs[POL])) |
                 g->regs[BOTH]);
    gpio_update(g);
}

bool xring_gpio_output(XRingState *s, unsigned pin, bool *level)
{
    XRingGPIO *g;
    uint32_t mask = 1u << (pin % 32);

    assert(pin < XR_NGPIO * 32);
    g = &s->gpio[pin / 32];
    *level = (g->regs[DATA] & mask) != 0;
    return (g->regs[DIRECTION] & mask) != 0;
}

void xring_gpio_input(void *opaque, int pin, int level)
{
    XRingState *s = opaque;

    /* A dedicated device output drives the pad, even at logic zero. */
    assert((unsigned)pin < XR_NGPIO * 32);
    s->gpio[pin / 32].driven |= 1u << (pin % 32);
    xring_gpio_set(s, pin, level);
}

void xring_gpio_connect(XRingState *s, unsigned pin, qemu_irq line)
{
    assert(pin < XR_NGPIO * 32);
    s->gpio[pin / 32].output[pin % 32] = line;
}

static void gpio_drive(XRingGPIO *g, uint32_t mask, bool level)
{
    while (mask) {
        unsigned bit = ctz32(mask);
        mask &= mask - 1;
        if (g->output[bit]) {
            qemu_set_irq(g->output[bit], level);
        }
    }
}

void xring_gpio_route(XRingState *s, uint32_t addr, uint32_t value)
{
    for (unsigned i = 0; i < XR_NGPIO; i++) {
        XRingGPIO *g = &s->gpio[i];
        if (addr == g->route) {
            g->mask = value;
            gpio_update(g);
            return;
        }
    }
}

static uint64_t gpio_read(void *opaque, hwaddr reg, unsigned size)
{
    XRingGPIO *g = opaque;

    switch (reg / 4) {
    case STATUS:
        return gpio_status(g);
    case RAW:
        return gpio_raw(g);
    case GPIO_EXT_PORT: {
        /*
         * EXT_PORT samples the pad, not just the output latch. In
         * particular the SP writes DDR for the bank shared with the
         * NFCC. On an IRQ the AP samples DATA_READY here after EOI.
         * Loop back outputs only where no dedicated device is driving.
         * The bidirectional crown interface still follows DDR.
         */
        uint32_t outputs = g->regs[DIRECTION] & ~g->driven;
        return (g->pins & ~outputs) | (g->regs[DATA] & outputs);
    }
    case EOI:
    case CLEAR:
        return 0;
    default:
        return g->regs[reg / 4];
    }
}

static void gpio_write(void *opaque, hwaddr reg, uint64_t value, unsigned size)
{
    XRingGPIO *g = opaque;

    qemu_log_mask_and_addr(LOG_UNIMP, g->base + reg,
                           "xring-gpio W %08x %08x\n", g->base + (uint32_t)reg,
                           (uint32_t)value);
    switch (reg / 4) {
    case DATA:
        g->regs[DATA] |= value;
        gpio_drive(g, value, true);
        break;
    case CLEAR:
        g->regs[DATA] &= ~value;
        gpio_drive(g, value, false);
        break;
    case EOI:
        g->edges &= ~value;
        break;
    case INTEN:
        g->edges &= value;
        g->regs[INTEN] = value;
        break;
    case STATUS:
    case RAW:
    case GPIO_EXT_PORT:
        return;
    default:
        g->regs[reg / 4] = value;
        break;
    }
    gpio_update(g);
}

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void xring_gpio_init(XRingState *s)
{
    static const struct {
        uint32_t base, route, irq;
    } banks[XR_NGPIO] = {
        { 0x4c060000, 0x4c01014c, 76 },
        { 0x4c070000, 0x4c010150, 77 },
        { 0x4a0a0000, 0x4a000058, 70 },
        { 0x4a0b0000, 0x4a000068, 71 },
        { 0x4a0f0000, 0x4a000150, 114 },
    };

    for (unsigned i = 0; i < XR_NGPIO; i++) {
        XRingGPIO *g = &s->gpio[i];
        g_autofree char *name = g_strdup_printf("xring.gpio%u", i);

        g->base = banks[i].base;
        g->route = banks[i].route;
        g->irq = qdev_get_gpio_in(DEVICE(&s->cpu), banks[i].irq);
        memory_region_init_io(&g->mmio, OBJECT(s), &gpio_ops, g, name, 0x80);
        memory_region_add_subregion(&s->apb, g->base - XR_APB, &g->mmio);
    }
}

void xring_gpio_reset(XRingState *s)
{
    for (unsigned i = 0; i < XR_NGPIO; i++) {
        XRingGPIO *g = &s->gpio[i];
        g->pins = g->edges = g->mask = 0;
        memset(g->regs, 0, sizeof(g->regs));
        gpio_update(g);
    }
    xring_gpio_set(s, 41, true); /* CST92xx INT is active low. */
}
