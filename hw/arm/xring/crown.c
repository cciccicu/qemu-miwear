/*
 * XRING optical crown (MOT58/59 identification and motion registers).
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Both board drivers read 58 59, then a motion flag, two low bytes and
 * a packed high byte. o65m uses a two-wire half-duplex GPIO bus. o62m
 * uses the same protocol via a DesignWare SSI, chip select zero.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "t1.h"

#define MOT_IRQ  119
#define MOT_CLK  148
#define MOT_DATA 149

static uint8_t mot_read(XRingState *s, uint8_t reg)
{
    XRingCrown *c = &s->crown;
    bool y = s->board->crown_y;
    uint8_t value;

    switch (reg) {
    case 0:
        value = 0x58;
        break;
    case 1:
        value = 0x59;
        break;
    case 2:
        /* Snapshot X/Y until the next motion read, release active-low IRQ. */
        c->motion = c->pending;
        c->pending = 0;
        xring_gpio_set(s, MOT_IRQ, true);
        value = c->motion ? 0x80 : 0;
        c->samples += c->motion != 0;
        break;
    case 3:
        value = y ? 0 : c->motion;
        break;
    case 4:
        value = y ? c->motion : 0;
        break;
    case 0x12:
        /* X[11:8] in upper nibble, Y[11:8] in lower nibble. */
        value = ((uint16_t)c->motion >> 8) & 0xf;
        if (!y) {
            value <<= 4;
        }
        break;
    default:
        value = c->regs[reg];
        break;
    }
    c->reads++;
    qemu_log_mask(LOG_UNIMP, "xring-crown R %02x %02x\n", reg, value);
    return value;
}

static void mot_write(XRingState *s, uint8_t reg, uint8_t value)
{
    qemu_log_mask(LOG_UNIMP, "xring-crown W %02x %02x\n", reg, value);
    s->crown.regs[reg] = value;
}

static void mot_clock(void *opaque, int line, int high)
{
    XRingState *s = opaque;
    XRingCrown *c = &s->crown;
    bool data;

    if (high == c->clk) {
        return;
    }
    c->clk = high;
    if (xring_gpio_output(s, MOT_DATA, &data)) {
        if (!high) {
            return;
        }
        c->shift = (c->shift << 1) | data;
        if (++c->bits == 8) {
            if (c->writing) {
                mot_write(s, c->addr, c->shift);
                c->writing = false;
            } else {
                c->addr = c->shift & 0x7f;
                c->writing = (c->shift & 0x80) != 0;
            }
            c->bits = c->shift = 0;
        }
    } else if (!high) {
        if (!c->bits) {
            c->shift = mot_read(s, c->addr);
        }
        xring_gpio_set(s, MOT_DATA, !!(c->shift & 0x80));
        c->shift <<= 1;
        c->bits = (c->bits + 1) & 7;
    }
}

static uint8_t mot_transfer(XRingSSI *bus, uint8_t value, uint32_t frame)
{
    XRingState *s = bus->soc;
    XRingCrown *c = &s->crown;

    if (!(frame & 1)) {
        c->addr = value & 0x7f;
        c->writing = (value & 0x80) != 0;
    } else if (c->writing) {
        mot_write(s, c->addr, value);
    } else {
        return mot_read(s, c->addr);
    }
    return 0xff;
}

/* Raw displacement along the sensor axis. No synthetic key events. */
static void crown_delta(Object *obj, Visitor *v, const char *name,
                        void *opaque, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);
    XRingCrown *c = &s->crown;
    int64_t value;

    if (!visit_type_int(v, name, &value, errp)) {
        return;
    }
    if (value < -2046 || value > 2046 || !value) {
        error_setg(errp, "crown-delta needs 1..2046 signed counts");
        return;
    }
    if (!c->reads) {
        error_setg(errp, "optical crown has not been probed");
        return;
    }
    c->pending = CLAMP(c->pending + value, -2046, 2046);
    c->events++;
    xring_gpio_set(s, MOT_IRQ, !c->pending);
}

void xring_crown_init(XRingState *s)
{
    object_property_add(OBJECT(s), "crown-delta", "int", NULL,
                        crown_delta, NULL, NULL);
    if (s->board->crown_spi) {
        xring_ssi_init(s, &s->crown_ssi, 0x401b0000, mot_transfer);
    } else {
        s->crown_clk = qemu_allocate_irq(mot_clock, s, 0);
        xring_gpio_connect(s, MOT_CLK, s->crown_clk);
    }
}

void xring_crown_reset(XRingState *s)
{
    xring_ssi_reset(&s->crown_ssi);
    memset(&s->crown, 0, sizeof(s->crown));
    xring_gpio_set(s, MOT_IRQ, true);
}
