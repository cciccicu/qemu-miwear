/*
 * Marconi display subsystem. DesignWare DSI command mode.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "t1.h"

/* Both board configurations route panel TE to GPIO bank 4, bit 5. */
#define PANEL_TE 133
#define PANEL_RESET_N 53
#define PANEL_POWER 55

/*
 * SH8601Z switches brightness banks in high brightness mode. On resume
 * the driver can leave DCS 51h at zero and directly select HBM. Its 63h
 * field is relative to the top of the normal brightness range.
 */
static bool panel_visible(XRingState *s)
{
    XRingPanel *p = &s->panel;

    return p->power && p->reset_n && p->valid_frame &&
           p->enabled && p->awake &&
           (p->brightness || (p->hbm_mode & BIT(1)));
}

static void panel_paint(XRingState *s)
{
    DisplaySurface *surface = qemu_console_surface(s->con);
    unsigned w = s->board->width;
    unsigned h = s->board->height;

    if (!surface || surface_bits_per_pixel(surface) != 32 ||
        surface_width(surface) != w || surface_height(surface) != h) {
        return;
    }
    for (unsigned row = 0; row < h; row++) {
        uint8_t *dst = surface_data(surface) + row * surface_stride(surface);
        if (s->visible) {
            memcpy(dst, &s->gram[row * w], w * 4);
        } else {
            memset(dst, 0, w * 4);
        }
    }
    qemu_console_update(s->con, 0, 0, w, h);
}

/*
 * The RM690C0 driver on o65m can power down the module without issuing
 * DISPLAY_OFF or SLEEP_IN. Do not redisplay the previous contents of GRAM
 * while the next DSI initialization sequence is in progress.
 */
static void panel_pin(void *opaque, int pin, int level)
{
    XRingState *s = opaque;
    XRingPanel *p = &s->panel;

    if (pin == PANEL_POWER) {
        p->power = level;
    } else {
        p->reset_n = level;
    }
    if (!level) {
        timer_del(&s->te_clock);
        p->valid_frame = p->enabled = p->awake = p->te = false;
        p->idle = false;
        p->hbm_mode = p->hbm_level = 0;
        if (s->visible) {
            s->visible = false;
            panel_paint(s);
        }
    }
}

static void panel_invalidate(void *opaque)
{
    panel_paint(opaque);
}

static const GraphicHwOps panel_ops = {
    .invalidate = panel_invalidate,
};

static void dpu_irq_update(XRingState *s)
{
    uint32_t *r = s->panel.dpu;
    qemu_set_irq(s->dpu_irq, !!(r[0x138 / 4] & r[0x13c / 4]));
}

/* The AP reads the aggregate cause once in the ISR. */
uint32_t xring_dpu_read(XRingState *s, uint32_t reg)
{
    uint32_t value = s->panel.dpu[reg / 4];
    if (reg == 0x138) {
        s->panel.dpu[reg / 4] = 0;
        dpu_irq_update(s);
    }
    return value;
}

static void dpu_complete(void *opaque)
{
    XRingState *s = opaque;
    uint32_t *r = s->panel.dpu;

    r[0xf4 / 4] = 0;
    r[0x138 / 4] |= 1;
    dpu_irq_update(s);
}

/*
 * XRGB8888 command mode. Only scan out from the graphics RAM assigned
 * to the AP, never from arbitrary addresses or recursively from MMIO.
 */
static void dpu_transfer(XRingState *s)
{
    XRingPanel *p = &s->panel;
    uint32_t *r = p->dpu;
    uint32_t addr = r[0x28 / 4];
    uint32_t stride = extract32(r[0x2c / 4], 0, 16);
    unsigned w = extract32(r[0x6c / 4], 0, 13);
    unsigned h = extract32(r[0x6c / 4], 16, 13);
    uint32_t off = addr - 0x20000000u;
    const uint8_t *src;

    p->submitted++;
    if (w != s->board->width || h != s->board->height ||
        stride < w * 4 || (r[0x24 / 4] & 0xf) != 0xc ||
        (uint64_t)off + (h - 1) * stride + w * 4 >
        memory_region_size(&s->graphics.ram)) {
        p->rejected++;
        r[0xf4 / 4] = 0;
        r[0x138 / 4] |= 1u << 31;
        dpu_irq_update(s);
        qemu_log_mask(LOG_GUEST_ERROR, "xring-dpu: unsupported scanout "
                      "%ux%u pitch %u address %08x ctrl %08x\n",
                      w, h, stride, addr, r[0x24 / 4]);
        return;
    }
    src = memory_region_get_ram_ptr(&s->graphics.ram) + off;
    for (unsigned y = 0; y < h; y++) {
        for (unsigned x = 0; x < w; x++) {
            s->gram[y * w + x] = ldl_le_p(src + y * stride + x * 4) |
                                 0xff000000u;
        }
    }
    s->frames++;
    p->valid_frame = p->power && p->reset_n;
    s->last_frame_ms = g_get_real_time() / 1000;
    s->visible = panel_visible(s);
    panel_paint(s);
    /* Model an asynchronous command transfer, completed before next TE. */
    timer_mod(&s->frame_clock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              4 * SCALE_MS);
}

void xring_dpu_write(XRingState *s, uint32_t reg, uint32_t value)
{
    uint32_t *r = s->panel.dpu;
    r[reg / 4] = value;
    if (reg == 0xf4 && (value & 1) && (r[0xec / 4] & 1)) {
        dpu_transfer(s);
    } else if (reg == 0x13c) {
        dpu_irq_update(s);
    }
}

static void te_tick(void *opaque)
{
    XRingState *s = opaque;
    XRingPanel *p = &s->panel;
    if (p->power && p->reset_n && p->awake && p->te) {
        xring_gpio_set(s, PANEL_TE, true);
        xring_gpio_set(s, PANEL_TE, false);
        timer_mod(&s->te_clock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NANOSECONDS_PER_SECOND / 60);
    }
}

void xring_panel_init(XRingState *s)
{
    unsigned w = s->board->width, h = s->board->height;
    s->gram = g_new0(uint32_t, w * h);
    s->con = qemu_graphic_console_create(NULL, 0, &panel_ops, s);
    qemu_console_resize(s->con, w, h);
    xring_gpio_connect(s, PANEL_RESET_N,
                       qemu_allocate_irq(panel_pin, s, PANEL_RESET_N));
    xring_gpio_connect(s, PANEL_POWER,
                       qemu_allocate_irq(panel_pin, s, PANEL_POWER));
    s->dpu_irq = qdev_get_gpio_in(DEVICE(&s->cpu), 41);
    timer_init_ns(&s->frame_clock, QEMU_CLOCK_VIRTUAL, dpu_complete, s);
    timer_init_ns(&s->te_clock, QEMU_CLOCK_VIRTUAL, te_tick, s);
}

void xring_panel_reset(XRingState *s)
{
    timer_del(&s->te_clock);
    timer_del(&s->frame_clock);
    qemu_irq_lower(s->dpu_irq);
    memset(s->gram, 0, s->board->width * s->board->height * 4);
    panel_paint(s);
    memset(&s->panel, 0, sizeof(s->panel));
    s->panel.brightness = 0xff;
}

static uint32_t panel_read(XRingState *s, uint8_t cmd)
{
    uint32_t id = s->board->display_id;
    if (!s->panel.power || !s->panel.reset_n) {
        return 0;
    }
    switch (cmd) {
    case 0x04:
        return (id >> 16) | (id & 0xff00) | (id & 0xff) << 16;
    case 0x0a: /* GET_POWER_MODE */
        /*
         * DCS IDMON is bit 6, independent of DISPLAY_ON and TE.
         * SH8601Z samples it during always-on display ESD checks.
         */
        return (s->panel.awake ? 0x98 : 0) |
               (s->panel.idle ? BIT(6) : 0) |
               (s->panel.enabled ? BIT(2) : 0);
    case 0x52:
        return s->panel.brightness;
    case 0xda:
        return id >> 16;
    case 0xdb:
        return (id >> 8) & 0xff;
    case 0xdc:
        return id & 0xff;
    }
    return 0;
}

static void panel_cmd(XRingState *s, const uint8_t *data, unsigned count)
{
    XRingPanel *p = &s->panel;
    if (count) {
        qemu_log_mask_and_addr(LOG_UNIMP, XR_DSI,
                               "xring-dsi tx %02x %02x (%u)\n",
                               data[0], count > 1 ? data[1] : 0, count);
        /* Keep the last brightness request for bus diagnostics. */
        if ((!p->power || !p->reset_n) && data[0] != 0x51) {
            return;
        }
        switch (data[0]) {
        case 0x10:
        case 0x11:
            p->awake = data[0] == 0x11;
            if (!p->awake) {
                p->idle = false;
                p->hbm_mode = 0;
                p->hbm_level = 0;
            }
            break;
        case 0x28:
        case 0x29:
            p->enabled = data[0] == 0x29;
            break;
        case 0x34:
        case 0x35:
            p->te = data[0] == 0x35;
            break;
        case 0x38: /* EXIT_IDLE_MODE */
        case 0x39: /* ENTER_IDLE_MODE */
            if (count == 1) {
                p->idle = data[0] == 0x39;
            }
            break;
        case 0x51:
            if (count == 2) {
                p->brightness = data[1];
            } else if (count == 3) {
                p->brightness = lduw_be_p(&data[1]);
            }
            break;
        case 0x63:
            if (s->board->sh8601z && count == 2) {
                p->hbm_level = data[1];
            }
            break;
        case 0x66:
            if (s->board->sh8601z && count == 2) {
                p->hbm_mode = data[1];
            }
            break;
        }
        bool visible = panel_visible(s);
        if (s->visible != visible) {
            s->visible = visible;
            panel_paint(s);
        }
        if (p->te && p->awake && !timer_pending(&s->te_clock)) {
            timer_mod(&s->te_clock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      NANOSECONDS_PER_SECOND / 60);
        }
    }
}

static void dsi_header(XRingState *s, uint32_t value)
{
    XRingPanel *p = &s->panel;
    uint8_t bytes[] = { value >> 8, value >> 16 };
    uint16_t count = value >> 8;
    uint32_t type = value & 0x3f;

    p->packets++;
    switch (type) {
    case 0x05: /* DCS short write */
    case 0x13:
        panel_cmd(s, bytes, 1);
        break;
    case 0x15: /* DCS short write, one parameter */
    case 0x23:
        panel_cmd(s, bytes, 2);
        break;
    case 0x29: /* Generic long write */
    case 0x39:
        if (count <= p->tx_len) {
            panel_cmd(s, p->payload, count);
        }
        p->tx_len = 0;
        break;
    case 0x04:
    case 0x14:
    case 0x24:
    case 0x06: /* DCS read */
        p->response = panel_read(s, bytes[0]);
        p->rx_len = 4;
        qemu_log_mask_and_addr(LOG_UNIMP, XR_DSI, "xring-dsi rx %02x -> %08x\n",
                               bytes[0], p->response);
        break;
    }
}

uint32_t xring_dsi_read(XRingState *s, uint32_t reg)
{
    XRingPanel *p = &s->panel;
    switch (reg) {
    case 0x70: /* GEN_PLD_DATA */
        if (p->rx_len) {
            p->rx_len = 0;
            return p->response;
        }
        return 0;
    case 0x74: /* CMD_PKT_STATUS: commands complete synchronously */
        return 5 | (p->rx_len ? 0 : 0x10);
    case 0xb0: /* PHY_STATUS */
        return p->pll | (p->clock_ulps ? 0 : 0xc) |
               (p->data_ulps ? 0 : 0x1fb0);
    }
    return p->dsi[reg / 4];
}

void xring_dsi_write(XRingState *s, uint32_t reg, uint32_t value)
{
    XRingPanel *p = &s->panel;
    switch (reg) {
    case 0x6c:
        dsi_header(s, value);
        break;
    case 0x70:
        if (p->tx_len + 4 <= sizeof(p->payload)) {
            stl_le_p(&p->payload[p->tx_len], value);
            p->tx_len += 4;
        }
        break;
    case 0xa0: /* PHY_RSTZ */
        if (value & 8) {
            p->pll = true;
        } else if (p->clock_ulps && p->data_ulps) {
            p->pll = false;
        }
        break;
    case 0xa8: /* PHY_ULPS_CTRL */
        if (value & 3) {
            p->clock_ulps = !(value & 2);
        }
        if (value & 12) {
            p->data_ulps = !(value & 8);
        }
        if (p->clock_ulps && p->data_ulps && !(p->dsi[0xa0 / 4] & 8)) {
            p->pll = false;
        }
        break;
    }
    p->dsi[reg / 4] = value;
}
