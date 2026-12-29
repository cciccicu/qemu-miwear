/*
 * XRING T1 register blocks.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "system/runstate.h"
#include "t1.h"

static void xr_trace(XRingState *s, uint32_t reg, uint32_t value, bool write)
{
    s->last_pc = current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0;
    /* Never trace TrustEngine parameters or retained data. */
    if ((reg & 0xffff0000) == 0x40330000) {
        return;
    }
    if (s->last_reg == reg && !write) {
        if (!is_power_of_2(++s->repeats)) {
            return;
        }
    } else {
        s->last_reg = reg;
        s->repeats = 0;
    }
    qemu_log_mask_and_addr(LOG_UNIMP, reg, "xr %08x %c %08x %08x x%u\n",
                  s->last_pc, write ? 'W' : 'R', reg,
                  value, s->repeats);
}

static uint32_t xr_get(XRingState *s, uint32_t addr)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->registers,
                                                GUINT_TO_POINTER(addr)));
}

static void xr_put(XRingState *s, uint32_t addr, uint32_t value)
{
    g_hash_table_insert(s->registers, GUINT_TO_POINTER(addr),
                        GUINT_TO_POINTER(value));
}

/*
 * Five mailbox destinations at 0x28-byte intervals. The two Cortex-M
 * security domains have NVIC lines. The ADSP has a local RPMsg sink.
 */
#define XR_MBOX 0x4c120000u
#define MBOX_SPAN 0x28

static uint32_t mailbox_read(XRingState *s, uint32_t offset)
{
    unsigned dst = offset / MBOX_SPAN;
    unsigned hi = (offset >> 2) & 1;
    uint32_t raw = s->mailbox[dst].pending[hi];
    uint32_t enable = s->mailbox[dst].enable[hi];

    switch ((offset % MBOX_SPAN) & ~4u) {
    case 0:
        return enable;
    case 8:
        return raw;
    case 0x20:
        return raw & enable;
    }
    return 0;
}

static void mailbox_write(XRingState *s, uint32_t offset, uint32_t value)
{
    unsigned dst = offset / MBOX_SPAN;
    unsigned hi = (offset >> 2) & 1;
    uint32_t *pending = s->mailbox[dst].pending;
    uint32_t *enable = s->mailbox[dst].enable;

    switch ((offset % MBOX_SPAN) & ~4u) {
    case 0:
        enable[hi] = value;
        break;
    case 0x10:
        pending[hi] |= value;
        /* Channel 1 from AP to audio. Only consume this doorbell. */
        if (dst == 4 && !hi && (value & BIT(1))) {
            pending[0] &= ~BIT(1);
            if (xring_adsp_kick(s)) {
                mailbox_write(s, MBOX_SPAN + 0x10, BIT(4));
            }
        }
        s->mailbox[dst].received++;
        break;
    case 0x18:
        pending[hi] &= ~value;
        s->mailbox[dst].cleared++;
        break;
    }
    if (s->mailbox[dst].irq) {
        qemu_set_irq(s->mailbox[dst].irq, !!((pending[0] & enable[0]) |
                                            (pending[1] & enable[1])));
    }
}

static uint64_t xr_read(void *opaque, hwaddr offset, unsigned size)
{
    XRingState *s = opaque;
    uint32_t addr = offset + XR_APB;
    uint32_t val = xr_get(s, addr);

    s->reads++;

    if (addr == 0x4a0c0034) {
        /* AON SRAM PM sequence: enable domain 4 at CTRL + 0xc bit 1. */
        val = 2 | ((xr_get(s, 0x4a0c000c) >> 1) & 1);
    } else if (addr >= 0x4a0c0024 && addr <= 0x4a0c0038) {
        val = 2 | (xr_get(s, addr - 0x14) & 1);
    } else if (addr == 0x4a0c0040) {
        val = 2 | (xr_get(s, addr - 4) & 1);
    }
    /*
     * Hardware semaphore: read returns previous owner and claims the
     * slot atomically. The AP and TEE use the same bank.
     */
    if ((addr & 0xffffe0ff) == 0x4a020000) {
        xr_put(s, addr, 1);
    }
    switch (addr) {
    case XR_MBOX ... XR_MBOX + 5 * MBOX_SPAN - 1:
        val = mailbox_read(s, addr - XR_MBOX);
        break;
    case XR_DPU ... XR_DPU + 0x1ff:
        val = xring_dpu_read(s, addr - XR_DPU);
        break;
    case XR_DSI ... XR_DSI + 0x1ff:
        val = xring_dsi_read(s, addr - XR_DSI);
        break;
    case 0x40100000:
        val = 0x10000;
        break;
    case 0x4010007c:
        /* Cadence HRS31 major 6 supports extended ADMA2 lengths. */
        val = 6u << 24;
        break;
    case 0x40100014:
        val = xr_get(s, 0x40100000 | (xr_get(s, 0x40100010) & 0xffff));
        break;
    case 0x40100024:
        val |= (val & 1) << 1;
        break;
    case 0x4a110000 ... 0x4a110053:
        val = xring_pvt_read(s, addr - 0x4a110000);
        break;
    case 0x4a150000 ... 0x4a151fff:
        val = xring_pmic_read(s, addr - 0x4a150000);
        break;
    case 0x4a900324: /* uMCTL2 SWSTAT.SW_DONE_ACK */
        val = xr_get(s, addr - 4) & 1;
        break;
    case 0x4a900004: /* STAT: leave initialisation after SW_DONE */
        val = (xr_get(s, 0x4a900320) & 1) &&
              (xr_get(s, 0x4a910000) & 1);
        break;
    case 0x4a910204:
    case 0x4a910304:
        /*
         * Per-lane RAM PHY calibration. Firmware propagates the low
         * delay byte to three taps. Two is a nominal firmware preset.
         */
        if (xr_get(s, addr - 4) & BIT(10)) {
            val = BIT(28) | 2;
        }
        break;
    case 0x4a09c014:
    case 0x4a09c214:
    case 0x4a09c414:
        /* Both PLL enable votes (bias and core) precede lock. */
        val = !!(xr_get(s, addr + 0x2c) & xr_get(s, addr + 0x30));
        break;
    case 0x4a000008:
        /*
         * SP waits for AON bit 13 after enabling this clock and
         * deasserting its reset. The AP also samples adjacent bits.
         */
        if ((xr_get(s, 0x4c030068) & 1) &&
            !(xr_get(s, 0x4c030224) & 1)) {
            val |= BIT(13);
        }
        break;
    case 0x4c0302c4: /* SP clocksource: ticks * 10000 / 32768. */
    case 0x4a000090:
    case 0x4a000094: {
        uint64_t count = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                   XR_AONCLK, NANOSECONDS_PER_SECOND);
        val = addr == 0x4a000094 ? extract64(count, 32, 16) : (uint32_t)count;
    }
        break;
    }
    xr_trace(s, addr, val, false);
    return val;
}

static void xr_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    XRingState *s = opaque;
    uint32_t addr = offset + XR_APB;

    s->writes++;
    /*
     * M1 warm reset sequence, observed on the normal restart path as
     * well as following a panic. Honor the machine's -no-reboot policy.
     */
    if (addr == 0x4c01000c) {
        xring_sensor_control(s, xr_get(s, 0x4c010018), value);
    }
    if (addr == 0x4c01044c && xr_get(s, addr) == 0x80 && value == 0x40) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
    if (addr >= 0x4a110000 && addr < 0x4a110054) {
        xring_pvt_write(s, addr - 0x4a110000, value);
        xr_trace(s, addr, value, true);
        return;
    }
    if (addr >= 0x4a150000 && addr < 0x4a152000) {
        xring_pmic_write(s, addr - 0x4a150000, value);
        xr_trace(s, addr, value, true);
        return;
    }
    if ((addr & 0xffff0000u) == 0x4a000000 ||
        (addr & 0xffff0000u) == 0x4c010000) {
        xring_gpio_route(s, addr, value);
    }
    if (addr >= XR_MBOX && addr < XR_MBOX + 5 * MBOX_SPAN) {
        xr_trace(s, addr, value, true);
        mailbox_write(s, addr - XR_MBOX, value);
        return;
    }
    if (addr >= XR_DPU && addr < XR_DPU + 0x200) {
        xring_dpu_write(s, addr - XR_DPU, value);
        xr_trace(s, addr, value, true);
        return;
    }
    if (addr >= XR_DSI && addr < XR_DSI + 0x200) {
        xring_dsi_write(s, addr - XR_DSI, value);
        xr_trace(s, addr, value, true);
        return;
    }
    if ((addr & 0xffffe0ff) == 0x4a020000) {
        if (value == 0xaa55a55a) {
            xr_put(s, addr, 0);
        }
    } else if (addr == 0x4c0302b4 || addr == 0x4c0302b8) {
        uint32_t old = xr_get(s, 0x4c0302bc);
        xr_put(s, 0x4c0302bc, addr == 0x4c0302b4 ? old | value : old & ~value);
    } else if (addr == 0x40100014) {
        xr_put(s, 0x40100000 | (xr_get(s, 0x40100010) & 0xffff), value);
    } else if ((addr & 0xffffc9f8) == 0x4a09c040 &&
               (addr & 0x3000)) {
        /* PLL vote set/clear aliases at +0x1000 and +0x2000. */
        uint32_t vote = addr & ~0x3000u;
        uint32_t old = xr_get(s, vote);
        xr_put(s, vote, addr & 0x1000 ? old | value : old & ~value);
    } else if (addr == 0x4a0c011c || addr == 0x4a0c021c) {
        uint32_t gate = 0x4a0c001c;
        uint32_t state = xr_get(s, gate);
        state = addr == 0x4a0c011c ? state | value : state & ~value;
        xr_put(s, gate, state);
        xr_put(s, gate + 4, !!(state & 0xf0));
    } else {
        xr_put(s, addr, value);
    }
    xr_trace(s, addr, value, true);
}

static const MemoryRegionOps xr_ops = {
    .read = xr_read,
    .write = xr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t dwt_read(void *opaque, hwaddr offset, unsigned size)
{
    XRingState *s = opaque;
    if (offset == 4) {
        return (uint32_t)muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                   XR_SYSCLK, NANOSECONDS_PER_SECOND);
    }
    return xr_get(s, 0xe0001000 + offset);
}

static void dwt_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    xr_put(opaque, 0xe0001000 + offset, value);
}

static const MemoryRegionOps dwt_ops = {
    .read = dwt_read,
    .write = dwt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

void xring_peripherals_reset(XRingState *s)
{
    g_hash_table_remove_all(s->registers);
    s->reads = s->writes = s->tx = 0;
    s->last_reg = s->repeats = s->last_pc = 0;
    s->last_frame_ms = s->frames = 0;
    s->visible = false;
    s->nfc_ready_edges = 0;
    s->nfc_ready = false;
    s->adsp_messages = s->mixer_requests = s->adsp_errors = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(s->mailbox); i++) {
        memset(s->mailbox[i].enable, 0, sizeof(s->mailbox[i].enable));
        memset(s->mailbox[i].pending, 0, sizeof(s->mailbox[i].pending));
        s->mailbox[i].received = s->mailbox[i].cleared = 0;
        if (s->mailbox[i].irq) {
            qemu_irq_lower(s->mailbox[i].irq);
        }
    }
    xring_merak_reset(s);
    xring_pmic_reset(s);
    xring_pvt_reset(s);
    xring_gpio_reset(s);
    xring_crown_reset(s);
    xring_panel_reset(s);
    xring_uart_reset(s);
    xring_radio_reset(s);
    /* SBL hands off with the AP power domain on. */
    xr_put(s, 0x4a0c0010, 1);
}

void xring_peripherals_init(XRingState *s)
{
    MemoryRegion *mem = get_system_memory();
    s->mailbox[0].irq = qdev_get_gpio_in(DEVICE(&s->cpu), 79);
    s->mailbox[1].irq = qdev_get_gpio_in(DEVICE(&s->cpu), 78);
    s->registers = g_hash_table_new(g_direct_hash, g_direct_equal);
    memory_region_init_io(&s->apb, OBJECT(s), &xr_ops, s, "xring.apb",
                          XR_ALIAS);
    memory_region_add_subregion(mem, XR_APB, &s->apb);
    memory_region_init_alias(&s->apb_s, OBJECT(s), "xring.apb-s", &s->apb,
                             0, XR_ALIAS);
    memory_region_add_subregion(mem, XR_APB + XR_ALIAS, &s->apb_s);
    memory_region_init_io(&s->dwt, OBJECT(s), &dwt_ops, s, "xring.dwt", 0x1000);
    memory_region_add_subregion(&s->cpu.container, 0xe0001000, &s->dwt);
}
