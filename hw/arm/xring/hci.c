/*
 * T1 H4 to virtual-controller transport.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Reuse the local, two-ended virtual Bluetooth link in qemu-miwear.
 * The AP sees a DesignWare UART, not BES CMU registers or mailboxes.
 * The controller's descriptor ring lives entirely in a private address
 * space. No controller DMA is routed to guest memory.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/bes_btss.h"
#include "t1.h"

#define H4_COMMAND 1
#define H4_ACL     2
#define H4_EVENT   4

#define TABLE       0u
#define TX_HEAD     0x10u
#define TX_DESC     0x20u
#define TX_PAYLOAD  0x100u
#define RX_EXCH     0x1000u
#define RX_SIZE     0x10000u
#define RAM_SIZE    (RX_EXCH + RX_SIZE)
#define DATA_DONE   0x54

struct XRingRadio {
    MemoryRegion ram;
    MemoryRegion *cmu;
    qemu_irq doorbell, incoming;
    uint8_t *mem;
    QEMUTimer timer;
    unsigned pos, size, skip;
    uint32_t desc, start, len;
    bool pending;
};

static void h4_packet(XRingState *s, uint8_t *pkt, unsigned size)
{
    XRingRadio *r = s->radio;
    uint8_t *mem = r->mem;
    if (pkt[0] == H4_COMMAND) {
        uint16_t opcode = lduw_le_p(pkt + 1);

        s->commands++;
        if (opcode == 0x0405 && pkt[3] == 13) { /* Create Connection */
            uint64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);

            s->page_interval_ms = s->last_page_ms ? now - s->last_page_ms : 0;
            s->last_page_ms = now;
        } else if (opcode == 0x0c03) { /* Reset */
            s->last_page_ms = s->page_interval_ms = 0;
        }
        qemu_log_mask_and_addr(LOG_UNIMP, 0x4a060000,
                               "xring-h4 cmd %04x length %d\n",
                               opcode, pkt[3]);
    } else {
        s->acl_tx++;
    }
    stl_le_p(mem + TABLE + 4, TX_HEAD);
    stl_le_p(mem + TX_HEAD, TX_DESC);
    stl_le_p(mem + TX_DESC, 0);
    stl_le_p(mem + TX_DESC + 8, size);
    stl_le_p(mem + TX_DESC + 12, TX_PAYLOAD);
    qemu_irq_pulse(r->doorbell);
}

/*
 * Assemble one H4 packet. Consume an entire oversized ACL packet before
 * accepting another header. No packet payloads in diagnostic output.
 */
void xring_radio_tx(XRingState *s, uint8_t byte)
{
    XRingRadio *r = s->radio;
    uint8_t *pkt = r->mem + TX_PAYLOAD;

    if (r->skip) {
        r->skip--;
        return;
    }
    if (r->pos == 0 && byte != H4_COMMAND && byte != H4_ACL) {
        qemu_log_mask_and_addr(LOG_UNIMP, 0x4a060000,
                               "xring-h4 unexpected type %02x\n", byte);
        return;
    }
    pkt[r->pos++] = byte;
    if (pkt[0] == H4_COMMAND && r->pos == 4) {
        r->size = 4 + pkt[3];
    } else if (pkt[0] == H4_ACL && r->pos == 5) {
        r->size = 5 + lduw_le_p(pkt + 3);
        if (r->size > BES_BTSS_MSG_MAX) {
            r->skip = r->size - r->pos;
            r->size = r->pos = 0;
            qemu_log_mask(LOG_GUEST_ERROR, "xring-h4: oversized ACL\n");
            return;
        }
    }
    if (r->pos == r->size) {
        h4_packet(s, pkt, r->size);
        r->pos = r->size = 0;
    }
}

/*
 * Drain at most one UART FIFO per callback. Leave the controller's
 * receive queue intact while the AP is not reading the serial port.
 */
static void h4_drain(void *opaque)
{
    XRingState *s = opaque;
    XRingRadio *r = s->radio;
    XRingUART *u = &s->uart[1];
    unsigned count = fifo8_num_free(&u->rx);
    uint8_t *mem = r->mem;

    if (!count || !r->pending) {
        return;
    }
    if (!r->len && r->desc >= RX_EXCH && r->desc <= RAM_SIZE - 16) {
        uint8_t *desc = &mem[r->desc];
        r->desc = ldl_le_p(desc);
        r->len = ldl_le_p(desc + 8);
        r->start = ldl_le_p(desc + 12);
        if (r->start < RX_EXCH || r->start >= RAM_SIZE ||
            r->len > RAM_SIZE - r->start || !r->len) {
            r->desc = r->len = 0;
        } else if (mem[r->start] == H4_EVENT) {
            s->events++;
            qemu_log_mask_and_addr(LOG_UNIMP, 0x4a060000,
                                   "xring-h4 event %02x length %d\n",
                                   r->len > 1 ? mem[r->start + 1] : 0, r->len);
        } else if (mem[r->start] == H4_ACL) {
            s->acl_rx++;
        }
    }
    if (r->len) {
        count = MIN(count, r->len);
        xring_uart_receive(u, &mem[r->start], count);
        r->start += count;
        r->len -= count;
    }
    if (!r->len && !r->desc) {
        r->pending = false;
        memory_region_dispatch_write(r->cmu, DATA_DONE, 4, MO_32,
                                     MEMTXATTRS_UNSPECIFIED);
    } else {
        xring_radio_accept(s);
    }
}

void xring_radio_accept(XRingState *s)
{
    XRingRadio *r = s->radio;

    if (r->pending && !timer_pending(&r->timer) &&
        !fifo8_is_full(&s->uart[1].rx)) {
        timer_mod(&r->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  50 * SCALE_US);
    }
}

static void h4_ready(void *opaque, int n, int level)
{
    XRingState *s = opaque;
    XRingRadio *r = s->radio;
    if (level) {
        r->pending = true;
        r->desc = ldl_le_p(r->mem + TABLE);
        xring_radio_accept(s);
    }
}

void xring_radio_init(XRingState *s)
{
    XRingRadio *r = s->radio = g_new0(XRingRadio, 1);
    DeviceState *dev = qdev_new(TYPE_BES_BTSS);

    timer_init_ns(&r->timer, QEMU_CLOCK_VIRTUAL, h4_drain, s);
    memory_region_init_ram_flags_nomigrate(&r->ram, OBJECT(s), "xring.hci",
                                          RAM_SIZE, 0, &error_fatal);
    r->mem = memory_region_get_ram_ptr(&r->ram);
    object_property_add_child(OBJECT(s), "btss", OBJECT(dev));
    object_property_set_link(OBJECT(dev), "downstream", OBJECT(&r->ram),
                             &error_fatal);
    qdev_prop_set_uint32(dev, "shared-table", TABLE);
    qdev_prop_set_uint32(dev, "exch-base", RX_EXCH);
    qdev_prop_set_uint32(dev, "exch-size", RX_SIZE);
    qdev_prop_set_int32(dev, "hci-channel", 0);
    qdev_prop_set_bit(dev, "rx-head-direct", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    r->cmu = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);
    r->doorbell = qdev_get_gpio_in_named(dev, "doorbell", 0);
    r->incoming = qemu_allocate_irq(h4_ready, s, 0);
    qdev_connect_gpio_out_named(dev, "bt2mcu", 0, r->incoming);
}

void xring_radio_reset(XRingState *s)
{
    XRingRadio *r = s->radio;
    r->pos = r->size = r->skip = r->desc = r->len = 0;
    r->pending = false;
    s->events = s->commands = s->acl_rx = s->acl_tx = 0;
    s->last_page_ms = s->page_interval_ms = 0;
    timer_del(&r->timer);
    memset(r->mem, 0, RAM_SIZE);
}

void xring_radio_cleanup(XRingState *s)
{
    timer_deinit(&s->radio->timer);
    qemu_free_irq(s->radio->incoming);
    g_free(s->radio);
}
