/*
 * T1 DesignWare APB UARTs. UART0 goes to the system console,
 * UART3 transports H4 to the companion controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "system/system.h"
#include "qemu/log.h"
#include "t1.h"

static uint8_t uart_iir(XRingUART *u)
{
    unsigned ier = u->regs[1];

    if ((ier & 1) && !fifo8_is_empty(&u->rx)) {
        return 4;
    }
    return ((ier & 2) && u->thre) ? 2 : 1;
}

static void uart_update(XRingUART *u)
{
    qemu_set_irq(u->irq, uart_iir(u) != 1);
}

static int uart_can_rx(void *opaque)
{
    XRingUART *u = opaque;
    return fifo8_num_free(&u->rx);
}

void xring_uart_receive(XRingUART *u, const uint8_t *data, size_t len)
{
    fifo8_push_all(&u->rx, data, MIN(len, fifo8_num_free(&u->rx)));
    uart_update(u);
}

static void uart_console_rx(void *opaque, const uint8_t *data, int len)
{
    xring_uart_receive(opaque, data, len);
}

static uint64_t uart_read(void *opaque, hwaddr reg, unsigned size)
{
    XRingUART *u = opaque;
    uint32_t val = u->regs[reg / 4];
    bool fifo = u->regs[0x98 / 4] & 1;
    bool data = !fifo8_is_empty(&u->rx);

    if (reg < 8 && (u->regs[3] & 0x80)) {
        return extract32(u->divisor, reg ? 8 : 0, 8);
    }
    switch (reg) {
    case 0:
        val = data ? fifo8_pop(&u->rx) : 0;
        uart_update(u);
        if (u->is_hci) {
            xring_radio_accept(u->soc);
        } else {
            qemu_chr_fe_accept_input(&u->soc->serial);
        }
        break;
    case 8:
        val = (fifo ? 0xc0 : 0) | uart_iir(u);
        if ((val & 0xf) == 2) {
            u->thre = false;
            uart_update(u);
        }
        break;
    case 0x14:
        /* PTIME inverts the meaning of LSR[5] with FIFOs enabled. */
        val = ((u->regs[1] & 0x80) && fifo ? 0x40 : 0x60) | data;
        break;
    case 0x18:
        return 0xb0;
    case 0x7c:
        return 6 | (data << 3) | (fifo8_is_full(&u->rx) << 4);
    case 0x80:
        return 0;
    case 0x84:
        return fifo8_num_used(&u->rx);
    }
    return val;
}

static void uart_write(void *opaque, hwaddr reg, uint64_t value, unsigned size)
{
    XRingUART *u = opaque;
    XRingState *s = u->soc;

    if (reg < 8 && (u->regs[3] & 0x80)) {
        u->divisor = deposit32(u->divisor, reg ? 8 : 0, 8, value);
        return;
    }
    switch (reg) {
    case 0: {
        uint8_t byte = value;
        if (u->is_hci) {
            xring_radio_tx(s, byte);
        } else {
            if (qemu_chr_fe_backend_connected(&s->serial)) {
                qemu_chr_fe_write_all(&s->serial, &byte, 1);
            }
            s->tx++;
        }
        u->thre = true;
        break;
    }
    case 4:
        if ((u->regs[1] ^ value) & 2) {
            u->thre = true;
        }
        u->regs[1] = value;
        break;
    case 8:
    case 0x88:
        if (reg == 8) {
            u->regs[0x98 / 4] = value & 1;
        }
        if (value & 2) {
            fifo8_reset(&u->rx);
        }
        if (value & 4) {
            u->thre = true;
        }
        break;
    default:
        u->regs[reg / 4] = value;
        break;
    }
    uart_update(u);
}

static const MemoryRegionOps uart_ops = {
    .read = uart_read,
    .write = uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

void xring_uart_reset(XRingState *s)
{
    for (unsigned i = 0; i < ARRAY_SIZE(s->uart); i++) {
        XRingUART *u = &s->uart[i];

        memset(u->regs, 0, sizeof(u->regs));
        fifo8_reset(&u->rx);
        u->thre = true;
        u->divisor = 0;
        uart_update(u);
    }
}

void xring_uart_init(XRingState *s)
{
    for (unsigned i = 0; i < ARRAY_SIZE(s->uart); i++) {
        XRingUART *u = &s->uart[i];
        unsigned port = i ? 3 : 0;
        g_autofree char *name = g_strdup_printf("xring.uart%u", port);

        u->soc = s;
        u->is_hci = port == 3;
        u->irq = qdev_get_gpio_in(DEVICE(&s->cpu), 57 + port);
        fifo8_create(&u->rx, 64);
        memory_region_init_io(&u->io, OBJECT(s), &uart_ops, u, name, 0x100);
        memory_region_add_subregion(&s->apb, XR_UART - XR_APB + port * 0x10000,
                                    &u->io);
    }
    if (serial_hd(0)) {
        qemu_chr_fe_init(&s->serial, serial_hd(0), &error_fatal);
        qemu_chr_fe_set_handlers(&s->serial, uart_can_rx, uart_console_rx, NULL,
                                 NULL, &s->uart[0], NULL, true);
    }
}

void xring_uart_cleanup(XRingState *s)
{
    qemu_chr_fe_deinit(&s->serial, false);
    for (unsigned i = 0; i < ARRAY_SIZE(s->uart); i++) {
        fifo8_destroy(&s->uart[i].rx);
    }
}
