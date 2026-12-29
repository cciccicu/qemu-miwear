/*
 * UWS6121E boot ROM and serial download port, as connected on P62 LTE.
 *
 * High-level model of the boot ROM, FDL1 and FDL2 wire protocols. FDL1
 * and FDL2 configure the next transport after the AP has transferred the
 * respective loader. They don't run as native code here. MDLOAD occupies
 * its own NOR region. No radio, SIM or network services are provided.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/crc-ccitt.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/char/uws6121.h"
#include "system/reset.h"
#include "trace.h"

#define TYPE_UWS6121 "chardev-uws6121"
OBJECT_DECLARE_SIMPLE_TYPE(Uws6121, UWS6121)

/* Base selectors from the NOR_FLASH_UWS6121E scheme in thinmodem.xml. */
#define FDL1_BASE     0x50800000
#define FDL2_BASE     0x80100500
#define MDLOAD_AREA   0x90000114
#define MDLOAD_WRITE  0x5555aaaa
#define NOR_SIZE      (128 * KiB)

enum {
    START_DATA = 1,
    MIDST_DATA = 2,
    END_DATA = 3,
    EXEC_DATA = 4,
    ERASE_FLASH = 10,
    REP_ACK = 0x80,
    REP_VERSION = 0x81,
};

typedef enum DownloadPort {
    OFF,
    BOOT,
    SYNC_ROM,
    ROM,
    SYNC_FDL1,
    FDL1,
    FDL2,
    MDLOAD,
} DownloadPort;

struct Uws6121 {
    Chardev parent_obj;
    QEMUTimer tx_timer;
    FILE *nor;
    DownloadPort port;
    bool enabled;
    bool pbint;

    /* Single outstanding request, HDLC-style framing, byte stuffing. */
    uint8_t rx[4096];
    unsigned nrx;
    bool in_frame;
    bool escape;
    bool overflow;
    uint8_t tx[128];
    unsigned ntx;
    unsigned sent;

    uint8_t buffer[NOR_SIZE];
    size_t expected;
    size_t received;
    size_t erased;
    bool complete;
};

/* Respond outside PL011's write callback. Feeding it synchronously can
 * re-enter the DMA controller before it has consumed the TX descriptor. */
static void uws_send(void *opaque)
{
    Uws6121 *s = opaque;
    Chardev *chr = CHARDEV(s);
    unsigned n = MIN(qemu_chr_be_can_write(chr), s->ntx - s->sent);
    const uint8_t *p = s->tx + s->sent;

    trace_uws6121_tx(s->port, s->sent, n, s->ntx);
    if (n) {
        s->sent += n;
        qemu_chr_be_write(chr, p, n);
    }
}

static void uws_accept_input(Chardev *chr)
{
    Uws6121 *s = UWS6121(chr);

    if (s->sent < s->ntx && !timer_pending(&s->tx_timer)) {
        timer_mod(&s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  10 * SCALE_US);
    }
}

static void uws_queue(Uws6121 *s, unsigned n, int64_t delay)
{
    s->ntx = n;
    s->sent = 0;
    timer_mod(&s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
}

static void uws_clear_transfer(Uws6121 *s)
{
    s->expected = s->received = 0;
    s->complete = false;
}

static void uws_reset(void *opaque)
{
    Uws6121 *s = opaque;

    timer_del(&s->tx_timer);
    s->port = OFF;
    s->nrx = s->ntx = s->sent = 0;
    s->erased = 0;
    s->enabled = s->pbint = false;
    s->in_frame = s->escape = s->overflow = false;
    uws_clear_transfer(s);
}

static void uws_set_pin(void *opaque, int pin, int level)
{
    Uws6121 *s = opaque;

    trace_uws6121_pin(pin, level);
    if (pin == UWS6121_ENABLE) {
        if (!level) {
            uws_reset(s);
        }
        s->enabled = level;
    } else {
        if (s->enabled && level && !s->pbint && s->port == OFF) {
            /* ROM's power-up request. Allow the AP to arm RX DMA first. */
            s->port = BOOT;
            memset(s->tx, 0x7e, 5);
            uws_queue(s, 5, 10 * SCALE_MS);
        }
        s->pbint = level;
    }
}

qemu_irq uws6121_input(Chardev *chr, unsigned pin)
{
    return qemu_allocate_irq(uws_set_pin, UWS6121(chr), pin);
}

/* The ROM uses CRC-16/XMODEM. FDL switches to the one's complement
 * checksum of big-endian halfwords, with zero padding on odd lengths. */
static uint16_t uws_check(DownloadPort port, const uint8_t *p, size_t len)
{
    uint32_t sum = 0;

    if (port == ROM) {
        return crc_ccitt_false(0, p, len);
    }
    while (len >= 2) {
        sum += lduw_be_p(p);
        len -= 2;
        p += 2;
    }
    if (len) {
        sum += *p << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return ~sum;
}

static void uws_reply(Uws6121 *s, uint16_t cmd, const char *version)
{
    uint8_t buf[48];
    size_t len = version ? strlen(version) + 1 : 0;
    unsigned i, n = 0;

    assert(len + 6 <= sizeof(buf));
    stw_be_p(buf, cmd);
    stw_be_p(buf + 2, len);
    if (len) {
        memcpy(buf + 4, version, len);
    }
    stw_be_p(buf + 4 + len, uws_check(s->port, buf, 4 + len));
    s->tx[n++] = 0x7e;
    for (i = 0; i < 6 + len; i++) {
        uint8_t byte = buf[i];

        if (byte == 0x7e || byte == 0x7d) {
            s->tx[n++] = 0x7d;
            byte ^= 0x20;
        }
        s->tx[n++] = byte;
    }
    s->tx[n++] = 0x7e;
    uws_queue(s, n, 100 * SCALE_US);
}

static bool uws_store(Uws6121 *s, size_t size)
{
    g_autofree uint8_t *verify = g_malloc(size);

    if (fseek(s->nor, 0, SEEK_SET) ||
        fwrite(s->buffer, 1, size, s->nor) != size ||
        fflush(s->nor) ||
        fseek(s->nor, 0, SEEK_SET) ||
        fread(verify, 1, size, s->nor) != size ||
        memcmp(verify, s->buffer, size)) {
        error_report("uws6121: MDLOAD write or readback failed");
        return false;
    }
    return true;
}

static bool uws_begin(Uws6121 *s, uint16_t cmd, const uint8_t *data)
{
    uint32_t base = ldl_be_p(data);
    uint32_t size = ldl_be_p(data + 4);
    uint32_t flags = ldl_be_p(data + 8);

    trace_uws6121_start(s->port, cmd, base, size, flags);
    if (s->expected || !size || size > sizeof(s->buffer)) {
        return false;
    }
    if (cmd == ERASE_FLASH) {
        if (s->port != FDL2 || base != MDLOAD_AREA || flags) {
            return false;
        }
        memset(s->buffer, 0xff, size);
        if (!uws_store(s, size)) {
            return false;
        }
        s->erased = size;
        return true;
    }
    switch (s->port) {
    case ROM:
        if (base != FDL1_BASE || flags || size > 0x14000) {
            return false;
        }
        break;
    case FDL1:
        if (base != FDL2_BASE || flags) {
            return false;
        }
        break;
    case FDL2:
        if (base != MDLOAD_AREA || flags != MDLOAD_WRITE || size > s->erased) {
            return false;
        }
        break;
    default:
        return false;
    }
    s->expected = size;
    return true;
}

static bool uws_command(Uws6121 *s, uint16_t cmd, const uint8_t *p, size_t n)
{
    switch (cmd) {
    case START_DATA:
    case ERASE_FLASH:
        return n == 12 && uws_begin(s, cmd, p);
    case MIDST_DATA:
        if (!n || s->complete || n > s->expected - s->received) {
            return false;
        }
        memcpy(s->buffer + s->received, p, n);
        s->received += n;
        return true;
    case END_DATA:
        if (n || s->complete || !s->expected || s->received != s->expected) {
            return false;
        }
        if (s->port == FDL2) {
            s->erased = 0;
            if (!uws_store(s, s->received)) {
                return false;
            }
        }
        trace_uws6121_loaded(s->port, s->received);
        s->complete = true;
        return true;
    case EXEC_DATA:
        if (n || !s->complete) {
            return false;
        }
        /* Distinguish signed-image containers from the MDLOAD ARM
         * exception vectors. This is format detection only. */
        if (s->port == FDL2) {
            return s->received >= 32 &&
                   (ldl_le_p(s->buffer) & 0xfffff000) == 0xe59ff000;
        }
        return s->received >= 512 && !memcmp(s->buffer, "SIHR", 4);
    default:
        return false;
    }
}

static void uws_packet(Uws6121 *s)
{
    unsigned n = s->nrx;
    uint16_t cmd;

    if (s->overflow || s->escape || n < 6 ||
        n != lduw_be_p(s->rx + 2) + 6 ||
        lduw_be_p(s->rx + n - 2) != uws_check(s->port, s->rx, n - 2)) {
        qemu_log_mask(LOG_GUEST_ERROR, "uws6121: malformed UART frame\n");
        return;
    }
    cmd = lduw_be_p(s->rx);
    if (!uws_command(s, cmd, s->rx + 4, n - 6)) {
        warn_report("uws6121: rejected command %#x in phase %u", cmd, s->port);
        return;
    }
    uws_reply(s, REP_ACK, NULL);
    if (cmd == EXEC_DATA) {
        uws_clear_transfer(s);
        switch (s->port) {
        case ROM:
            s->port = SYNC_FDL1;
            break;
        case FDL1:
            s->port = FDL2;
            break;
        case FDL2:
            s->port = MDLOAD;
            warn_report("uws6121: loader stored, SPI modem service unavailable");
            break;
        default:
            g_assert_not_reached();
        }
    }
}

static void uws_boot(Uws6121 *s, uint8_t b)
{
    uint8_t sum = 0;
    unsigned i;

    if (s->nrx == 0 && b != 0x7e) {
        return;
    }
    s->rx[s->nrx++] = b;
    if (s->nrx != 10) {
        return;
    }
    s->nrx = 0;
    for (i = 0; i < 8; i++) {
        sum += s->rx[i];
    }
    if (lduw_le_p(s->rx + 1) != 10 || s->rx[9] != 0x7d || sum != s->rx[8]) {
        qemu_log_mask(LOG_GUEST_ERROR, "uws6121: invalid boot request\n");
        return;
    }
    /* Boot mode 3 selects the UART download service. */
    if (s->rx[3] != 3) {
        warn_report("uws6121: unsupported boot mode %u", s->rx[3]);
        return;
    }
    memcpy(s->tx, s->rx, 10);
    s->tx[3] = 5;
    s->tx[8] += 5 - 3;
    s->port = SYNC_ROM;
    uws_queue(s, 10, 100 * SCALE_US);
}

static void uws_receive(Uws6121 *s, uint8_t b)
{
    if (s->sent != s->ntx) {
        qemu_log_mask(LOG_GUEST_ERROR, "uws6121: premature UART request\n");
        return;
    }
    switch (s->port) {
    case OFF:
    case MDLOAD:
        return;
    case BOOT:
        uws_boot(s, b);
        return;
    case SYNC_ROM:
    case SYNC_FDL1:
        trace_uws6121_sync(s->port, b);
        if (b != 0x7e) {
            s->nrx = 0;
        } else if (++s->nrx == 4) {
            s->nrx = 0;
            s->port = s->port == SYNC_ROM ? ROM : FDL1;
            uws_reply(s, REP_VERSION, s->port == ROM ?
                      "SPRD3" : "Spreadtrum Boot Block version 1.2");
        }
        return;
    default:
        break;
    }
    if (b == 0x7e) {
        if (s->in_frame && s->nrx) {
            uws_packet(s);
        }
        s->nrx = 0;
        s->escape = s->overflow = false;
        s->in_frame = true;
    } else if (s->in_frame && !s->overflow) {
        if (s->escape) {
            s->escape = false;
            b ^= 0x20;
        } else if (b == 0x7d) {
            s->escape = true;
            return;
        }
        if (s->nrx == sizeof(s->rx)) {
            s->overflow = true;
            return;
        }
        s->rx[s->nrx++] = b;
    }
}

static int uws_write(Chardev *chr, const uint8_t *buf, int len)
{
    Uws6121 *s = UWS6121(chr);
    int i;

    for (i = 0; i < len; i++) {
        uws_receive(s, buf[i]);
    }
    return len;
}

Chardev *uws6121_create(const char *path, Error **errp)
{
    Chardev *chr;
    FILE *nor;

    if (!path) {
        error_setg(errp, "uws6121: modem-nor image required");
        return NULL;
    }
    nor = fopen(path, "r+b");
    if (!nor) {
        error_setg_errno(errp, errno, "uws6121: open '%s'", path);
        return NULL;
    }
    if (fseek(nor, 0, SEEK_END) || ftell(nor) != NOR_SIZE) {
        error_setg(errp, "uws6121: '%s' must be a 128 KiB loader image", path);
        fclose(nor);
        return NULL;
    }
    chr = qemu_chardev_new(NULL, TYPE_UWS6121, NULL, NULL, errp);
    if (!chr) {
        fclose(nor);
        return NULL;
    }
    UWS6121(chr)->nor = nor;
    return chr;
}

static void uws_init(Object *obj)
{
    Uws6121 *s = UWS6121(obj);

    timer_init_ns(&s->tx_timer, QEMU_CLOCK_VIRTUAL, uws_send, s);
    qemu_register_reset(uws_reset, s);
}

static void uws_finalize(Object *obj)
{
    Uws6121 *s = UWS6121(obj);

    qemu_unregister_reset(uws_reset, s);
    timer_del(&s->tx_timer);
    if (s->nor) {
        fclose(s->nor);
    }
}

static void uws_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->internal = true;
    cc->chr_write = uws_write;
    cc->chr_accept_input = uws_accept_input;
}

static const TypeInfo uws_types[] = {
    {
        .name = TYPE_UWS6121,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(Uws6121),
        .instance_init = uws_init,
        .instance_finalize = uws_finalize,
        .class_init = uws_class_init,
    },
};
DEFINE_TYPES(uws_types)
