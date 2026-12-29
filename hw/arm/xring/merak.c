/*
 * XRING T1: Merak 3.x TrustEngine, secure host 0.
 *
 * This is a functional, synchronous subset. No OTP programming or
 * import of factory identities. Each emulated part has its own roots.
 * The guest drives all operations through CQ, DMA and CSQ registers.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "system/block-backend.h"
#include "qemu/error-report.h"
#include "crypto/aes.h"
#include "t1.h"

#define TE_BASE     0x40330000u
#define TE_SCA      0x3200
#define TE_HASH     0x3280
#define TE_RNG      0x3300
#define TE_SLOTS    8
#define TE_MAX_DMA  (16 * MiB)

enum {
    TE_INIT = 0x80, TE_PROCESS = 0x40, TE_FINISH = 0x20,
    TE_CLONE = 8, TE_WRAP = 4, TE_UNWRAP = 2, TE_CLEAR = 0xff,
};

typedef struct HashSlot {
    GHmac *mac;
    GChecksum *digest;
    bool last;
} HashSlot;

typedef struct MerakQueue {
    uint32_t op, param[6], result[8];
    unsigned head, count, next, need;
} MerakQueue;

typedef struct XRingMerak {
    MemoryRegion io;
    uint8_t root[2][16];
    HashSlot hash[TE_SLOTS];
    MerakQueue cq[2];
    uint32_t regs[0x800 / 4];
} XRingMerak;

static void te_wipe(void *p, size_t n)
{
    /* Prevent dead-store elimination when erasing temporary key material. */
    volatile uint8_t *v = p;

    while (n--) {
        *v++ = 0;
    }
}

static void hash_clear(HashSlot *h)
{
    g_clear_pointer(&h->mac, g_hmac_unref);
    g_clear_pointer(&h->digest, g_checksum_free);
    h->last = false;
}

/*
 * Never issue recursive MMIO from a descriptor. Both DDR views point
 * to the same allocation. No device address is a host pointer.
 */
static uint8_t *te_dma(XRingState *s, uint64_t addr, size_t len, bool out)
{
    uint64_t offset = (addr & ~(uint64_t)XR_ALIAS) - XR_DDR;
    MemoryRegion *ram = &s->ddr.ram;
    uint64_t size = memory_region_size(ram);

    if (!len || offset >= size || len > size - offset) {
        return NULL;
    }
    if (out) {
        memory_region_set_dirty(ram, offset, len);
    }
    return (uint8_t *)memory_region_get_ram_ptr(ram) + offset;
}

static uint64_t te_ptr(const uint32_t *p)
{
    return p[0] | ((uint64_t)p[1] << 32);
}

/*
 * Model the three encrypted stages of a 128-bit key ladder with AES.
 * Only the device's synthetic root is used. Intermediate values stay
 * inside the engine, unavailable via DMA, MMIO, QOM and diagnostics.
 */
static void te_derive(const uint8_t *root, const uint8_t *ek, uint8_t *out,
                      unsigned len)
{
    AES_KEY aes;
    uint8_t k[16];

    memcpy(k, root, sizeof(k));
    for (unsigned i = 0; i < 3; i++, ek += 16) {
        AES_set_decrypt_key(k, 128, &aes);
        if (i == 2) {
            for (unsigned j = 0; j < len; j += 16) {
                AES_decrypt(ek + j, out + j, &aes);
            }
        } else {
            AES_decrypt(ek, k, &aes);
        }
    }
    te_wipe(k, sizeof(k));
    te_wipe(&aes, sizeof(aes));
}

static bool hash_init(XRingState *s, HashSlot *h, MerakQueue *q)
{
    unsigned kind = extract32(q->op, 2, 2);
    unsigned n = (q->op & 2) ? 32 : 16;
    uint8_t tmp[32];
    const uint8_t *key;

    hash_clear(h);
    /* Standard initial state only. */
    if (extract32(q->op, 7, 4) != 2 || (q->op & BIT(13)) ||
        !te_dma(s, te_ptr(q->param), 32, false)) {
        return false;
    }
    if (!(q->op & BIT(4))) {
        h->digest = g_checksum_new(G_CHECKSUM_SHA256);
        return h->digest != NULL;
    }
    if (kind == 2) {
        /* The external HMAC key is padded to a full SHA-256 block. */
        key = te_dma(s, te_ptr(q->param + 2), 64, false);
        if (!key) {
            return false;
        }
        h->mac = g_hmac_new(G_CHECKSUM_SHA256, key, 64);
    } else if (kind < 2) {
        key = te_dma(s, te_ptr(q->param + 2), 32 + n, false);
        if (!key) {
            return false;
        }
        te_derive(s->merak->root[kind], key, tmp, n);
        h->mac = g_hmac_new(G_CHECKSUM_SHA256, tmp, n);
        te_wipe(tmp, sizeof(tmp));
    }
    return h->mac != NULL;
}

static bool hash_append(XRingState *s, HashSlot *h, uint64_t addr, uint64_t n)
{
    uint8_t *data;

    if (n > TE_MAX_DMA) {
        return false;
    }
    data = te_dma(s, addr, n, false);
    if (!data) {
        return false;
    }
    if (h->mac) {
        g_hmac_update(h->mac, data, n);
    } else {
        g_checksum_update(h->digest, data, n);
    }
    return true;
}

static bool hash_update(XRingState *s, HashSlot *h, MerakQueue *q)
{
    uint64_t cursor, total = 0;

    if ((!h->mac && !h->digest) || h->last) {
        return false;
    }
    h->last = !!(q->op & BIT(4));
    if (h->last != !!(q->op & BIT(3))) {
        return false;
    }
    if (q->op & BIT(5)) {
        return true;
    }
    if (!(q->op & BIT(1))) {
        return hash_append(s, h, te_ptr(q->param + 1),
                           (uint64_t)q->param[0] + 1);
    }

    /* Scatter/gather: size minus one, attributes, 64-bit address. */
    cursor = te_ptr(q->param);
    for (int i = 0; i < 1024; i++, cursor += 16) {
        const uint8_t *entry = te_dma(s, cursor, 16, false);
        uint64_t addr, n;
        if (!entry) {
            return false;
        }
        addr = ldq_le_p(entry + 8);
        if (!addr && ldq_le_p(entry) == UINT64_MAX) {
            return true;
        }
        n = (uint64_t)ldl_le_p(entry) + 1;
        total += n;
        if (total > TE_MAX_DMA || !hash_append(s, h, addr, n)) {
            return false;
        }
    }
    return false;
}

static bool hash_final(XRingState *s, HashSlot *h, MerakQueue *q)
{
    uint8_t hash[32], *dest;
    size_t len = sizeof(hash);
    unsigned n = extract32(q->op, 1, 7) + 1;

    if (!h->last || n > len) {
        return false;
    }
    dest = te_dma(s, te_ptr(q->param + (h->mac ? 4 : 0)), n, true);
    if (!dest) {
        return false;
    }
    if (h->mac) {
        g_hmac_get_digest(h->mac, hash, &len);
    } else if (h->digest) {
        g_checksum_get_digest(h->digest, hash, &len);
    } else {
        return false;
    }
    memcpy(dest, hash, n);
    te_wipe(hash, sizeof(hash));
    s->te_hash++;
    hash_clear(h);
    return true;
}

static unsigned te_words(XRingMerak *t, bool hash, uint32_t op)
{
    unsigned slot = extract32(op, 19, 5);
    if (!hash) {
        return 0;
    }
    switch (op >> 24) {
    case TE_INIT:
        return (op & BIT(4)) ? 4 : 2;
    case TE_PROCESS:
        return (op & BIT(5)) ? 0 : ((op & BIT(1)) ? 2 : 3);
    case TE_FINISH:
        return slot < TE_SLOTS && t->hash[slot].mac ? 6 : 2;
    default:
        return 0;
    }
}

static void te_execute(XRingState *s, bool hash, MerakQueue *q)
{
    XRingMerak *t = s->merak;
    unsigned slot = extract32(q->op, 19, 5);
    HashSlot *h = hash && slot < TE_SLOTS ? &t->hash[slot] : NULL;
    uint32_t *reg = &t->regs[((hash ? TE_HASH : TE_SCA) - 0x3000) / 4];
    unsigned code = 0;
    bool ok = false;

    switch (q->op >> 24) {
    case TE_INIT:
        code = 1;
        ok = h && hash_init(s, h, q);
        break;
    case TE_PROCESS:
        code = 2;
        ok = h && hash_update(s, h, q);
        break;
    case TE_FINISH:
        code = 3;
        ok = h && hash_final(s, h, q);
        break;
    case TE_CLONE:
        code = 4;
        break;
    case TE_WRAP:
        code = 5;
        break;
    case TE_UNWRAP:
        code = 6;
        break;
    case TE_CLEAR:
        code = 7;
        if (h) {
            hash_clear(h);
        }
        ok = slot < TE_SLOTS;
        break;
    }
    if (!ok) {
        if (h) {
            hash_clear(h);
        }
        s->te_failed++;
    }
    reg[(ok ? 0x18 : 0x1c) / 4] |= 1u << slot;
    q->result[(q->head + q->count) % ARRAY_SIZE(q->result)] =
        (slot << 8) | (code << 5) | !ok;
    q->count++;
    q->need = q->next = 0;
    memset(q->param, 0, sizeof(q->param));
    qemu_log_mask_and_addr(LOG_UNIMP, TE_BASE + (hash ? TE_HASH : TE_SCA),
        "xr merak %s op=%08x slot=%u %s\n", hash ? "hash" : "sca",
        q->op, slot, ok ? "done" : "error");
}

static uint32_t te_read(XRingMerak *t, unsigned off)
{
    uint32_t clocks = t->regs[0x708 / 4];
    MerakQueue *q = &t->cq[off >= TE_HASH];

    switch (off) {
    case 0x004: /* major.minor */
        return 3u << 16;
    case 0x008: /* one SCA, HASH and random host */
        return 0x8021;
    case 0x00c:
        return (48u << 21) | 0x210;
    case 0x010:
        return 3;
    case 0x014: /* clocks, shadow load and configuration state */
        return (clocks & 1) ?
            (BIT(24) | BIT(22) | (63u << 16) | BIT(7) | ((clocks & 2) << 5))
            : 0;
    case 0x018:
        return 0x1000;
    case 0x024: /* 4 short and 4 long slots per engine */
        return 0x0b000000 | (4 << 18) | (4 << 12) | (4 << 6) | 4;
    case 0x0d0:
        return 0x10101010;
    case 0x0d4:
        return 0x00066420;
    case 0x0d8:
        return 128 | (128 << 12);
    case TE_HASH + 8:
    case TE_SCA + 8:
        if (q->count) {
            uint32_t result = q->result[q->head];
            q->head = (q->head + 1) % ARRAY_SIZE(q->result);
            q->count--;
            return result;
        }
        return 0;
    case TE_HASH + 0x10:
    case TE_SCA + 0x10:
        return ((q->count < ARRAY_SIZE(q->result) ? 16 : 0) << 11) |
               (q->count << 7);
    case 0x3398:
        return t->regs[0x380 / 4] & 1;
    case 0x3600:
        return t->regs[0x600 / 4] | 1;
    case 0x3610:
        return 4 | (63 << 3);
    default:
        return off >= 0x3000 && off < 0x3800 ?
            t->regs[(off - 0x3000) / 4] : 0;
    }
}

static void te_write(XRingState *s, unsigned off, uint32_t v)
{
    XRingMerak *t = s->merak;
    MerakQueue *q = &t->cq[off >= TE_HASH];
    uint32_t *reg;

    if (off < 0x3000 || off >= 0x3800) {
        return;
    }
    reg = &t->regs[(off - 0x3000) / 4];
    switch (off) {
    case TE_HASH:
    case TE_SCA:
        if (!q->need && q->count < ARRAY_SIZE(q->result)) {
            q->op = v;
            q->need = te_words(t, off == TE_HASH, v);
            if (!q->need) {
                te_execute(s, off == TE_HASH, q);
            }
        }
        break;
    case TE_HASH + 4:
    case TE_SCA + 4:
        if (q->next < q->need) {
            q->param[q->next++] = v;
            if (q->next == q->need) {
                te_execute(s, off == TE_HASH + 4, q);
            }
        }
        break;
    case TE_HASH + 0x14 ... TE_HASH + 0x1c:
    case TE_SCA + 0x14 ... TE_SCA + 0x1c:
    case TE_RNG + 8:
        *reg &= ~v;
        break;
    case TE_RNG:
        *reg = v & ~1u;
        if (v & 1) {
            qemu_guest_getrandom_nofail(reg + 4, 32);
            reg[2] |= 1;
            s->trng_fills++;
        }
        break;
    default:
        *reg = v;
        break;
    }
}

static MemTxResult te_access(void *opaque, hwaddr off, uint64_t *data,
                             unsigned size, MemTxAttrs attrs, bool write)
{
    XRingState *s = opaque;

    if (!attrs.secure && off >= 0x1000) {
        *data = 0;
    } else if (write) {
        te_write(s, off, *data);
    } else {
        *data = te_read(s->merak, off);
    }
    if (off < 0x1000 || off == TE_HASH || off == TE_SCA ||
        (off >= TE_HASH + 8 && off <= TE_HASH + 0x1c) ||
        (off >= TE_RNG && off < TE_RNG + 0x10) || off == 0x3708) {
        qemu_log_mask_and_addr(LOG_UNIMP, TE_BASE + off,
            "xr %08x %c %08x %08x %c\n", s->cpu.cpu->env.regs[15],
            write ? 'W' : 'R', (uint32_t)(TE_BASE + off), (uint32_t)*data,
            attrs.secure ? 'S' : 'N');
    }
    return MEMTX_OK;
}

static MemTxResult te_read_attrs(void *opaque, hwaddr off, uint64_t *val,
                                 unsigned size, MemTxAttrs attrs)
{
    return te_access(opaque, off, val, size, attrs, false);
}

static MemTxResult te_write_attrs(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size, MemTxAttrs attrs)
{
    return te_access(opaque, off, &val, size, attrs, true);
}

static const MemoryRegionOps te_ops = {
    .read_with_attrs = te_read_attrs,
    .write_with_attrs = te_write_attrs,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void xring_merak_reset(XRingState *s)
{
    XRingMerak *t = s->merak;
    for (int i = 0; i < TE_SLOTS; i++) {
        hash_clear(&t->hash[i]);
    }
    memset(t->cq, 0, sizeof(t->cq));
    memset(t->regs, 0, sizeof(t->regs));
    s->te_hash = s->te_failed = s->trng_fills = 0;
}

void xring_merak_cleanup(XRingState *s)
{
    if (s->merak) {
        xring_merak_reset(s);
        te_wipe(s->merak->root, sizeof(s->merak->root));
        g_clear_pointer(&s->merak, g_free);
    }
}

void xring_merak_init(XRingState *s)
{
    XRingMerak *t = g_new0(XRingMerak, 1);
    BlockBackend *nv = blk_by_name("xring-nvram");

    uint8_t page[512];

    s->merak = t;
    /*
     * Both drives are required. Never boot a persistent disk against
     * an unrelated ephemeral OTP, even after a command line error.
     */
    if (!nv || blk_getlength(nv) != 1024 ||
        blk_pread(nv, 512, sizeof(page), page, 0) < 0 ||
        memcmp(page, "XRT1OTP1", 8)) {
        error_report("xring: missing or invalid xring-nvram drive");
        exit(1);
    }
    memcpy(t->root, page + 16, sizeof(t->root));
    te_wipe(page, sizeof(page));
    memory_region_init_io(&t->io, OBJECT(s), &te_ops, s, "xring.merak", 0x4000);
    memory_region_add_subregion(&s->apb, TE_BASE - XR_APB, &t->io);
}
