/*
 * BEST1600 SYS -> HiFi4, OpenAMP remote side.
 *
 * This models the RPMsg transport and name service, not an Xtensa CPU,
 * codec or audio service. AP announces local endpoint addresses. Without
 * a reader, all 8 AP buffers stay owned by the remote and a ninth
 * announcement blocks (O63). Release an individual descriptor only after
 * parsing it. Never bind a remote application, acknowledge a service that
 * does not exist or synthesize an RPC result.
 *
 * Wire formats: NuttX rptun_rsc_s, OpenAMP remoteproc.h and rpmsg.h,
 * virtio split queues. The AP is the driver. Shared SRAM layout on these
 * boards: the audio table follows the SYS/CP trace buffer and precedes
 * the secure transport. All DMA is confined to this slice of DTCM.
 *
 * This code is licensed under the GPL version 2 or later.
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/misc/best1700_cmu.h"
#include "standard-headers/linux/virtio_ring.h"
#include "standard-headers/linux/virtio_config.h"
#include "standard-headers/linux/virtio_ids.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "trace.h"

#define SRAM_BASE       0x20000000u
#define AUDIO_TABLE     0x2048b000u
#define AUDIO_END       0x2048f400u
#define TABLE_OFFSET    (AUDIO_TABLE - SRAM_BASE)
#define RSC_VDEV        3
#define HIFI_NOTIFY     BIT(4) /* SYS2DSP / DSP2SYS DATA0 */
#define RPMSG_NS_ADDR   53
#define NS_NAME_SIZE    32
#define NS_CREATE       0
#define NS_DESTROY      1

typedef struct BesAudioLink {
    MemoryRegion io;
    MemoryRegion *ram;
    qemu_irq notify;
    GHashTable *services;
    uint32_t set;
} BesAudioLink;

/* One RPMsg header followed by rpmsg_ns_msg. An endpoint announcement
 * does not establish a connection and needs no RPC reply. */
static void audio_receive(BesAudioLink *s, const uint8_t *p, uint32_t size)
{
    uint32_t src, dst, addr, flags;
    uint16_t len;
    const char *name;

    if (size < 16) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: short RPMsg header\n");
        return;
    }
    src = ldl_le_p(p);
    dst = ldl_le_p(p + 4);
    len = lduw_le_p(p + 12);
    if (dst != RPMSG_NS_ADDR) {
        qemu_log_mask(LOG_UNIMP, "bes.audio: unbound RPMsg address %u\n", dst);
        return;
    }
    if (len != NS_NAME_SIZE + 8 || len > size - 16) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: bad NS length %u\n", len);
        return;
    }
    name = (const char *)p + 16;
    addr = ldl_le_p(p + 16 + NS_NAME_SIZE);
    flags = ldl_le_p(p + 20 + NS_NAME_SIZE);
    if (src != addr || !memchr(name, 0, NS_NAME_SIZE) || !*name) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: bad NS address/name\n");
        return;
    }
    if (flags == NS_CREATE) {
        if (g_hash_table_size(s->services) >= 256 &&
            !g_hash_table_contains(s->services, GUINT_TO_POINTER(addr))) {
            qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: NS table full\n");
            return;
        }
        g_hash_table_replace(s->services, GUINT_TO_POINTER(addr),
                             g_strndup(name, NS_NAME_SIZE));
    } else if (flags == NS_DESTROY) {
        g_hash_table_remove(s->services, GUINT_TO_POINTER(addr));
    } else {
        qemu_log_mask(LOG_UNIMP, "bes.audio: NS flags %u\n", flags);
        return;
    }
    trace_bes_audio_ns(addr, flags, name, g_hash_table_size(s->services));
}

static bool audio_vring(BesAudioLink *s, const uint8_t *table,
                        struct vring *ring)
{
    uint32_t off, da, align, num, used_offset, size;
    uint8_t *start;
    const uint8_t *vdev, *tx;

    if (ldl_le_p(table) != 1 || ldl_le_p(table + 4) != 1) {
        return false;
    }
    off = ldl_le_p(table + 16);
    if (off < 20 || off > 0x100 - 68) {
        return false;
    }
    vdev = table + off;
    if (ldl_le_p(vdev) != RSC_VDEV ||
        ldl_le_p(vdev + 4) != VIRTIO_ID_RPMSG || vdev[25] != 2 ||
        !(vdev[24] & VIRTIO_CONFIG_S_DRIVER_OK)) {
        return false;
    }
    tx = vdev + 28 + 20; /* ring[1] is driver -> device */
    da = ldl_le_p(tx);
    align = ldl_le_p(tx + 4);
    num = ldl_le_p(tx + 8);
    if (align != 8 || num != 8 || da < AUDIO_TABLE + off + 68 ||
        (da & (align - 1))) {
        return false;
    }
    /* OpenAMP split rings: flags + index + entries + event index.
     * Only the start of the used ring is padded to the vring alignment. */
    used_offset = ROUND_UP(num * sizeof(struct vring_desc) +
                           (3 + num) * sizeof(uint16_t), align);
    size = used_offset + 6 + num * sizeof(struct vring_used_elem);
    if (da > AUDIO_END - size) {
        return false;
    }
    start = (uint8_t *)memory_region_get_ram_ptr(s->ram) + (da - SRAM_BASE);
    ring->num = num;
    ring->desc = (struct vring_desc *)start;
    ring->avail = (struct vring_avail *)(ring->desc + num);
    ring->used = (struct vring_used *)(start + used_offset);
    return true;
}

static void audio_kick(BesAudioLink *s)
{
    uint8_t *base = memory_region_get_ram_ptr(s->ram);
    struct vring ring;
    uint16_t used, avail;
    bool progress = false;

    if (!audio_vring(s, base + TABLE_OFFSET, &ring)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: invalid RPMsg table\n");
        return;
    }
    used = lduw_le_p(&ring.used->idx);
    avail = lduw_le_p(&ring.avail->idx);
    if ((uint16_t)(avail - used) > ring.num) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: bad ring indices\n");
        return;
    }
    while (used != avail) {
        unsigned i = used % ring.num;
        unsigned id = lduw_le_p(&ring.avail->ring[i]);
        const struct vring_desc *desc;
        uint64_t addr;
        uint32_t len;

        if (id >= ring.num) {
            qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: bad descriptor %u\n", id);
            break;
        }
        desc = &ring.desc[id];
        addr = ldq_le_p(&desc->addr);
        len = ldl_le_p(&desc->len);
        if (lduw_le_p(&desc->flags) || addr < AUDIO_TABLE ||
            addr >= AUDIO_END || len > AUDIO_END - addr || len < 16) {
            qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: invalid RPMsg buffer\n");
            break;
        }
        audio_receive(s, base + (addr - SRAM_BASE), len);
        stl_le_p(&ring.used->ring[i].id, id);
        stl_le_p(&ring.used->ring[i].len, len);
        used++;
        progress = true;
    }
    if (progress) {
        /* -icount single-thread TCG: publish after all used entries. */
        stw_le_p(&ring.used->idx, used);
        memory_region_set_dirty(s->ram, (uint8_t *)ring.used - base,
                                4 + ring.num * sizeof(struct vring_used_elem));
        if (!(lduw_le_p(&ring.avail->flags) & VRING_AVAIL_F_NO_INTERRUPT)) {
            qemu_irq_pulse(s->notify);
        }
    }
}

static uint64_t dsp_read(void *opaque, hwaddr addr, unsigned size)
{
    BesAudioLink *s = opaque;

    return s->set;
}

static void dsp_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    BesAudioLink *s = opaque;

    trace_bes_cmu_write("sys2dsp", addr, val);
    if (addr) {
        s->set &= ~val;
    } else {
        s->set |= val;
        if (val & HIFI_NOTIFY) {
            audio_kick(s);
            s->set &= ~HIFI_NOTIFY;
        }
    }
}

static const MemoryRegionOps dsp_ops = {
    .read = dsp_read,
    .write = dsp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void audio_reset(void *opaque)
{
    BesAudioLink *s = opaque;

    s->set = 0;
    g_hash_table_remove_all(s->services);
}

void best1600_audio_link(MemoryRegion *ram, qemu_irq notify)
{
    BesAudioLink *s = g_new0(BesAudioLink, 1);

    assert(memory_region_size(ram) >= AUDIO_END - SRAM_BASE);
    s->ram = ram;
    s->notify = notify;
    s->services = g_hash_table_new_full(g_direct_hash, g_direct_equal,
                                         NULL, g_free);
    memory_region_init_io(&s->io, NULL, &dsp_ops, s, "sys2dsp", 8);
    memory_region_add_subregion_overlap(get_system_memory(), 0x500000b8,
                                         &s->io, 1);
    qemu_register_reset(audio_reset, s);
}
