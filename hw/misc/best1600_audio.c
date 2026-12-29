/*
 * BEST1600 SYS -> HiFi4, OpenAMP remote side.
 *
 * This models the RPMsg transport and name service, not an Xtensa CPU,
 * codec or audio service. AP announces local endpoint addresses. Without
 * a reader, all 8 AP buffers stay owned by the remote and a ninth
 * announcement blocks (O63). Release an individual descriptor only after
 * parsing it. Actively refuse stream connections to the absent media
 * daemon. The other active client, RPMsgFS, requires a bound endpoint
 * before even its first open. Expose an empty remote /proc directory.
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
/* Vring pair precedes two pools of eight 1 KiB message buffers. */
#define AUDIO_RX_POOL   0x2048b290u
#define AUDIO_RX_END    (AUDIO_RX_POOL + 8 * 1024)
#define TABLE_OFFSET    (AUDIO_TABLE - SRAM_BASE)
#define RSC_VDEV        3
#define HIFI_NOTIFY     BIT(4) /* SYS2DSP / DSP2SYS DATA0 */
#define RPMSG_NS_ADDR   53
#define NS_NAME_SIZE    32
#define NS_CREATE       0
#define NS_DESTROY      1
#define NS_CREATE_ACK   2
#define NS_ACK_FEATURE  BIT(1)
#define NUTTX_ENOENT    2
#define RPMSGFS_STAT    20
#define FS_HEADER_SIZE  16
#define FS_STAT_SIZE    (FS_HEADER_SIZE + 88 + 4)
#define FS_STAT_WIDE    (FS_HEADER_SIZE + 96 + 4)

typedef struct BesAudioLink {
    MemoryRegion io;
    MemoryRegion *ram;
    qemu_irq notify;
    GHashTable *services;
    uint32_t set;
} BesAudioLink;

static bool audio_send(BesAudioLink *s, uint32_t src, uint32_t dst,
                       const uint8_t *data, uint16_t len);

/*
 * NS_CREATE_ACK is negotiated by the NuttX OpenAMP extension. Local
 * and remote address spaces are independent. Reuse the AP's dynamic
 * endpoint number on the remote side for each RPMsgFS client.
 */
static bool audio_ns(BesAudioLink *s, const char *name, uint32_t addr,
                     uint32_t flags)
{
    uint8_t msg[NS_NAME_SIZE + 8] = { 0 };

    g_strlcpy((char *)msg, name, NS_NAME_SIZE);
    stl_le_p(msg + NS_NAME_SIZE, addr);
    stl_le_p(msg + NS_NAME_SIZE + 4, flags);
    return audio_send(s, addr, RPMSG_NS_ADDR, msg, sizeof(msg));
}

/*
 * The power manager opens /mnt/audio/irqs on charger transitions.
 * NuttX fs/rpmsgfs/rpmsgfs_client.c waits synchronously for the server.
 * The mount probes /proc/ repeatedly until STAT succeeds. This
 * transport has no HiFi4 tasks, IRQs or wakelocks to export. Describe
 * the empty mount root, then return -ENOENT for absent files. No paths
 * are forwarded to the host. The request cookie is an opaque byte string.
 *
 * fs/rpmsgfs/rpmsgfs.h: packed 16-byte header, 88 or 96 bytes
 * of stat data (mode at +4), then a union of fd and pathname. The
 * client reserves sizeof(fd) in addition to the NUL-terminated path.
 * N62W sends 123 bytes for this STAT and N62 sends 115.
 */
static void audio_fs(BesAudioLink *s, uint32_t addr,
                     const uint8_t *p, uint16_t len)
{
    uint8_t reply[FS_STAT_WIDE] = { 0 };
    int fixed = len - (int)sizeof("/proc/");
    uint32_t command;

    if (len < FS_HEADER_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: short FS header\n");
        return;
    }
    command = ldl_le_p(p);
    if (!command || command > 22) {
        qemu_log_mask(LOG_UNIMP, "bes.audio: FS command %u\n", command);
        return;
    }
    memcpy(reply, p, FS_HEADER_SIZE);
    if (command == RPMSGFS_STAT &&
        (fixed == FS_STAT_SIZE || fixed == FS_STAT_WIDE) &&
        !memcmp(p + fixed - 4, "/proc/", sizeof("/proc/"))) {
        stl_le_p(reply + 4, 0);
        stl_le_p(reply + FS_HEADER_SIZE + 4, 0040555); /* S_IFDIR | r-x */
        stw_le_p(reply + FS_HEADER_SIZE + 14, 1); /* nlink */
        audio_send(s, addr, addr, reply, fixed);
    } else {
        stl_le_p(reply + 4, -NUTTX_ENOENT);
        if (audio_send(s, addr, addr, reply, FS_HEADER_SIZE)) {
            trace_bes_audio_fs_error(addr, command, len);
        }
    }
}

static void audio_receive(BesAudioLink *s, const uint8_t *p, uint32_t size,
                          bool ns_ack)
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
    if (len > size - 16) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: short RPMsg buffer\n");
        return;
    }
    if (dst != RPMSG_NS_ADDR) {
        name = g_hash_table_lookup(s->services, GUINT_TO_POINTER(src));
        if (ns_ack && dst == src && src >= 1024 && name &&
            g_str_has_prefix(name, "rpmsgfs-")) {
            audio_fs(s, src, p + 16, len);
            return;
        }
        qemu_log_mask(LOG_UNIMP, "bes.audio: unbound RPMsg address %u\n", dst);
        return;
    }
    if (len != NS_NAME_SIZE + 8) {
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
        char *copy;

        if (g_hash_table_size(s->services) >= 256 &&
            !g_hash_table_contains(s->services, GUINT_TO_POINTER(addr))) {
            qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: NS table full\n");
            return;
        }
        copy = g_strndup(name, NS_NAME_SIZE);
        g_hash_table_replace(s->services, GUINT_TO_POINTER(addr), copy);
        name = copy;
    } else if (flags == NS_DESTROY) {
        g_hash_table_remove(s->services, GUINT_TO_POINTER(addr));
    } else {
        qemu_log_mask(LOG_UNIMP, "bes.audio: NS flags %u\n", flags);
        return;
    }
    trace_bes_audio_ns(addr, flags, name, g_hash_table_size(s->services));
    if (flags == NS_CREATE && (g_str_has_prefix(name, "sk:md:audio:") ||
                               g_str_has_prefix(name, "s:md:audio:"))) {
        /* An active socket open wakes on unbind, without a handshake. */
        if (audio_ns(s, name, addr, NS_DESTROY)) {
            trace_bes_audio_reject(addr, name);
        }
    } else if (ns_ack && flags == NS_CREATE && addr >= 1024 &&
               g_str_has_prefix(name, "rpmsgfs-")) {
        audio_ns(s, name, addr, NS_CREATE_ACK);
    }
}

static bool audio_vring(BesAudioLink *s, const uint8_t *table,
                        unsigned index, struct vring *ring, bool *ns_ack)
{
    uint32_t off, da, align, num, used_offset, size;
    uint8_t *start;
    const uint8_t *vdev, *vr;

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
    if (ns_ack) {
        *ns_ack = ldl_le_p(vdev + 16) & NS_ACK_FEATURE;
    }
    vr = vdev + 28 + 20 * index;
    da = ldl_le_p(vr);
    align = ldl_le_p(vr + 4);
    num = ldl_le_p(vr + 8);
    if (align != 8 || num != 8 || da < AUDIO_TABLE + off + 68 ||
        (da & (align - 1))) {
        return false;
    }
    /* OpenAMP split rings: flags + index + entries + event index.
     * Only the start of the used ring is padded to the vring alignment. */
    used_offset = ROUND_UP(num * sizeof(struct vring_desc) +
                           (3 + num) * sizeof(uint16_t), align);
    size = used_offset + 6 + num * sizeof(struct vring_used_elem);
    if (da > (index == 0 ? AUDIO_RX_POOL : AUDIO_END) - size) {
        return false;
    }
    start = (uint8_t *)memory_region_get_ram_ptr(s->ram) + (da - SRAM_BASE);
    ring->num = num;
    ring->desc = (struct vring_desc *)start;
    ring->avail = (struct vring_avail *)(ring->desc + num);
    ring->used = (struct vring_used *)(start + used_offset);
    return true;
}

/* -icount single-thread TCG: publish after all used entries. */
static void audio_publish(BesAudioLink *s, struct vring *ring, uint16_t used)
{
    uint8_t *base = memory_region_get_ram_ptr(s->ram);

    stw_le_p(&ring->used->idx, used);
    memory_region_set_dirty(s->ram, (uint8_t *)ring->used - base,
                            4 + ring->num * sizeof(struct vring_used_elem));
    if (!(lduw_le_p(&ring->avail->flags) & VRING_AVAIL_F_NO_INTERRUPT)) {
        qemu_irq_pulse(s->notify);
    }
}

static bool audio_send(BesAudioLink *s, uint32_t src, uint32_t dst,
                       const uint8_t *data, uint16_t len)
{
    uint8_t *base = memory_region_get_ram_ptr(s->ram);
    struct vring ring;
    uint16_t used, avail;
    const struct vring_desc *desc;
    uint64_t da;
    unsigned i, id;
    uint8_t *p;
    uint32_t size = 16 + len;

    if (!audio_vring(s, base + TABLE_OFFSET, 0, &ring, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: invalid RX vring\n");
        return false;
    }
    used = lduw_le_p(&ring.used->idx);
    avail = lduw_le_p(&ring.avail->idx);
    if (avail == used || (uint16_t)(avail - used) > ring.num) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: RX queue unavailable\n");
        return false;
    }
    i = used % ring.num;
    id = lduw_le_p(&ring.avail->ring[i]);
    if (id >= ring.num) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: bad RX descriptor\n");
        return false;
    }
    desc = &ring.desc[id];
    da = ldq_le_p(&desc->addr);
    if (lduw_le_p(&desc->flags) != VRING_DESC_F_WRITE ||
        da < AUDIO_RX_POOL || da > AUDIO_RX_END - size ||
        ldl_le_p(&desc->len) > AUDIO_RX_END - da ||
        ldl_le_p(&desc->len) < size) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.audio: invalid RX buffer\n");
        return false;
    }

    p = base + (da - SRAM_BASE);
    memset(p, 0, 16);
    stl_le_p(p, src);
    stl_le_p(p + 4, dst);
    stw_le_p(p + 12, len);
    memcpy(p + 16, data, len);
    memory_region_set_dirty(s->ram, da - SRAM_BASE, size);
    stl_le_p(&ring.used->ring[i].id, id);
    stl_le_p(&ring.used->ring[i].len, size);
    audio_publish(s, &ring, used + 1);
    return true;
}

static void audio_kick(BesAudioLink *s)
{
    uint8_t *base = memory_region_get_ram_ptr(s->ram);
    struct vring ring;
    uint16_t used, avail;
    bool progress = false, ns_ack;

    if (!audio_vring(s, base + TABLE_OFFSET, 1, &ring, &ns_ack)) {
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
        audio_receive(s, base + (addr - SRAM_BASE), len, ns_ack);
        stl_le_p(&ring.used->ring[i].id, id);
        stl_le_p(&ring.used->ring[i].len, len);
        used++;
        progress = true;
    }
    if (progress) {
        audio_publish(s, &ring, used);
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
