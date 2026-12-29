/*
 * Marconi audio DSP mailbox peer. SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Both APs are OpenAMP drivers. The mixer sends control messages to the
 * ADSP even if there is no sound device. An unplugged mailbox consumes
 * all eight TX buffers and eventually blocks rpmsg_virtio_get_tx_payload.
 * Implement an RPMsg receive-only sink. Return the descriptor, not an
 * application response. No DSP execution, mixer acknowledgments or audio.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "standard-headers/linux/virtio_ring.h"
#include "standard-headers/linux/virtio_ids.h"
#include "standard-headers/linux/virtio_config.h"
#include "t1.h"

/* ap_dsp_sm_ucache, the only area a descriptor may address. */
#define ADSP_SHM     0x60529000
#define ADSP_SIZE    0x800
#define RPMSG_HDR    16
#define VDEV_RPMSG   3
#define DSP_MIXER    0x50

static bool adsp_receive(XRingState *s, const uint8_t *shm,
                         const struct vring_desc *desc, uint32_t pool)
{
    uint64_t addr = ldq_le_p(&desc->addr);
    unsigned len = ldl_le_p(&desc->len);
    const uint8_t *msg;
    unsigned bytes;

    if (lduw_le_p(&desc->flags) || addr < ADSP_SHM + pool ||
        addr >= ADSP_SHM + ADSP_SIZE || len < RPMSG_HDR ||
        len > ADSP_SHM + ADSP_SIZE - addr) {
        return false;
    }
    msg = shm + (addr - ADSP_SHM);
    bytes = lduw_le_p(msg + 12);
    if (bytes > len - RPMSG_HDR) {
        return false;
    }
    s->adsp_messages++;
    if (ldl_le_p(msg + 4) == DSP_MIXER && bytes >= 4) {
        s->mixer_requests++;
        qemu_log_mask_and_addr(LOG_UNIMP, ADSP_SHM,
                               "xring-adsp mixer op=%08x size=%u\n",
                               ldl_le_p(msg + RPMSG_HDR), bytes);
    }
    return true;
}

/* Return whether to notify the AP of used descriptors on vring 1. */
bool xring_adsp_kick(XRingState *s)
{
    MemoryRegion *ram = &s->ddr.ram;
    uint8_t *shm = memory_region_get_ram_ptr(ram) + (ADSP_SHM - XR_DDR);
    unsigned offset = ldl_le_p(shm + 16);
    const uint8_t *vdev, *vr;
    struct vring_desc *desc;
    struct vring_avail *avail;
    struct vring_used *used;
    uint32_t base, n, align, av, us, pool;
    uint16_t last, count;

    /* Wait for the AP to publish a resource table with the driver up. */
    if (ldl_le_p(shm) != 1 || ldl_le_p(shm + 4) != 1 ||
        offset < 20 || offset > ADSP_SIZE - 68) {
        return false;
    }
    vdev = shm + offset;
    if (ldl_le_p(vdev) != VDEV_RPMSG ||
        ldl_le_p(vdev + 4) != VIRTIO_ID_RPMSG ||
        !(vdev[24] & VIRTIO_CONFIG_S_DRIVER_OK) || vdev[25] != 2) {
        return false;
    }
    /* fw_rsc_vdev is 28 bytes, each fw_rsc_vdev_vring is 20. */
    vr = vdev + 28 + 20;
    base = ldl_le_p(vr) - ADSP_SHM;
    align = ldl_le_p(vr + 4);
    n = ldl_le_p(vr + 8);
    if (base < offset + 68 || base >= ADSP_SIZE ||
        !is_power_of_2(align) || align < 4 || align > ADSP_SIZE ||
        !QEMU_IS_ALIGNED(base, align) || !is_power_of_2(n) || n > 64) {
        goto invalid;
    }
    av = base + n * sizeof(*desc);
    us = ROUND_UP(av + sizeof(*avail) + (n + 1) * 2, align);
    pool = us + sizeof(*used) + n * sizeof(vring_used_elem_t) + 2;
    if (pool >= ADSP_SIZE || !QEMU_IS_ALIGNED(base, 16)) {
        goto invalid;
    }
    desc = (struct vring_desc *)(shm + base);
    avail = (struct vring_avail *)(shm + av);
    used = (struct vring_used *)(shm + us);
    last = lduw_le_p(&used->idx);
    count = lduw_le_p(&avail->idx) - last;
    if (count > n) {
        goto invalid;
    }
    if (!count) {
        return false;
    }
    for (unsigned i = 0; i < count; i++) {
        unsigned slot = (last + i) % n;
        unsigned id = lduw_le_p(&avail->ring[slot]);

        if (id >= n || !adsp_receive(s, shm, &desc[id], pool)) {
            goto invalid;
        }
        stl_le_p(&used->ring[slot].id, id);
        /* OpenAMP reuses the returned capacity, including the header. */
        stl_le_p(&used->ring[slot].len, ldl_le_p(&desc[id].len));
    }
    stw_le_p(&used->idx, last + count);
    memory_region_set_dirty(ram, ADSP_SHM - XR_DDR + us, pool - us);
    return !(lduw_le_p(&avail->flags) & VRING_AVAIL_F_NO_INTERRUPT);

invalid:
    s->adsp_errors++;
    qemu_log_mask(LOG_GUEST_ERROR, "xring-adsp: bad RPMsg TX ring\n");
    return false;
}
