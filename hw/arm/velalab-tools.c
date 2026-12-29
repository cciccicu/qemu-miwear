/* SPDX-License-Identifier: GPL-2.0-or-later
 * VelaLab development board extension. Firmware runs the ROM as a task,
 * hardware transports one length-prefixed frame without interpreting it.
 * Chardev and MMIO callbacks are serialized under the BQL.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "chardev/char-fe.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/reset.h"

#define VL_CAPACITY 16384
#define VL_ROM_SIZE 16384
#define TYPE_VL_MAILBOX "velalab-tools"
OBJECT_DECLARE_SIMPLE_TYPE(VLMailbox, VL_MAILBOX)

struct VLMailbox {
    DeviceState parent_obj;
    CharFrontend chr;
    MemoryRegion rom, ram, regs, work;
    char *image;
    uint8_t *data;
    unsigned received;
    bool claimed, abandoned;
};

static int vl_can_read(void *opaque)
{
    /* Keep watching for EOF even when the guest is asleep. */
    return VL_CAPACITY;
}

static void vl_receive(void *opaque, const uint8_t *buf, int len)
{
    VLMailbox *m = opaque;

    if (m->claimed && m->abandoned) {
        /*
         * A disconnected client's frame still belongs to the guest. Reply
         * to the new client with a length-only (busy) transport frame.
         * Never overwrite the mailbox or queue work behind the old request.
         */
        uint8_t busy[4];

        stl_le_p(busy, sizeof(busy));
        qemu_chr_fe_write(&m->chr, busy, sizeof(busy));
        qemu_chr_fe_disconnect(&m->chr);
        return;
    }
    if (m->claimed || len > VL_CAPACITY - m->received) {
        qemu_chr_fe_disconnect(&m->chr);
        return;
    }
    memcpy(m->data + m->received, buf, len);
    m->received += len;
    if (m->received >= 4) {
        uint32_t total = ldl_le_p(m->data);
        if (total < m->received || total > VL_CAPACITY) {
            qemu_chr_fe_disconnect(&m->chr);
        }
    }
}

static void vl_event(void *opaque, QEMUChrEvent event)
{
    VLMailbox *m = opaque;

    if (event == CHR_EVENT_CLOSED) {
        m->received = 0;
        m->abandoned = m->claimed;
    }
}

static uint64_t vl_read(void *opaque, hwaddr addr, unsigned size)
{
    VLMailbox *m = opaque;

    switch (addr) {
    case 0:
        return 0x32544c56; /* VLT2 */
    case 4:
        if (!m->claimed && m->received >= 4 &&
            m->received == ldl_le_p(m->data)) {
            m->claimed = true;
            return m->received;
        }
        return 0;
    case 8:
        return (uint32_t)qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    default:
        return 0;
    }
}

static void vl_write(void *opaque, hwaddr addr, uint64_t len, unsigned size)
{
    VLMailbox *m = opaque;

    if (addr != 4 || !m->claimed) {
        return;
    }
    m->claimed = false;
    m->received = 0;
    if (m->abandoned) {
        m->abandoned = false;
        return;
    }
    /* Never block the emulator waiting for a disconnected or slow client. */
    if (len < 4 || len > VL_CAPACITY ||
        qemu_chr_fe_write(&m->chr, m->data, len) != (int)len) {
        qemu_chr_fe_disconnect(&m->chr);
    }
}

static const MemoryRegionOps vl_ops = {
    .read = vl_read,
    .write = vl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void vl_reset(void *opaque)
{
    VLMailbox *m = opaque;

    m->received = 0;
    m->claimed = m->abandoned = false;
    qemu_chr_fe_disconnect(&m->chr);
}

static bool vl_free(MemoryRegion *mem, hwaddr addr, uint64_t len, Error **errp)
{
    MemoryRegionSection s = memory_region_find(mem, addr, len);
    if (!s.mr) {
        return true;
    }
    error_setg(errp, "velalab-tools: mapping overlaps %s",
               memory_region_name(s.mr));
    memory_region_unref(s.mr);
    return false;
}

static void vl_realize(DeviceState *dev, Error **errp)
{
    VLMailbox *m = VL_MAILBOX(dev);
    MemoryRegion *mem = get_system_memory();
    g_autofree char *image = NULL;
    g_autoptr(GError) err = NULL;
    gsize len;
    uint32_t rom_base, ram_base;

    if (!m->image || !qemu_chr_fe_backend_connected(&m->chr)) {
        error_setg(errp, "velalab-tools requires rom and chardev");
        return;
    }
    if (!g_file_get_contents(m->image, &image, &len, &err)) {
        error_setg(errp, "velalab-tools: %s", err->message);
        return;
    }
    if (len != VL_ROM_SIZE) {
        error_setg(errp, "velalab-tools ROM must be %u bytes", VL_ROM_SIZE);
        return;
    }
    /* The ROM trailer describes a board address pair. Do not overlap
     * existing memory or alter any firmware protection settings. */
    rom_base = ldl_le_p(image + VL_ROM_SIZE - 8);
    ram_base = ldl_le_p(image + VL_ROM_SIZE - 4);
    if (!((rom_base == 0x0a000000 && ram_base == 0x2a000000) ||
          (rom_base == 0x2f000000 && ram_base == 0x3b000000))) {
        error_setg(errp, "velalab-tools: invalid ROM address map");
        return;
    }
    if (!vl_free(mem, rom_base, VL_ROM_SIZE, errp) ||
        !vl_free(mem, ram_base, 0x7000, errp)) {
        return;
    }
    if (!memory_region_init_rom(&m->rom, OBJECT(dev), "velalab.rom",
                                VL_ROM_SIZE, errp) ||
        !memory_region_init_ram(&m->ram, OBJECT(dev), "velalab.mailbox",
                                VL_CAPACITY, errp) ||
        !memory_region_init_ram(&m->work, OBJECT(dev), "velalab.scratch",
                                8192, errp)) {
        return;
    }
    memcpy(memory_region_get_ram_ptr(&m->rom), image, len);
    memory_region_init_io(&m->regs, OBJECT(dev), &vl_ops, m,
                          "velalab.doorbell", 16);
    memory_region_add_subregion(mem, rom_base, &m->rom);
    memory_region_add_subregion(mem, ram_base, &m->ram);
    memory_region_add_subregion(mem, ram_base + 0x4000, &m->regs);
    memory_region_add_subregion(mem, ram_base + 0x5000, &m->work);
    m->data = memory_region_get_ram_ptr(&m->ram);
    qemu_chr_fe_set_handlers(&m->chr, vl_can_read, vl_receive, vl_event,
                             NULL, m, NULL, true);
    qemu_register_reset(vl_reset, m);
}

static const Property vl_props[] = {
    DEFINE_PROP_CHR("chardev", VLMailbox, chr),
    DEFINE_PROP_STRING("rom", VLMailbox, image),
};

static void vl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = vl_realize;
    dc->hotpluggable = false;
    device_class_set_props(dc, vl_props);
    dc->desc = "VelaLab guest service ROM and mailbox";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo vl_info = {
    .name = TYPE_VL_MAILBOX,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(VLMailbox),
    .class_init = vl_class_init,
};

static void vl_register(void)
{
    type_register_static(&vl_info);
}

type_init(vl_register)
