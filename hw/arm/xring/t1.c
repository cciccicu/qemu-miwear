/*
 * XRING T1 (Marconi) wearable board.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/loader.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "hw/sd/sdhci.h"
#include "hw/sd/sd.h"
#include "hw/misc/vsi_vglite.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "t1.h"

/*
 * The TEE programs the SAU for even 256 MiB windows, with its own
 * NSC veneer. The CoreSight PPB at E0003xxx is a local CPU block.
 */
static void xr_attribution(IDAUInterface *ii, uint32_t addr,
                           int *region, bool *exempt, bool *ns, bool *nsc)
{
    XRingState *s = XRING_MACHINE(ii);
    bool tee = ((addr | XR_ALIAS) - s->tee) < s->tee_size;

    /*
     * Protect the TEE on both aliases. Only its secure aperture may
     * contain gateways. Callability also requires the guest SAU.
     */
    *region = tee ? 16 : addr >> 28;
    *exempt = (addr & 0xfffff000) == 0xe0003000;
    *ns = !(addr & XR_ALIAS) && !tee;
    *nsc = tee && (addr & XR_ALIAS);
}

static const XRingBoard boards[] = {
    {
        .name = "o65m", .width = 432, .height = 514, .num_keys = 1,
        .keys = { Q_KEY_CODE_HOME },
        .adc_straps = { 2446, 136 }, /* C01, hw_board_x1b */
        .display_id = 0x350220,
    }, {
        .name = "o62m", .width = 466, .height = 466, .num_keys = 2,
        .keys = { Q_KEY_CODE_PGDN, Q_KEY_CODE_HOME },
        .adc_straps = { 136, 1547 }, /* C00, hw_board_x81 */
        .display_id = 0x320140, .stk31850 = true, .sh8601z = true,
        .crown_spi = true, .crown_y = true, .bmi270 = true, .da9168 = true,
        .mspc120 = true, .sn220 = true,
    },
};

/* Read an external peripheral's private flash, never the live eMMC. */
void *xring_flash(const char *name, size_t *length)
{
    BlockBackend *blk = blk_by_name(name);
    int64_t size;
    void *rom;

    if (!blk || blk_is_writable(blk)) {
        error_report("xring: need a read-only %s drive", name);
        exit(1);
    }
    size = blk_getlength(blk);
    if (size < 512 || size > 4 * MiB) {
        error_report("xring: invalid %s flash size", name);
        exit(1);
    }
    rom = g_malloc(size);
    if (blk_pread(blk, 0, size, rom, 0) < 0) {
        error_report("xring: could not read %s", name);
        exit(1);
    }
    *length = size;
    return rom;
}

static void xr_bank(XRingState *s, XRingBank *bank, const char *name,
                    hwaddr addr, hwaddr size)
{
    g_autofree char *alias = g_strdup_printf("%s-s", name);

    memory_region_init_ram(&bank->ram, NULL, name, size, &error_fatal);
    memory_region_add_subregion(get_system_memory(), addr, &bank->ram);
    memory_region_init_alias(&bank->alias, OBJECT(s), alias, &bank->ram,
                             0, size);
    memory_region_add_subregion(get_system_memory(), addr + XR_ALIAS,
                                &bank->alias);
}

static void xr_reset(MachineState *ms, ResetType type)
{
    XRingState *s = XRING_MACHINE(ms);
    ARMv7MState *m = &s->cpu;
    CPUARMState *env = &m->cpu->env;

    qemu_devices_reset(type);
    xring_peripherals_reset(s);
    xring_timer_reset(s);
    if (s->sensor.enabled) {
        for (unsigned i = 0; i < ARRAY_SIZE(s->sensor.ssi); i++) {
            xring_ssi_reset(&s->sensor.ssi[i]);
        }
        xring_imu_reset(s);
        xring_gnss_reset(s);
        s->sensor.cpu.cpu->init_svtor = 0;
        cpu_reset(CPU(s->sensor.cpu.cpu));
    }
    cpu_reset(CPU(m->cpu));
    /*
     * SBL hands off a boot-mode pointer in R0. Supply a normal-boot word
     * at the end of the mmap page. The original secure vector table,
     * TEE, NS setup and transition to the AP execute in the M55.
     */
    env->regs[0] = XR_DDR + XR_ALIAS + 0xfc0;
    env->v7m.basepri[M_REG_S] = 0x80;
    arm_rebuild_hflags(env);
    info_report("xring %s reset pc=0x%08x sp=0x%08x tee",
                s->profile, env->regs[15], env->regs[13]);
}

/*
 * The launcher also validates these records on import. Check direct QEMU
 * invocations and instance files edited after import independently.
 * Entries ending in _f can intentionally overlap the active mappings.
 */
typedef struct XRingImage {
    uint32_t addr, size;
} XRingImage;

static XRingImage xr_mapping(const uint8_t *map, size_t len, const char *tag)
{
    XRingImage image = { 0 };

    for (size_t i = 0; i + 32 <= len; i += 32) {
        uint32_t addr = ldl_le_p(map + i + 20);
        uint32_t size = ldl_le_p(map + i + 24);

        if (strncmp((const char *)map + i, tag, 20)) {
            continue;
        }
        if (image.size || addr < XR_DDR || !QEMU_IS_ALIGNED(addr, 1024) ||
            size < 8 || (uint64_t)addr + size > XR_DDR + 64 * MiB ||
            ldl_le_p(map + i + 28) != 1) {
            error_report("xring: invalid or duplicate %s mapping", tag);
            exit(1);
        }
        image.addr = addr;
        image.size = size;
    }
    if (!image.size) {
        error_report("xring: no %s entry in vela_mmap.bin", tag);
        exit(1);
    }
    return image;
}

static uint32_t xr_image(XRingImage image, const char *path, uint32_t alias)
{
    uint32_t base = image.addr + alias;
    ssize_t n = load_image_targphys(path, image.addr, image.size, &error_fatal);
    const uint8_t *vec = rom_ptr_for_as(&address_space_memory, image.addr, 8);
    uint32_t sp, pc;

    if (n < 8 || !vec) {
        error_report("xring: no vector table in %s", path);
        exit(1);
    }
    sp = ldl_le_p(vec);
    pc = ldl_le_p(vec + 4);
    if (!QEMU_IS_ALIGNED(sp, 8) || sp <= base || sp > base + image.size ||
        !(pc & 1) || pc < base + 8 || pc >= base + n) {
        error_report("xring: invalid initial MSP or Thumb entry in %s", path);
        exit(1);
    }
    return base;
}

/*
 * Cadence eMMC: the XRING wrapper implements the PHY access port
 * separately. The slot register set at +0x200 is standard SDHCI.
 */
static void xr_emmc_init(XRingState *s)
{
    DriveInfo *dinfo = drive_get(IF_SD, 0, 0);
    DeviceState *host = qdev_new(TYPE_SYSBUS_SDHCI);
    DeviceState *card;
    BlockBackend *nv = blk_by_name("xring-nvram");

    object_property_add_child(OBJECT(s), "emmc", OBJECT(host));
    qdev_prop_set_uint8(host, "sd-spec-version", 3);
    qdev_prop_set_bit(host, "dma-v4", true);
    qdev_prop_set_bit(host, "auto-clock", true);
    qdev_prop_set_uint32(host, "dma-rate", 100000000);
    qdev_prop_set_uint32(host, "dma-latency-us", 40);
    qdev_prop_set_uint64(host, "capareg", 0x057c34b4);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(host), &error_fatal);
    memory_region_add_subregion(&s->apb, 0x00100200,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(host), 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(host), 0,
                       qdev_get_gpio_in(DEVICE(&s->cpu), 21));
    if (!dinfo) {
        error_report("xring-t1: missing eMMC image on sd.0");
        exit(1);
    }
    card = qdev_new(TYPE_EMMC);
    qdev_prop_set_uint64(card, "rpmb-partition-size", 4 * MiB);
    qdev_prop_set_drive_err(card, "rpmb-state", nv, &error_fatal);
    qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(dinfo),
                            &error_fatal);
    qdev_realize_and_unref(card, qdev_get_child_bus(host, "sd-bus"),
                           &error_fatal);
}

static void xr_gpu_init(XRingState *s)
{
    DeviceState *gpu = qdev_new(TYPE_VSI_VGLITE);

    object_property_add_child(OBJECT(s), "gpu", OBJECT(gpu));
    qdev_prop_set_uint32(gpu, "chip-cid", 0x41e);
    object_property_set_link(OBJECT(gpu), "downstream",
                             OBJECT(get_system_memory()), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpu), &error_fatal);
    memory_region_add_subregion(&s->apb, 0x00310000,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(gpu), 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(gpu), 0,
                       qdev_get_gpio_in(DEVICE(&s->cpu), 43));
}

static void xr_init(MachineState *ms)
{
    XRingState *s = XRING_MACHINE(ms);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *cpu;
    Clock *clk;
    g_autofree char *dir = NULL;
    g_autofree char *map_path = NULL;
    XRingImage mmap, ap, tee;
    uint8_t map[4096];
    ssize_t len;
    static const uint32_t normal_boot;

    for (int i = 0; i < ARRAY_SIZE(boards); i++) {
        if (!g_strcmp0(s->profile, boards[i].name)) {
            s->board = &boards[i];
        }
    }
    if (!s->board || !ms->kernel_filename || !ms->firmware) {
        error_report("xring-t1: use profile=o65m or o62m, "
                     "-kernel vela_ap.bin and -bios vela_tee.bin");
        exit(1);
    }
    dir = g_path_get_dirname(ms->kernel_filename);
    map_path = g_build_filename(dir, "vela_mmap.bin", NULL);
    len = load_image_size(map_path, map, sizeof(map));
    if (len <= 0 || len > 0xfc0 || len % 32) {
        error_report("xring: cannot read memory map %s", map_path);
        exit(1);
    }
    mmap = xr_mapping(map, len, "mmap");
    ap = xr_mapping(map, len, "ap");
    tee = xr_mapping(map, len, "tee");
    if (mmap.addr != XR_DDR || mmap.size != sizeof(map) ||
        mmap.addr + mmap.size > ap.addr || ap.addr + ap.size > tee.addr) {
        error_report("xring: invalid mmap, AP or TEE placement");
        exit(1);
    }

    /* 64 MiB main DDR and 16 MiB for shared memory and CP data. */
    xr_bank(s, &s->ddr, "xring.ddr", XR_DDR, 80 * MiB);
    xr_bank(s, &s->aon, "xring.aon", 0x22000000, 0x140000);
    xr_bank(s, &s->graphics, "xring.graphics", 0x20000000, 0x2a0000);
    xr_bank(s, &s->dsp, "xring.dsp", 0x21000000, 64 * KiB);
    rom_add_blob_fixed("vela_mmap", map, len, XR_DDR);
    rom_add_blob_fixed("boot_mode", &normal_boot, sizeof(normal_boot),
                       XR_DDR + 0xfc0);
    s->ap = xr_image(ap, ms->kernel_filename, 0);
    s->tee = xr_image(tee, ms->firmware, XR_ALIAS);
    s->tee_size = tee.size;

    clk = clock_new(OBJECT(s), "sysclk");
    clock_set_hz(clk, XR_SYSCLK);
    object_initialize_child(OBJECT(s), "armv7m", &s->cpu, TYPE_ARMV7M);
    cpu = DEVICE(&s->cpu);
    qdev_prop_set_uint32(cpu, "num-irq", 160);
    qdev_prop_set_uint8(cpu, "num-prio-bits", 4);
    qdev_prop_set_string(cpu, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m55"));
    qdev_prop_set_uint32(cpu, "init-svtor", s->tee);
    qdev_prop_set_uint32(cpu, "init-nsvtor", s->ap);
    qdev_connect_clock_in(cpu, "cpuclk", clk);
    qdev_connect_clock_in(cpu, "refclk", clk);
    object_property_set_link(OBJECT(cpu), "memory", OBJECT(sysmem),
                             &error_abort);
    object_property_set_link(OBJECT(cpu), "idau", OBJECT(s), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(cpu), &error_fatal);
    xring_peripherals_init(s);
    xring_merak_init(s);
    xring_uart_init(s);
    xring_radio_init(s);
    xring_gpio_init(s);
    xring_crown_init(s);
    xring_pmic_init(s);
    xring_pvt_init(s);
    xring_panel_init(s);
    xring_i2c_init(s);
    xr_emmc_init(s);
    xr_gpu_init(s);
    xring_sensor_init(s);
    xring_timer_init(s);
}

static void xr_instance_init(Object *obj)
{
    XRING_MACHINE(obj)->sensor.enabled = true;
}

static bool xr_get_sensor(Object *obj, Error **errp)
{
    return XRING_MACHINE(obj)->sensor.enabled;
}

static void xr_set_sensor(Object *obj, bool value, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);

    if (s->cpu.cpu) {
        error_setg(errp, "cannot change xring sensor after machine init");
        return;
    }
    s->sensor.enabled = value;
}

static char *xr_get_profile(Object *obj, Error **errp)
{
    return g_strdup(XRING_MACHINE(obj)->profile);
}

static void xr_set_profile(Object *obj, const char *value, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);
    if (s->cpu.cpu) {
        error_setg(errp, "cannot change xring profile after machine init");
        return;
    }
    g_free(s->profile);
    s->profile = g_strdup(value);
}

/* Host input, before the chip's sample clock, scaling and filtering. */
void xring_axes(QDict *d, const char *name, const int32_t axes[3])
{
    QList *vector = qlist_new();

    for (unsigned i = 0; i < 3; i++) {
        qlist_append_int(vector, axes ? axes[i] : 0);
    }
    qdict_put(d, name, vector);
}

/*
 * Read-only snapshots of observed bus activity. A spinning guest may
 * still have a responsive QMP monitor and a nonzero UART byte count.
 */
static void xr_status(Object *obj, Visitor *v, const char *name,
                      void *opaque, Error **errp)
{
    XRingState *s = XRING_MACHINE(obj);
    QDict *d = qdict_new();
    QObject *out = QOBJECT(d);

    qdict_put_int(d, "virtual_ms", qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL));
    qdict_put_int(d, "mmio_reads", s->reads);
    qdict_put_int(d, "mmio_writes", s->writes);
    qdict_put_int(d, "last_mmio_pc", s->last_pc);
    qdict_put_int(d, "last_mmio_address", s->last_reg);
    qdict_put_int(d, "same_address_reads", s->repeats);
    qdict_put_int(d, "uart_bytes", s->tx);
    qdict_put_int(d, "sensor_vtor", s->sensor.cpu.cpu ?
                  s->sensor.cpu.cpu->init_svtor : 0);
    qdict_put_int(d, "sensor_ticks", s->sensor.tick.irqs);
    qdict_put_int(d, "sensor_notifications", s->mailbox[3].received);
    qdict_put_int(d, "sensor_irq_acks", s->mailbox[3].cleared);
    xring_axes(d, "acceleration_mg", s->sensor.imu.gravity);
    xring_axes(d, "angular_rate_mdps", s->sensor.imu.omega);
    qdict_put_int(d, "imu_reads", s->sensor.imu.reads);
    qdict_put_int(d, "imu_writes", s->sensor.imu.writes);
    qdict_put_int(d, "imu_samples", s->sensor.imu.samples);
    qdict_put_int(d, "gyro_samples", s->sensor.imu.gyro_samples);
    qdict_put_int(d, "gyro_data_reads", s->sensor.imu.gyro_data_reads);
    qdict_put_int(d, "imu_fifo_bytes", s->sensor.imu.drained);
    qdict_put_int(d, "imu_config_frames", s->sensor.imu.config_frames);
    qdict_put_int(d, "imu_fifo_dropped", s->sensor.imu.dropped);
    qdict_put_int(d, "imu_range_reads", s->sensor.imu.range_reads);
    xring_mag_status(s, d);
    xring_baro_status(s, d);
    xring_gnss_status(s, d);
    xring_haptic_status(s, d);
    xring_light_status(s, d);
    xring_charger_status(s, d);
    xring_gauge_status(s, d);
    xring_pvt_status(s, d);
    qdict_put_int(d, "crown_reads", s->crown.reads);
    qdict_put_int(d, "crown_events", s->crown.events);
    qdict_put_int(d, "crown_samples", s->crown.samples);
    qdict_put_int(d, "adsp_messages", s->adsp_messages);
    qdict_put_int(d, "mixer_requests", s->mixer_requests);
    qdict_put_int(d, "adsp_errors", s->adsp_errors);
    qdict_put_int(d, "hci_commands", s->commands);
    qdict_put_int(d, "hci_last_page_ms", s->last_page_ms);
    qdict_put_int(d, "hci_page_interval_ms", s->page_interval_ms);
    qdict_put_int(d, "hci_events", s->events);
    qdict_put_int(d, "acl_tx", s->acl_tx);
    qdict_put_int(d, "acl_rx", s->acl_rx);
    qdict_put_int(d, "touch_version", s->touch_version);
    qdict_put_int(d, "nfc_version", s->nfc_version);
    qdict_put_int(d, "nfc_ready_edges", s->nfc_ready_edges);
    qdict_put_bool(d, "nfc_ready", s->nfc_ready);
    qdict_put_int(d, "key_edges", s->key_edges);
    qdict_put_int(d, "adc_samples", s->adc_samples);
    qdict_put_int(d, "adc_id0", s->board->adc_straps[0]);
    qdict_put_int(d, "adc_id1", s->board->adc_straps[1]);
    qdict_put_int(d, "hash_finals", s->te_hash);
    qdict_put_int(d, "te_errors", s->te_failed);
    qdict_put_int(d, "trng_fills", s->trng_fills);
    qdict_put_int(d, "tee_ticks", s->secure_tick.irqs);
    qdict_put_int(d, "ap_ticks", s->tick.irqs);
    qdict_put_int(d, "tee_irq_acks", s->mailbox[0].cleared);
    qdict_put_int(d, "ap_irq_acks", s->mailbox[1].cleared);
    qdict_put_int(d, "frames", s->frames);
    qdict_put_int(d, "frame_submits", s->panel.submitted);
    qdict_put_int(d, "frame_errors", s->panel.rejected);
    qdict_put_int(d, "frame_address", s->panel.dpu[0x28 / 4]);
    qdict_put_int(d, "frame_stride", s->panel.dpu[0x2c / 4] & 0xffff);
    qdict_put_int(d, "dsi_packets", s->panel.packets);
    qdict_put_int(d, "panel_brightness", s->panel.brightness);
    qdict_put_int(d, "panel_hbm_mode", s->panel.hbm_mode);
    qdict_put_int(d, "panel_hbm_level", s->panel.hbm_level);
    qdict_put_int(d, "last_frame_ms", s->last_frame_ms);
    qdict_put_bool(d, "panel_power", s->panel.power);
    qdict_put_bool(d, "panel_idle", s->panel.idle);
    qdict_put_bool(d, "panel_reset_n", s->panel.reset_n);
    qdict_put_bool(d, "panel_valid_frame", s->panel.valid_frame);
    qdict_put_bool(d, "panel_visible", s->visible);
    visit_type_any(v, name, &out, errp);
    qobject_unref(out);
}

static void xr_finalize(Object *obj)
{
    XRingState *s = XRING_MACHINE(obj);
    if (s->tick.line) {
        qemu_free_irq(s->crown_clk);
        qemu_free_irq(s->touch_irq);
        qemu_free_irq(s->nfc_irq);
        for (unsigned i = 0; i < s->board->num_keys; i++) {
            qemu_free_irq(s->key_irq[i]);
        }
        xring_merak_cleanup(s);
        xring_uart_cleanup(s);
        xring_radio_cleanup(s);
        timer_deinit(&s->tick.clock);
        timer_deinit(&s->secure_tick.clock);
        if (s->sensor.enabled) {
            timer_deinit(&s->sensor.tick.clock);
            timer_deinit(&s->sensor.sample);
            xring_gnss_cleanup(s);
        }
        timer_deinit(&s->te_clock);
        timer_deinit(&s->frame_clock);
        timer_deinit(&s->adc_clock);
        g_free(s->gram);
    }
    g_clear_pointer(&s->registers, g_hash_table_unref);
    g_free(s->profile);
}

static void xr_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    IDAU_INTERFACE_CLASS(oc)->check = xr_attribution;
    mc->desc = "Xiaomi XRING T1 wearable (experimental)";
    mc->init = xr_init;
    mc->reset = xr_reset;
    object_class_property_add_bool(oc, "sensor", xr_get_sensor, xr_set_sensor);
    object_class_property_add_str(oc, "profile", xr_get_profile,
                                  xr_set_profile);
    object_class_property_add(oc, "xring-status", "any", xr_status,
                              NULL, NULL, NULL);
}

static const TypeInfo xr_types[] = {
    {
        .name = TYPE_XRING_MACHINE,
        .parent = TYPE_MACHINE,
        .instance_size = sizeof(XRingState),
        .class_init = xr_class_init,
        .instance_init = xr_instance_init,
        .instance_finalize = xr_finalize,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_TARGET_ARM_MACHINE },
            { TYPE_IDAU_INTERFACE },
            { }
        },
    },
};

DEFINE_TYPES(xr_types)
