/* Shared M55 system registers, DWT and protection controllers. */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "hw/arm/armv7m.h"
#include "target/arm/cpu.h"
#include "target/arm/tcg/idau.h"
#include "hw/misc/bes_stub.h"
#include "hw/sd/sdhci.h"
#include "hw/sd/sd.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "hw/core/irq.h"
#include "hw/arm/bes_m55.h"
#include "hw/misc/bes_ispi.h"
#include "hw/misc/best1700_dsi.h"
#include "hw/core/split-irq.h"
#include "monitor/qdev.h"
#include "hw/misc/vsi_vglite.h"

#define BEST1700_S_ALIAS 0x04000000
#define BEST1700_SYSCLK_FRQ 208000000ULL

/*
 * IDAU：地址位 26 为安全别名（0x04xxxxxx ITCM、0x24xxxxxx SRAM、
 * 0x44xxxxxx 外设……，见各宏注释），IDAU 报安全；其余报非安全，由
 * SAU 决定。q63 TEE 的 SAU 只把 0x0–0x0FFFFFFF、0x101C0000–0x17FFFFFF、
 * 0x18200000–0xFFFFFFFF 等划为 NS（实测 SAU_RBAR/RLAR 写值），自身
 * 却在 0x041xxxxx 执行 ITCM 代码，靠 IDAU 的"更安全者优先"留在安全态；
 * 缺 IDAU 则取指即 SecureFault INVTRAN（实测）。PPB 豁免。
 */

static void best1700_idau_check(IDAUInterface *ii, uint32_t address,
                                int *iregion, bool *exempt, bool *ns,
                                bool *nsc)
{
    *iregion = address >> 26;
    *exempt = (address & 0xeff00000) == 0xe0000000;
    *ns = address >= 0x60000000 || !(address & BEST1700_S_ALIAS);
    *nsc = false;
}

/* On BEST1600 the NC windows (e.g. AP at 0x2c300010) use bit 26
 * to select the memory path. The SAU controls their attribution.
 * TCM and peripheral secure aliases still decode bit 26 as secure. */

static void best1600_idau_check(IDAUInterface *ii, uint32_t address,
                                int *iregion, bool *exempt, bool *ns,
                                bool *nsc)
{
    best1700_idau_check(ii, address, iregion, exempt, ns, nsc);
    if (address >= 0x28000000 && address < 0x40000000) {
        *ns = true;
    }
}

static void best1600_idau_class_init(ObjectClass *oc, const void *data)
{
    IDAU_INTERFACE_CLASS(oc)->check = best1600_idau_check;
}

static void best1700_idau_class_init(ObjectClass *oc, const void *data)
{
    IDAU_INTERFACE_CLASS(oc)->check = best1700_idau_check;
}

static const TypeInfo best1700_idau_info = {
    .name = TYPE_BEST1700_IDAU,
    .parent = TYPE_OBJECT,
    .class_init = best1700_idau_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_IDAU_INTERFACE },
        { }
    },
};

/*
 * Cortex-M55 实现定义寄存器 0xE001E000–0xE001EFFF（MSCR/PFCR/ITCMCR/
 * DTCMCR，ITGU/DTGU），QEMU 的 M55 未建模（读写落到 PPB 默认区）。
 * q63 TEE 的 tz_TGU_setup 读 ITGU_CFG/DTGU_CFG（+0x504/+0x604）：
 * 块大小 = 1 << (BLKSZ[3:0] + 5)，块数 = 1 << NUMBLKS[11:8]，要求
 * ITCM 0x130000–0x1A0000、DTCM 0x160000 起的块号不越界，否则断言
 * （"bit_offset <= block_num"，实测）。按 ITCM 2MB / DTCM 4MB、32KB
 * 块报：ITGU 64 块、DTGU 128 块，PRESENT（bit31）。其余为普通存储
 * （TGU 的安全划分 QEMU 不执行）。
 */
#define BEST1700_M55_IMPDEF_BASE 0xE001E000
#define M55_ITGU_CFG             0x504
#define M55_DTGU_CFG             0x604
#define M55_TGU_CFG(numblks)     (0x80000000u | ((numblks) << 8) | 10)



/*
 * MPC（ARM SIE-200 存储保护控制器）寄存器：q63 TEE 的 mpc_arm_config
 * 读 BLK_CFG（+0x14，块大小 = 1 << (BLK_CFG + 5)）与 BLK_MAX（+0x10，
 * LUT 字数 - 1），要求所配区间的末块号 <= (BLK_MAX + 1) * 32，再经
 * CTRL（+0x00，bit8 = BLK_IDX 自增）/ BLK_IDX（+0x18）/ BLK_LUT（+0x1C）
 * 写入安全属性。实例地址取自 TEE 的 MPC 表（安全别名 0x4404xxxx–
 * 0x4406xxxx，每个 SYS RAM 1MB 块一个，另有 TCM/flash 等），实测。
 * 只存寄存器、不做访问过滤（QEMU 不执行这层安全划分）。报 32KB 块、
 * 128 个 LUT 字（每个 MPC 可覆盖 128MB），任何区间都放得下。
 */
#define MPC_CTRL                 0x00
#define MPC_BLK_MAX              0x10
#define MPC_BLK_CFG              0x14
#define MPC_BLK_IDX              0x18
#define MPC_BLK_LUT              0x1C
#define MPC_CTRL_AUTOINC         (1u << 8)
#define MPC_LUT_WORDS            128

typedef struct Best1700Mpc {
    MemoryRegion mr;
    uint32_t ctrl;
    uint32_t idx;
    uint32_t lut[MPC_LUT_WORDS];
} Best1700Mpc;

static uint64_t best1700_mpc_read(void *opaque, hwaddr offset, unsigned size)
{
    Best1700Mpc *m = opaque;
    uint32_t v = 0;

    switch (offset) {
    case MPC_CTRL:
        v = m->ctrl;
        break;
    case MPC_BLK_MAX:
        v = MPC_LUT_WORDS - 1;
        break;
    case MPC_BLK_CFG:
        v = 10;                         /* 32KB */
        break;
    case MPC_BLK_IDX:
        v = m->idx;
        break;
    case MPC_BLK_LUT:
        v = m->lut[m->idx % MPC_LUT_WORDS];
        if (m->ctrl & MPC_CTRL_AUTOINC) {
            m->idx++;
        }
        break;
    }
    return v;
}

static void best1700_mpc_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    Best1700Mpc *m = opaque;

    switch (offset) {
    case MPC_CTRL:
        m->ctrl = value;
        break;
    case MPC_BLK_IDX:
        m->idx = value;
        break;
    case MPC_BLK_LUT:
        m->lut[m->idx % MPC_LUT_WORDS] = value;
        if (m->ctrl & MPC_CTRL_AUTOINC) {
            m->idx++;
        }
        break;
    }
}

static const MemoryRegionOps best1700_mpc_ops = {
    .read = best1700_mpc_read,
    .write = best1700_mpc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};



static uint64_t best1700_m55_impdef_read(void *opaque, hwaddr offset,
                                         unsigned size)
{
    switch (offset) {
    case M55_ITGU_CFG:
        return M55_TGU_CFG(6);
    case M55_DTGU_CFG:
        return M55_TGU_CFG(7);
    default:
        return ((uint32_t *)opaque)[offset / 4];
    }
}

static void best1700_m55_impdef_write(void *opaque, hwaddr offset,
                                      uint64_t value, unsigned size)
{
    ((uint32_t *)opaque)[offset / 4] = value;
}

static const MemoryRegionOps best1700_m55_impdef_ops = {
    .read = best1700_m55_impdef_read,
    .write = best1700_m55_impdef_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/*
 * DWT 周期计数器（0xE0001000，CTRL +0x0 / CYCCNT +0x4）：QEMU 的 M 核
 * 未建模 DWT（读落到 PPB 默认区为 0）。M55C1 的 vela_cp.bin 启动即以
 * CYCCNT 做忙等延时，读 0 则永远等不到（实测 PC 0x100bf4 轮询
 * 0xE0001004）。按 CPU 时钟由虚拟时间推出计数，写 CYCCNT 改基准；
 * CTRL 为普通存储（NOCYCCNT 位 25 读 0，即有周期计数器）。
 */
typedef struct Best1700Dwt {
    MemoryRegion mr;
    uint32_t ctrl;
    uint32_t base;              /* CYCCNT = cycles(now) + base */
} Best1700Dwt;

static uint32_t best1700_dwt_cycles(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                    BEST1700_SYSCLK_FRQ, NANOSECONDS_PER_SECOND);
}

static uint64_t best1700_dwt_read(void *opaque, hwaddr offset, unsigned size)
{
    Best1700Dwt *d = opaque;

    switch (offset) {
    case 0x0:
        return d->ctrl;
    case 0x4:
        return best1700_dwt_cycles() + d->base;
    default:
        return 0;
    }
}

static void best1700_dwt_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    Best1700Dwt *d = opaque;

    switch (offset) {
    case 0x0:
        d->ctrl = value;
        break;
    case 0x4:
        d->base = value - best1700_dwt_cycles();
        break;
    }
}

static const MemoryRegionOps best1700_dwt_ops = {
    .read = best1700_dwt_read,
    .write = best1700_dwt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void best1700_dwt_init(ARMv7MState *armv7m, Best1700Dwt *d)
{
    memory_region_init_io(&d->mr, NULL, &best1700_dwt_ops, d,
                          "best1700.dwt", 0x1000);
    memory_region_add_subregion(&armv7m->container, 0xE0001000, &d->mr);
}


static const TypeInfo best1600_idau_info = {
    .name = TYPE_BEST1600_IDAU,
    .parent = TYPE_BEST1700_IDAU,
    .class_init = best1600_idau_class_init,
};

static void bes_m55_register(void)
{
    type_register_static(&best1700_idau_info);
    type_register_static(&best1600_idau_info);
}
type_init(bes_m55_register)

void bes_m55_add_mpc(MemoryRegion *parent, hwaddr offset)
{
    Best1700Mpc *mpc = g_new0(Best1700Mpc, 1);

    memory_region_init_io(&mpc->mr, NULL, &best1700_mpc_ops,
                          mpc, "bes.mpc", 0x1000);
    memory_region_add_subregion(parent, offset, &mpc->mr);
}

DeviceState *bes_m55_create(MachineState *machine, MemoryRegion *sysmem,
                            Clock *sysclk, Clock *refclk, int num_irq,
                            const char *idau_type)
{
    DeviceState *armv7m;

    /* ---- CPU + NVIC + SysTick ---- */
    armv7m = qdev_new(TYPE_ARMV7M);
    object_property_add_child(OBJECT(machine), "armv7m", OBJECT(armv7m));
    qdev_prop_set_uint32(armv7m, "num-irq", num_irq);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 3);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m55"));
    qdev_connect_clock_in(armv7m, "cpuclk", sysclk);
    qdev_connect_clock_in(armv7m, "refclk", refclk);
    object_property_set_link(OBJECT(armv7m), "memory",
                             OBJECT(sysmem), &error_fatal);
    object_property_set_link(OBJECT(armv7m), "idau",
        object_new_with_props(idau_type, OBJECT(machine), "idau",
                              &error_fatal, NULL), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(armv7m), &error_fatal);
    bes_m55_system_regs(armv7m);
    return armv7m;
}

/*
 * The M55 executes Thumb (at most four bytes). PMSAv8-M MPU and SAU
 * boundaries are 32-byte aligned; both BES IDAUs use coarser regions.
 * At the last halfword keep the general slow fetch for a possible
 * straddling instruction. The MMU still checks each instruction entry.
 */
static bool bes_m55_insn_in_granule(vaddr pc)
{
    return !(pc & 1) && (pc & 31) <= 28;
}

void bes_m55_system_regs(DeviceState *dev)
{
    MemoryRegion *impdef = g_new0(MemoryRegion, 1);
    Best1700Dwt *dwt = g_new0(Best1700Dwt, 1);

    memory_region_init_io(impdef, NULL, &best1700_m55_impdef_ops,
                          g_malloc0(0x1000), "bes.m55-impdef", 0x1000);
    memory_region_add_subregion(&ARMV7M(dev)->container,
                                BEST1700_M55_IMPDEF_BASE, impdef);
    best1700_dwt_init(ARMV7M(dev), dwt);
    CPU(ARMV7M(dev)->cpu)->tcg_insn_in_granule = bes_m55_insn_in_granule;
}

void bes_m55_gpadc(const BesBoard *board, DeviceState *ispi)
{
    for (unsigned i = 0; i < ARRAY_SIZE(board->gpadc_mv); i++) {
        if (board->gpadc_mv[i]) {
            g_autofree char *prop = g_strdup_printf("gpadc-ch%u-mv", i);

            qdev_prop_set_uint32(ispi, prop, board->gpadc_mv[i]);
        }
    }
}

void bes_m55_keys(const BesBoard *board, DeviceState *gpio, DeviceState *ispi,
                  int pmu_first, int power_pin)
{
    DeviceState *keys = bes_board_create_keys(board);
    int n;

    for (n = 0; keys && n < BES_BOARD_MAX_KEYS && board->keys[n].name; n++) {
        int pin = board->keys[n].gpio;
        qemu_irq dst;

        if (pin == power_pin) {
            dst = qdev_get_gpio_in_named(ispi, "pwr-key", 0);
        } else if (pin >= pmu_first) {
            dst = qdev_get_gpio_in_named(ispi, "pmu-gpio", pin - pmu_first);
        } else {
            dst = qdev_get_gpio_in(gpio, pin);
        }
        qdev_connect_gpio_out_named(keys, "key", n, dst);
    }
}

void bes_m55_emmc(MemoryRegion *bus, hwaddr base, qemu_irq irq,
                  uint32_t serial, uint32_t dma_rate)
{
    DeviceState *sdhci = qdev_new(TYPE_SYSBUS_SDHCI);
    DeviceState *vendor = qdev_new(TYPE_BES_STUB);
    DriveInfo *dinfo = drive_get(IF_SD, 0, 0);

    qdev_prop_set_uint8(sdhci, "sd-spec-version", 3);
    qdev_prop_set_uint32(sdhci, "dma-rate", dma_rate);
    /* QEMU 默认能力 + 8 位总线（eMMC） */
    qdev_prop_set_uint64(sdhci, "capareg", 0x057834b4 | (1 << 18));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sdhci), &error_fatal);
    memory_region_add_subregion_overlap(bus,
        base,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(sdhci), 0), 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(sdhci), 0,
                       irq);

    qdev_prop_set_string(vendor, "tag", "emmc.vendor");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(vendor), &error_fatal);
    memory_region_add_subregion_overlap(bus,
        base,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(vendor), 0), 0);

    if (dinfo) {
        DeviceState *card = qdev_new(TYPE_EMMC);

        /* q63 的 BES mmc 核心取 CID 序列号低 16 位作 RCA，NuttX
         * mmcsd 重新枚举时固定用 RCA 1，之后 BES 层仍以旧 RCA 发
         * CMD13（实测）；序列号低 16 位取 1 使两者一致。 */
        qdev_prop_set_uint32(card, "serial", serial);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(dinfo),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(sdhci, "sd-bus"),
                               &error_fatal);
    } else {
        warn_report("BES eMMC: no -drive if=sd,index=0,file=...");
    }
}

static void map_peripheral(DeviceState *dev, MemoryRegion *bus, hwaddr base,
                           qemu_irq irq)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    sysbus_realize_and_unref(sbd, &error_fatal);
    memory_region_add_subregion(bus, base, sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, irq);
}

void bes_m55_display(MachineState *ms, const BesBoard *board, DeviceState *lcdc,
                     MemoryRegion *bus, hwaddr lcdc_base, hwaddr dsi_base,
                     qemu_irq lcdc_irq, qemu_irq dsi_irq, qemu_irq te_gpio)
{
    DeviceState *dsi = qdev_new(TYPE_BEST1700_DSI);
    qemu_irq te;

    qdev_set_id(lcdc, g_strdup_printf("%s-lcdc", board->chip), &error_fatal);
    object_property_add_const_link(OBJECT(ms), "lcdc", OBJECT(lcdc));
    qdev_set_id(dsi, g_strdup_printf("%s-dsi", board->chip), &error_fatal);
    qdev_prop_set_uint32(lcdc, "panel-width", board->panel_width);
    qdev_prop_set_uint32(lcdc, "panel-height", board->panel_height);
    qdev_prop_set_uint32(lcdc, "panel-x-offset", board->panel_x_offset);
    qdev_prop_set_uint32(lcdc, "panel-y-offset", board->panel_y_offset);
    map_peripheral(lcdc, bus, lcdc_base, lcdc_irq);

    object_property_set_link(OBJECT(dsi), "panel", OBJECT(lcdc), &error_fatal);
    qdev_prop_set_uint32(dsi, "panel-id", board->dsi_panel_id);
    qdev_prop_set_bit(dsi, "icna", board->icna);
    map_peripheral(dsi, bus, dsi_base, dsi_irq);
    te = qdev_get_gpio_in_named(dsi, "te", 0);
    if (te_gpio) {
        DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);

        qdev_prop_set_uint32(split, "num-lines", 2);
        qdev_realize_and_unref(split, NULL, &error_fatal);
        qdev_connect_gpio_out(split, 0, te_gpio);
        qdev_connect_gpio_out(split, 1, te);
        te = qdev_get_gpio_in(split, 0);
    }
    qdev_connect_gpio_out_named(lcdc, "te", 0, te);
}

void bes_m55_gpu(MemoryRegion *bus, hwaddr base, MemoryRegion *sysmem,
                 qemu_irq irq, uint32_t revision, uint32_t cid)
{
    DeviceState *gpu = qdev_new(TYPE_VSI_VGLITE);

    qdev_prop_set_uint32(gpu, "chip-rev", revision);
    qdev_prop_set_uint32(gpu, "chip-cid", cid);
    object_property_set_link(OBJECT(gpu), "downstream", OBJECT(sysmem),
                             &error_fatal);
    map_peripheral(gpu, bus, base, irq);
}
