/*
 * BEST1503 (BES2700iMP) SoC —— Vela/NuttX AP 固件模拟（小米手环 10 Pro 等）
 *
 * 设计约束（DESIGN.md）：
 *   - 所有固件布局来自 bes_image 解析，本文件不写死固件地址
 *   - 外设基地址集中在下方地址表（出处：SDK plat_addr_map_best1503.h）
 *   - 未实现外设一律 unimp 占位打日志，严禁猜值
 *   - 只放芯片事实；板级外设（屏、触摸、NFC、NAND、按键）及其接线来自
 *     设备 profile（bes_board.c），machine 注册也在那里
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "hw/arm/armv7m.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/multiprocessing.h"
#include "hw/arm/boot.h"
#include "hw/arm/bes_board.h"
#include "hw/arm/machines-qom.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/pl022.h"
#include "hw/ssi/ssi.h"
#include "hw/misc/unimp.h"
#include "hw/misc/bes_image.h"
#include "hw/misc/bes_aoncmu.h"
#include "hw/core/irq.h"
#include "hw/core/split-irq.h"
#include "hw/misc/bes_flash.h"
#include "hw/misc/bes_psram.h"
#include "hw/misc/bes_cmu.h"
#include "hw/misc/bes_mailbox.h"
#include "hw/misc/bes_pmu.h"
#include "hw/misc/bes_i2c.h"
#include "hw/misc/bes_lcdc.h"
#include "hw/misc/best1700_dsi.h"
#include "hw/misc/bes_dma.h"
#include "hw/misc/bes_codec.h"
#include "hw/misc/bes_i2s.h"
#include "hw/misc/bes_btdump.h"
#include "hw/misc/bes_gpio.h"
#include "hw/misc/bes_psc.h"
#include "hw/misc/vsi_vglite.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"

/*
 * 外设地址表（SDK: platform/hal/best1503/plat_addr_map_best1503.h:218-257）
 * UART/TIMER 型号依据：
 *   UART  = ARM PL011（SDK platform/hal/reg_uart.h:22-54 标准布局）
 *   TIMER = ARM SP804（SDK platform/hal/reg_timer.h:24-40 标准布局）
 * 中断号依据：SDK platform/cmsis/inc/best1503.h IRQn 表
 *   UART0/1/2 = 17/18/26 (:81/:82/:91)
 *   MCU_TIMER00/01 = 12/13 (:76/:77)，MCU_TIMER10/11 = 27/28 (:92/:93)
 */
#define BEST1503_MCU_TIMER0_BASE 0x40002000
#define BEST1503_MCU_TIMER1_BASE 0x40003000
#define BEST1503_UART0_BASE      0x4000B000
#define BEST1503_UART1_BASE      0x4000C000
#define BEST1503_UART2_BASE      0x4000D000
#define BEST1503_AON_CMU_BASE    0x40080000
/* flash 控制器：固件控制器表 0x2009D8F0（id0=0x40140000，id1=0x40500000；
 * 与 SDK plat_addr_map_best1503.h:265/:261 一致）。
 * flash0 = 代码 NOR；flash1 = SPI NAND（/dev/resource + /dev/nand_data，
 * 固件 bes_nand_initialize sub_C19FDF0 以控制器 id 1 调 nandflash_init）。 */
#define BEST1503_FLASH_CTRL_BASE  0x40140000
#define BEST1503_FLASH1_CTRL_BASE 0x40500000
/* flash1 NC 窗口：NAND 驱动经 0x30000000 + column 直读页缓存（坏块标记
 * sub_C2215FC、非对齐尾部 sub_C221680 里的立即数 0x30000000）。 */
#define BEST1503_FLASH1_NC_BASE   0x30000000
/* 通用 DMA ×2：固件 hal_dma 基址表 0x2CCDA91C、NVIC 号表 0x2CCDA918
 * （hal_dma_open sub_C22E8D0 装向量）。flash1 的 DMA 请求 = 外设号 28
 * → DMA1 请求线 6（外设表 0x2CCDA924 下标 6，数据口 0x40500008）。 */
#define BEST1503_DMA0_BASE        0x40120000
#define BEST1503_DMA1_BASE        0x40130000
#define BEST1503_CODEC_BASE       0x40300000
#define BEST1503_DMA0_IRQ         3
#define BEST1503_DMA1_IRQ         4
#define BEST1503_CODEC_RX_DMA_REQ 0
#define BEST1503_CODEC_TX_DMA_REQ 1
#define BEST1502_I2S0_BASE        0x4000f000
#define BEST1502_I2S0_TX_DMA_REQ  5
#define BEST1503_FLASH1_DMA_REQ   6
/* best1502p：DMA1 外设表（p65 0x3C2E1EF8）0b 1c 0d ...，外设 28 在下标 1，
 * 数据口表同下标为 0x40500008 */
#define BEST1502P_FLASH1_DMA_REQ  1
/* BT 子系统（BT 核本体不模拟，bes.btss 扮演邮箱对端 + 空闲 HCI 控制器）：
 *   BT_CMU 0xD0330000（SDK；固件 RX 完成写 +0x54，sub_C2315BC）
 *   邮箱指针表 0xC0004000（固件 hal_intersys 表 0x2CCDACC0/0x2CCDACC8）
 *   BT 交换内存 0xD0210000/64KB（SDK BT_EXCH_MEM；AP 实测不写） */
/* GPIO v2 ×3 bank（固件 bank 表 0x2CCDAB08）+ PSC GPIO 中断块
 * （hal_psc_gpio_irq_enable/get_status：PSC 0x40085080..0x40085094），
 * 共用 GPIO_IRQn=44（hal_gpio_setup_irq sub_C22F580）。 */
#define BEST1503_GPIO0_BASE       0x40081000
#define BEST1503_GPIO1_BASE       0x40089000
#define BEST1503_GPIO2_BASE       0x4008A000
#define BEST1503_PSC_GPIO_IRQ     0x40085080
/* PSC（电源时序控制器；固件 hal_psc_* sub_C0C1970 等以此为基址）：
 * MCU 掉电/唤醒见 bes_psc.c；+0x80 起的 GPIO 中断块由 bes_gpio 覆盖映射 */
#define BEST1503_PSC_BASE         0x40085000
#define BEST1503_GPIO_IRQ         44
/* LCDC：NVIC 67（sub_C231DE4）。面板尺寸、TE 脚是板级（profile）。 */
#define BEST1503_LCDC_BASE        0x40200000
#define BEST1503_LCDC_IRQ         67
/* 2D GPU（VeriSilicon VGLite，GCNanoUltraV 类）：寄存器 0x40220000
 * （固件 VGLite HAL 基址 0x200C8C30 初值），NVIC 70（ISR 0xC224C28 装在
 * 向量偏移 0x158）。芯片标识是驱动 vg_lite_options 要求的值
 * （sub_C0FDA48：0x265 / 0x2002 / 0x424 / eco 0）。 */
#define BEST1503_GPU_BASE         0x40220000
/* best1502p 传感器子系统的 NOR（plat_addr_map_best1502p.h SENS_FLASH_*；
 * vela_sensor.bin 的 boot info：FLASH_SIZE=0x400000）。AP 经第三个 flash
 * 控制器（hal_norflash id 2，基址表 0x201700B8[2]）读它的启动头再起传感器核
 * （sub_C968DFC），镜像在 0 偏移（ota.sh 整个 dd 到 /dev/sensor） */
#define BEST1502P_SENS_FLASH_CTRL_BASE 0x50160000
#define BEST1502P_SENS_FLASH_BASE      0x26000000
#define BEST1502P_SENS_FLASH_NC_BASE   0x22000000
#define BEST1502P_SENS_FLASHX_BASE     0x06000000
#define BEST1502P_SENS_FLASHX_NC_BASE  0x02000000
#define BEST1502P_SENS_FLASH_SIZE      0x400000

/* best1502p 电源键：hal_gpio 把引脚 82 (p65) 或 83 (q65) 当作 PMU 电源键，
 * 电平读 AON IOMUX +0x40 bit 31（sub_36A2F8，1 = 按下），按下/松开经
 * PMU 中断上报（bes_pmu.c）。PMU_IRQn = 42（best1502p.h / best1503.h） */
#define BEST1502P_PWRKEY_PIN       82
#define BEST1502P_PWRKEY_PIN_Q65   83
#define BEST1502P_PWRKEY_LEVEL_REG 0x40086040
#define BEST1503_PMU_IRQ           42
/* PMU 充电器插拔中断未合并进 PMU_IRQn 时走 CHARGER_IRQn = 74（best1503.h；
 * best1502p 没有这条线，只能合并） */
#define BEST1503_CHARGER_IRQ       74

static uint64_t best1502p_pwrkey_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    return (uint64_t)bes_pmu_pwrkey_pressed(BES_PMU(opaque)) << 31;
}

static void best1502p_pwrkey_write(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size)
{
}

static const MemoryRegionOps best1502p_pwrkey_ops = {
    .read = best1502p_pwrkey_read,
    .write = best1502p_pwrkey_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* best1502p MIPI DSI host: 0x40230000 (p65 dsi_read sub_C96D7E0),
 * DSI_IRQn = 11 (best1502p.h) */
#define BEST1502P_DSI_BASE        0x40230000
#define BEST1502P_DSI_IRQ         11
#define BEST1503_GPU_IRQ          70
/* PSRAM PHY：SDK plat_addr_map_best1503.h:284 候选值，经固件运行时行为
 * 证实（PHY 校准时序公式 0x60/0x64 在 48MHz 下逐位吻合，见 bes_psram.c） */
#define BEST1503_PSRAM_PHY_BASE  0x40168000
/* PSRAM MC（MGR 命令引擎）：固件逆向确认（sub_C0E5228 MR 写/
 * sub_C0E5308 读，寄存器语义与 SDK reg_psram_mc_v4.h 吻合） */
#define BEST1503_PSRAM_MC_BASE   0x40160000
/* MCU_CMU：SDK plat_addr_map_best1503.h（CMU_BASE）；reg 布局
 * reg_cmu_best1503.h:21-156 */
#define BEST1503_CMU_BASE        0x40000000
/* PSRAM（SiP 封装 PSRAMUHS）：cached 0x3C000000 / NC 0x38000000 —— 固件
 * sub_C0C0AC8 段复制目标（0x3C000000）与 sub_C0E5634 校准 pattern 地址
 * （0x38000000/0x38100000）证实；SDK 里的 0x1C000000/0x18000000 占位值
 * 都是错的。大小 32MB：固件 sub_C700128 堆检查引用堆顶标记
 * MEMORY[0x3DFC0000]（= 0x3C000000 + 0x1FC0000），SDK 的 8MB 占位值
 * 会让堆校验全部误判并引发日志洪峰。 */
#define BEST1503_PSRAM_BASE      0x3C000000
#define BEST1503_PSRAM_NC_BASE   0x38000000
#define BEST1503_PSRAM_SIZE      0x02000000
/* PSRAM 执行别名（同 flash 0x2C→0x0C、SRAM 0x20→0x00 的成对窗口）：
 * startup sub_C0C0AC8 把代码段复制到 0x3C000000（0x80500 字节），
 * 固件经 veneer 跳 0x1C000000+off 执行（如 sub_C588C30 → 0x1C058FAD）。
 * 缺失时取指落空滑行进 SRAM 向量表 → NOCP UsageFault → pmu_shutdown。 */
#define BEST1503_PSRAMX_BASE     0x1C000000
/* SiP PSRAMUHS 的 MR1 厂商 ID：APMemory = 0x0D。Band 11（q66 4.100.x）
 * 的 PSRAM 识别 sub_C0C7D10 以 MRR 读 MR1，[4:0]=0x0D 走 APMemory 路径
 * （与 p67 固件不识别、直接按 APMemory 初始化的路径一致），否则改按另一
 * 厂商复位重读 MR0，两者都不符即 ASSERT（hal_psram_polling:2266）。 */
#define BEST1503_PSRAM_VENDOR    0x0D

#define BEST1503_UART0_IRQ       17
#define BEST1503_UART1_IRQ       18
#define BEST1503_UART2_IRQ       26
/* I2C 主控（DesignWare APB-I2C 兼容；SDK plat_addr_map_best1503.h:223-242
 * 基址、cmsis/inc/best1503.h IRQn） */
#define BEST1503_I2C0_BASE       0x40005000
#define BEST1503_I2C1_BASE       0x40006000
#define BEST1503_I2C2_BASE       0x40060000
#define BEST1503_I2C3_BASE       0x40061000
#define BEST1503_I2C4_BASE       0x40062000
#define BEST1503_I2C5_BASE       0x40063000
/* 0x40064000：SDK 头标 I2S2_BASE，但固件按 I2C id=6 使用（DW 寄存器布局，
 * STATUS@+0x70 实证）；SDK 标错同 0x40168000=PSRAM 先例，以固件为准 */
#define BEST1503_I2C6_BASE       0x40064000
#define BEST1503_I2C0_IRQ        14
#define BEST1503_I2C1_IRQ        29
#define BEST1503_I2C2_IRQ        64
#define BEST1503_I2C3_IRQ        65
#define BEST1503_I2C4_IRQ        53
#define BEST1503_I2C5_IRQ        54
#define BEST1503_I2C6_IRQ        55
/* BES 硬件把 dual-timer 两子定时器分接两个 NVIC 中断（best1503.h IRQn）：
 *   MCU_TIMER00/01 = 12/13，MCU_TIMER10/11 = 27/28，AON_TIMER00/01 = 45/46。
 * hal_sys_timer 走 slow timer（MCU_TIMER0）子定时器 1（SDK hal_timer.c:53-54
 * SLOW_TIMER_SUB_ID_WITH_IRQ=1）→ MCU_TIMER01_IRQn=13。
 * 实测（本固件 v3.101.043 调试）：OS tick 在 AON_TIMER0 子定时器 2
 * （oneshot+INTEN），固件使能 AON_TIMER01_IRQn=46 等待唤醒；
 * sp804 设 split-irq=true 后 irq0=子定时器1 线、irq1=子定时器2 线。 */
#define BEST1503_MCU_TIMER00_IRQ 12
#define BEST1503_MCU_TIMER01_IRQ 13
#define BEST1503_MCU_TIMER10_IRQ 27
#define BEST1503_MCU_TIMER11_IRQ 28
#define BEST1503_AON_TIMER00_IRQ 45   /* AON_TIMER00_IRQn（best1503.h:110） */
#define BEST1503_AON_TIMER01_IRQ 46
#define BEST1503_AON_TIMER0_BASE 0x40084000

/* 外设窗口整体兜底（未建模区域侦察用） */
#define BEST1503_PERIPH_BASE     0x40000000
#define BEST1503_PERIPH_SIZE     0x10000000

/*
 * SRAM：plat_addr_map_best1503.h:44-63
 *   RAM0_BASE=0x20000000，RAM0..RAM3 连续，总量 0x160000（1.4MB，
 *   由 maskrom dump 大小 1441792 证实，见该文件 :53-60 注释）。
 * RAMX 执行别名：RAMX0_BASE=0x00200000（:45），大小同 SRAM。
 */
#define BEST1503_SRAM_BASE       0x20000000
#define BEST1503_SRAM_SIZE       0x160000
/* best1502p（REDMI Watch 6）：plat_addr_map_best1502p.h RAM0..RAM9 =
 * 0x20000000..0x20200000（2MB），RAMX0..9 同址减 0x1FE00000。AP 启动时
 * 自己把两段代码从 flash 拷到 RAM7/RAM8（0x20166200、0x20173E60），经
 * RAMX 0x366200.. 执行，flash 里的 veneer 即指向那里 */
#define BEST1502P_SRAM_SIZE      0x200000
#define BEST1503_RAMX_BASE       0x00200000

/*
 * 时钟：
 *   系统时钟最大档 208MHz（SDK hal_cmu.h:70-79 HAL_CMU_FREQ_T 枚举含 208M）
 *   MCU_TIMER0 = slow = 16KHz（SDK hal_cmu_best1503.c:599 注释 "16K"）
 *   MCU_TIMER1 = fast = 6MHz：32k 晶振校准（sub_C08B554）以固件常量
 *   0x20081240 = 24MHz 的 1/4 作为快时钟频率，模型须一致，否则 hz 恒为
 *   16384 * 6/6.5 ≈ 15124，校准以 ret=-3 失败，启动卡死在 system_mode 之后
 */
#define BEST1503_SYSCLK_FRQ      208000000ULL
#define BEST1503_SLOW_TIMER_FRQ  16000
#define BEST1503_FAST_TIMER_FRQ  6000000
/* AON_TIMER0：32.768K 晶振二分频 = 16384Hz。固件 NuttX 时基按此换算：
 * bes_freerun.c（sub_C19D454 起）µs = ticks * 1000000 >> 14，
 * bes_oneshot.c（sub_C19D25C）余量 / 16384000000。按 32768 计数时
 * 系统时间走 2 倍速（实测墙钟 30s、uptime 走 62s）。 */
#define BEST1503_AON_TIMER_FRQ   16384

/* best1503.h:215 __NVIC_PRIO_BITS=3；:145 USER_IRQn_QTY=78 → 取整 80 */
#define BEST1503_NUM_IRQ         96   /* best1502p 有 94 条 */
#define BEST1503_NUM_PRIO_BITS   3

/*
 * 关于 0x0 伪 boot 向量表的依据：
 * 真机上电从内置 mask ROM 启动（ROMX_BASE=0x00020000，plat_addr_map:33），
 * mask ROM 完成最小初始化后跳转固件入口 stub。我们没有 mask ROM 镜像，
 * 无法真实模拟 boot ROM；0x0 伪向量表（初始 MSP + 固件入口）是 rehosting
 * 中模拟 boot ROM 跳转效果的标准替代手段，不修改固件任何字节。
 */
static BesImage *g_img;
static MemoryRegion g_bootvec;
static ARMCPU *g_cpu;

/*
 * CPU 对象不随系统 reset 自动复位（hw/arm/boot.c:1186 注释），
 * 且 armv7m realize 阶段的初始 reset 发生在内存建好之前。
 * 注册回调保证系统 reset 时 CPU 重新取向量（此时 bootvec 已就位）。
 */
static void best1503_cpu_reset(void *opaque)
{
    /* A system reset boots from the boot ROM vectors at 0. The wake-up
     * vector the firmware leaves in AON_CMU MCU_VTOR is for PSC power-up
     * only; bes_aoncmu's own reset clears it too, but sysbus devices are
     * reset after this handler. */
    object_property_set_uint(OBJECT(opaque), "init-svtor", 0, &error_abort);
    cpu_reset(CPU(opaque));
}

static void best1503_bootvec_reset(void *opaque)
{
    /* 每次系统 reset 重填（在 CPU reset 之前执行），等效真机 boot ROM */
    uint32_t *vec = memory_region_get_ram_ptr(&g_bootvec);

    vec[0] = g_img->msp;
    vec[1] = g_img->entry | 1;  /* Thumb */
}

static bool best1502_sens_flash_init(MachineState *machine,
                                      MemoryRegion *sysmem)
{
    static const hwaddr bases[] = {
        BEST1502P_SENS_FLASH_BASE, BEST1502P_SENS_FLASH_NC_BASE,
        BEST1502P_SENS_FLASHX_BASE, BEST1502P_SENS_FLASHX_NC_BASE,
    };
    static MemoryRegion alias[ARRAY_SIZE(bases)];
    g_autofree char *path = bes_machine_sensor_image(machine);
    g_autofree char *image = NULL;
    GError *gerr = NULL;
    DeviceState *fc;
    gsize len = 0;
    int i;

    if (path && !g_file_get_contents(path, &image, &len, &gerr)) {
        error_report("best1502p: %s", gerr->message);
        exit(1);
    }
    if (len > BEST1502P_SENS_FLASH_SIZE) {
        error_report("best1502p: %s is larger than the sensor flash", path);
        exit(1);
    }
    if (!path) {
        warn_report("best1502p: no sensor image (vela_sensor.bin)");
    }

    fc = qdev_new(TYPE_BES_FLASH);
    qdev_prop_set_uint32(fc, "size", BEST1502P_SENS_FLASH_SIZE);
    qdev_prop_set_uint32(fc, "jedec-id", 0xC86016);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(fc), &error_fatal);
    if (image) {
        uint8_t *nor = bes_flash_data(BES_FLASH(fc));

        memcpy(nor, image, len);
        /*
         * 1502X full OTA sensor slots are delivered with an erased install
         * word. Commit NORMAL_BOOT in the emulated NOR, as on finalizing a
         * BES OTA (ota_common.cpp _update_magic_number). Never rewrite the
         * input file or override a non-erased word or a signed header.
         */
        if (len >= 0x20 && ldl_le_p(nor) == UINT32_MAX &&
            ldl_le_p(nor + 4) == 0x40000 &&
            ldl_le_p(nor + len - 4) == BEST1502P_SENS_FLASH_BASE &&
            g_str_equal(BES_MACHINE(machine)->board->chip, "best1502x")) {
            uint32_t off = ldl_le_p(nor + 0xc) - BEST1502P_SENS_FLASH_BASE;

            if (off >= len || !memchr(nor + off, 0, len - off) ||
                !strstr((char *)nor + off, "CHIP=best1502x\n") ||
                !strstr((char *)nor + off, "CHIP_SUBSYS=sensor_hub\n")) {
                error_report("best1502x: invalid sensor slot: %s", path);
                exit(1);
            }
            stl_le_p(nor, 0xbe57ec1c);
        }
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(fc), 0, BEST1502P_SENS_FLASH_CTRL_BASE);
    for (i = 0; i < ARRAY_SIZE(bases); i++) {
        memory_region_init_alias(&alias[i], NULL, "best1502p.sens_flash",
                                 bes_flash_storage(BES_FLASH(fc)), 0,
                                 BEST1502P_SENS_FLASH_SIZE);
        memory_region_add_subregion(sysmem, bases[i], &alias[i]);
    }
    return image != NULL;
}

/*
 * Controller-owned status in the shared BT SRAM (BES 1502 T1 watch ROM,
 * bt_drv_symbol_1502_t1.h RWIP_RST_STATE_T1_ADDR). The virtual HCI peer
 * has no CPU bootstrap code. Its stack is ready on release from reset.
 */
static void best1502x_btc_running(void *opaque, int line, int level)
{
    MemoryRegion *ram = opaque;
    uint8_t *bt = memory_region_get_ram_ptr(ram);
    unsigned offset = 0xc0007b70 - BES_M33_BT_RAM_BASE;

    bt[offset] = level ? 2 : 0;
    memory_region_set_dirty(ram, offset, 1);
}

/*
 * Separate NVIC, SysTick and reset vectors, shared SRAM and PSRAM.
 * The AP writes SP and the Thumb entry before releasing each core.
 */
typedef enum Best15xxCore {
    BEST15XX_AP,
    BEST15XX_CP,
    BEST15XX_SENS,
} Best15xxCore;

static const char *const core_names[] = {
    [BEST15XX_AP] = "armv7m",
    [BEST15XX_CP] = "cp",
    [BEST15XX_SENS] = "sens",
};

typedef struct Best15xxPeer {
    ARMCPU *cpu;
    MemoryRegion bus;
    const uint32_t *vtor;
} Best15xxPeer;

static void best15xx_run(void *opaque, int line, int level)
{
    Best15xxPeer *peer = opaque;
    ARMCPU *cpu = peer->cpu;
    uint64_t id = arm_cpu_mp_affinity(cpu);

    if (level && cpu->power_state == PSCI_OFF) {
        /* Ignore the early reset sweep. Address zero is AP boot ROM. */
        if (!(*peer->vtor & ~0x7fu)) {
            return;
        }
        cpu->init_svtor = *peer->vtor & ~0x7fu;
        arm_set_cpu_on_and_reset(id);
    } else if (!level && cpu->power_state != PSCI_OFF) {
        arm_set_cpu_off(id);
    }
}

static DeviceState *best15xx_m33(MachineState *ms, Best15xxCore role,
                                 Clock *sysclk, Clock *refclk,
                                 MemoryRegion *bus)
{
    DeviceState *core = qdev_new(TYPE_ARMV7M);

    object_property_add_child(OBJECT(ms), core_names[role], OBJECT(core));
    qdev_prop_set_uint32(core, "num-irq", BEST1503_NUM_IRQ);
    qdev_prop_set_uint8(core, "num-prio-bits", BEST1503_NUM_PRIO_BITS);
    qdev_prop_set_string(core, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
    /* 1502 maps SENS NOR at 0x22000000, inside the bit-band alias. */
    qdev_prop_set_bit(core, "enable-bitband", role != BEST15XX_SENS);
    /* Eight MPU regions on hardware. The firmware checks MPU_TYPE. */
    qdev_prop_set_uint32(core, "mpu-ns-regions", 8);
    qdev_prop_set_uint32(core, "mpu-s-regions", 8);
    qdev_prop_set_bit(core, "start-powered-off", role != BEST15XX_AP);
    qdev_connect_clock_in(core, "cpuclk", sysclk);
    qdev_connect_clock_in(core, "refclk", refclk);
    object_property_set_link(OBJECT(core), "memory", OBJECT(bus), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(core), &error_fatal);
    return core;
}

static DeviceState *best15xx_peer(MachineState *ms, Best15xxCore role,
                                  DeviceState *cmu, const char *pin,
                                  const uint32_t *vtor,
                                  Clock *sysclk, Clock *refclk)
{
    Best15xxPeer *peer = g_new0(Best15xxPeer, 1);
    DeviceState *core;

    memory_region_init_alias(&peer->bus, NULL, core_names[role],
                             get_system_memory(), 0, 1ull << 32);
    core = best15xx_m33(ms, role, sysclk, refclk, &peer->bus);
    peer->cpu = ARMV7M(core)->cpu;
    peer->vtor = vtor;
    qemu_register_reset(best1503_cpu_reset, peer->cpu);
    if (vtor) {
        qdev_connect_gpio_out_named(cmu, pin, 0,
                                    qemu_allocate_irq(best15xx_run, peer, 0));
    }
    return core;
}

static void best15xx_timer(DeviceState *core, uint32_t addr, uint32_t freq,
                           int irq0, int irq1)
{
    DeviceState *tmr = qdev_new("sp804");

    qdev_prop_set_uint32(tmr, "freq0", freq);
    qdev_prop_set_uint32(tmr, "freq1", freq);
    qdev_prop_set_bit(tmr, "split-irq", irq1 >= 0);
    /* Counting zero avoids waking one tick before the guest deadline. */
    qdev_prop_set_bit(tmr, "count-zero", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(tmr), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(tmr), 0, addr);
    sysbus_connect_irq(SYS_BUS_DEVICE(tmr), 0, qdev_get_gpio_in(core, irq0));
    if (irq1 >= 0) {
        sysbus_connect_irq(SYS_BUS_DEVICE(tmr), 1, qdev_get_gpio_in(core, irq1));
    }
}

static I2CBus *best15xx_i2c(DeviceState *core, uint32_t addr, int irq)
{
    DeviceState *i2c = qdev_new(TYPE_BES_I2C);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(i2c), 0, addr);
    sysbus_connect_irq(SYS_BUS_DEVICE(i2c), 0, qdev_get_gpio_in(core, irq));
    return I2C_BUS(qdev_get_child_bus(i2c, "i2c"));
}

static DeviceState *best15xx_cp_init(MachineState *machine, DeviceState *ap,
                                     DeviceState *cmu, const uint32_t *vtor,
                                     Clock *sysclk, Clock *refclk)
{
    DeviceState *cp = best15xx_peer(machine, BEST15XX_CP, cmu, "cp-run",
                                    vtor, sysclk, refclk);

    /*
     * BES uses SCB->AFR[1:0] to distinguish AP (0) and CP (1).
     * Otherwise the CP installs its mailbox handlers in the AP's OS
     * instead of its own RAM vector table (e.g. n66nfc 3.1.35).
     */
    SET_IDREG(&ARMV7M(cp)->cpu->isar, ID_AFR0, 1);

    for (int i = 0; i < 16; i++) {
        DeviceState *target = i < 8 ? ap : cp;
        int irq = ((i & 4) ? 36 : 48) + (i & 3);

        qdev_connect_gpio_out_named(cmu, "cp-ipc", i,
                                    qdev_get_gpio_in(target, irq));
    }
    /* MCU_TIMER2 shares IRQ 62 between its two counters. */
    best15xx_timer(cp, 0x40004000, BEST1503_SLOW_TIMER_FRQ, 62, -1);
    return cp;
}

static void best15xx_uart(DeviceState *core, Clock *clk, Chardev *chr,
                          uint32_t addr, int irq, DeviceState *dma, int rx)
{
    DeviceState *uart = qdev_new("pl011");

    if (chr) {
        qdev_prop_set_chr(uart, "chardev", chr);
    }
    qdev_connect_clock_in(uart, "clk", clk);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(uart), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(uart), 0, addr);
    sysbus_connect_irq(SYS_BUS_DEVICE(uart), 0, qdev_get_gpio_in(core, irq));
    if (dma) {
        qdev_connect_gpio_out_named(uart, "dma-rx", 0,
            qdev_get_gpio_in_named(dma, "dma-req", rx));
        qemu_irq_raise(qdev_get_gpio_in_named(dma, "dma-req", rx + 1));
    }
}

/*
 * The AP owns SENS startup. The guest reset vector points at the NOR
 * entry trampoline. No secondary image is copied into guest RAM here.
 */
static void best1502_sens_init(MachineState *ms, DeviceState *ap,
                               DeviceState *aon, DeviceState *gpio,
                               DeviceState *psc, bool is_1502x,
                               Clock *sysclk, Clock *refclk)
{
    static const uint32_t i2c_base[] = {
        0x50005000, 0x50006000, 0x5000e000, 0x5000f000,
    };
    static const int i2c_irq[] = { 10, 21, 42, 43 };
    const uint32_t *vtor =
        &BES_AONCMU(aon)->regs[(is_1502x ? 0xac : 0x180) / 4];
    DeviceState *sens = best15xx_peer(ms, BEST15XX_SENS, aon,
                                      "sens-running", vtor, sysclk, refclk);
    DeviceState *cmu = qdev_new(TYPE_BES_CMU);
    DeviceState *dma;

    create_unimplemented_device("best1502.sensor", 0x50000000, 4 * MiB);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(cmu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(cmu), 0, 0x50000000);
    bes_psc_connect_sens(BES_PSC(psc), arm_cpu_mp_affinity(ARMV7M(sens)->cpu),
                         vtor);
    best1502_mailboxes(ap, sens, is_1502x);
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 1, qdev_get_gpio_in(sens, 31));
    dma = bes_sensor_dma(BES_MACHINE(ms), sens, gpio, 0x50120000, 0x50007000);
    /* p65 SENS uses AON_TIMER1 for early delays before enabling SysTick. */
    best15xx_timer(sens, 0x4008b000, BEST1503_AON_TIMER_FRQ, 38, 51);
    best15xx_timer(sens, 0x50002000, BEST1503_SLOW_TIMER_FRQ, 8, 9);
    best15xx_timer(sens, 0x50003000, BEST1503_FAST_TIMER_FRQ, 19,
                   is_1502x ? 20 : -1);
    if (!is_1502x) {
        best15xx_timer(sens, 0x50004000, BEST1503_SLOW_TIMER_FRQ, 20, -1);
    }
    for (int i = 0; i < 2; i++) {
        Chardev *chr = bes_gnss_uart(BES_MACHINE(ms), i);

        best15xx_uart(sens, sysclk, chr ? chr : serial_hd(3 + i),
                      0x5000a000 + 0x1000 * i, i ? 44 : 13, dma, i ? 14 : 12);
    }

    for (int i = 0; i < ARRAY_SIZE(i2c_base); i++) {
        I2CBus *bus = best15xx_i2c(sens, i2c_base[i], i2c_irq[i]);

        bes_board_sensor_i2c(BES_MACHINE(ms), i, bus);
    }
}

/* Either M33 can own AUDMA descriptors. Its interrupt is visible in
 * both NVICs. The AP also uses AUDMA for the BT dump FIFO on 1502X. */
static qemu_irq best15xx_audma_irq(DeviceState *ap, DeviceState *cp)
{
    DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);

    qdev_prop_set_uint32(split, "num-lines", 2);
    qdev_realize_and_unref(split, NULL, &error_fatal);
    qdev_connect_gpio_out(split, 0, qdev_get_gpio_in(ap, BEST1503_DMA0_IRQ));
    qdev_connect_gpio_out(split, 1, qdev_get_gpio_in(cp, BEST1503_DMA0_IRQ));
    return qdev_get_gpio_in(split, 0);
}

static void best1503_init(MachineState *machine, BesImage *img,
                          const BesBoard *board)
{
    BesMachineState *bms = BES_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    I2CBus *i2c_bus[7];
    bool sens_image = false;
    bool is_1502x = g_str_equal(board->chip, "best1502x");
    bool is_1502 = is_1502x || g_str_equal(board->chip, "best1502p");
    static MemoryRegion flash, flash_cached, flash_nc, flash_xnc, sram, ramx;
    static MemoryRegion psram, psram_nc, psramx;
    Clock *sysclk, *refclk;
    DeviceState *armv7m, *aoncmu, *cmu, *cp, *gpio, *psc;
    DeviceState *fc1 = NULL, *pmu = NULL, *charger = NULL;
    const uint32_t *cp_vtor;
    uint32_t cp_offset = board->cp_flash_offset;

    /* firmware layout: parsed by the machine (single source of truth) */
    g_img = img;

    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, BEST1503_SYSCLK_FRQ);
    /*
     * CLKSOURCE=0 selects the slow reference (N67 registers 16000 Hz),
     * independent of the CPU PLL and the AON free-running counter.
     * Feeding SYSCLK to both inputs can starve thread mode.
     */
    refclk = clock_new(OBJECT(machine), "REFCLK");
    clock_set_hz(refclk, BEST1503_SLOW_TIMER_FRQ);

    /* ---- CPU + NVIC + SysTick ---- */
    armv7m = best15xx_m33(machine, BEST15XX_AP, sysclk, refclk, sysmem);
    g_cpu = ARMV7M(armv7m)->cpu;

    /* ---- flash：bes_flash 设备持有存储后端，XIP/cached/NC 三别名共享 ----
     * 真机同一物理 flash 有多个总线窗口（SDK plat_addr_map_best1503.h:
     * 205-208：cached 0x2C/NC 0x28/XIP 0x0C/FLASHX_NC 0x08），固件经不同
     * 窗口访问代码与数据，故按 bes_image 解析出的三基址挂三个别名。
     * 固件写入后端偏移 OTA_CODE_OFFSET（真机 flash 布局，解析自 boot
     * info）；-M flash-image=<file> 提供其余内容（BL2、参数区、nv/mode
     * 分区的出厂数据，见 emu/mknor.py），-kernel 固件每次启动照样装入
     * AP 分区（等同 OTA 升级），同一镜像可跨固件版本使用。 */
    DeviceState *fc = qdev_new(TYPE_BES_FLASH);
    {
        uint32_t flash_xip_start = g_img->xip_base - g_img->ota_code_offset;
        uint32_t flash_cached_start = g_img->cached_base - g_img->ota_code_offset;
        uint32_t flash_nc_start = g_img->nc_base - g_img->ota_code_offset;

        qdev_prop_set_uint32(fc, "size", g_img->flash_size);
        if (bms->flash_image) {
            qdev_prop_set_string(fc, "image", bms->flash_image);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(fc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(fc), 0, BEST1503_FLASH_CTRL_BASE);

        /* Seed the AP firmware into NOR on first boot (or when switching to a
         * different firmware image); preserve the existing NOR AP image across
         * reboots of the same firmware so runtime NOR writes (such as pinned
         * start / Solidify) survive reboot just like real hardware. */
        {
            uint8_t *ap_slot = bes_flash_data(BES_FLASH(fc)) + g_img->ota_code_offset;
            bool same_fw = g_img->size >= 384 &&
                memcmp(ap_slot, g_img->data, 64) == 0 &&
                memcmp(ap_slot + g_img->size - 256,
                       g_img->data + g_img->size - 256, 256) == 0;
            if (!same_fw) {
                memcpy(ap_slot, g_img->data, g_img->size);
                bes_flash_sync_range(BES_FLASH(fc), g_img->ota_code_offset,
                                     g_img->size);
            } else {
                info_report("bes.flash: preserving existing AP image in NOR "
                            "(runtime flash writes retained)");
            }
        }

        memory_region_init_alias(&flash, NULL, "best1503.flash_xip",
                                 bes_flash_storage(BES_FLASH(fc)), 0,
                                 g_img->flash_size);
        memory_region_add_subregion(sysmem, flash_xip_start, &flash);
        memory_region_init_alias(&flash_cached, NULL, "best1503.flash_cached",
                                 bes_flash_storage(BES_FLASH(fc)), 0,
                                 g_img->flash_size);
        memory_region_add_subregion(sysmem, flash_cached_start, &flash_cached);
        memory_region_init_alias(&flash_nc, NULL, "best1503.flash_nc",
                                 bes_flash_storage(BES_FLASH(fc)), 0,
                                 g_img->flash_size);
        memory_region_add_subregion(sysmem, flash_nc_start, &flash_nc);

        /* 第四窗口 FLASHX_NC：SDK plat_addr_map_best1503.h:207-208
         * REAL_FLASHX_BASE(0x0C000000)/REAL_FLASHX_NC_BASE(0x08000000)
         * 差 0x4000000（与 FLASH/FLASH_NC 对一致）。固件 sub_C0C2054
         * 读此窗口 +0x2000 的启动标志位（BL2/参数区），缺失时读到 0
         * 会被当作"首次启动"而走完整 early-init 路径。 */
        memory_region_init_alias(&flash_xnc, NULL, "best1503.flash_xnc",
                                 bes_flash_storage(BES_FLASH(fc)), 0,
                                 g_img->flash_size);
        memory_region_add_subregion(sysmem, flash_xip_start - 0x4000000,
                                    &flash_xnc);
    }

    /* ---- SRAM：SDK 确认物理总量 1.4MB（不依赖固件布局计算） ---- */
    uint32_t sram_size = is_1502 ? BEST1502P_SRAM_SIZE : BEST1503_SRAM_SIZE;

    /*
     * Both chips add SENS SRAM at 0x20200000 / 0x00400000, contiguous
     * in both address spaces. Include the 96 KiB VAD buffer in the heap.
     * o65 arm_addregion allocates 163320 bytes in the SENS/VAD pool.
     */
    if (is_1502) {
        sram_size += is_1502x ? 0x28000 : 0x188000;
    }

    memory_region_init_ram(&sram, NULL, "best1503.sram", sram_size,
                           &error_fatal);
    memory_region_add_subregion(sysmem, BEST1503_SRAM_BASE, &sram);
    /* RAMX 执行别名（QEMU alias 原生同步） */
    memory_region_init_alias(&ramx, NULL, "best1503.ramx", &sram, 0,
                             sram_size);
    memory_region_add_subregion(sysmem, BEST1503_RAMX_BASE, &ramx);

    /* ---- .data 段预加载（模拟真机 BL2 的镜像加载） ----
     * 真机 BL2 把 AP 镜像写入 flash 后跳转入库前已完成 .data 重定位；
     * 固件 start 尾部的复制循环只是冗余保险（SDK startup_main.S 同一
     * 流程）。缺了它，BootInit（sub_C0C0B48）里 early DSI init 的
     * TR_INFO -> NuttX syslog -> circbuf UDIV(tail % size, size=0) 会在
     * SCB_CCR.DIV_0_TRP（sub_C0C09CC 置位）下直接 HardFault。 */
    if (img->data_end != img->data_start) {
        uint32_t dst = img->data_start - BEST1503_SRAM_BASE;
        uint32_t src = img->data_lma - img->flash_base;
        uint32_t len = img->data_end - img->data_start;

        if (dst >= sram_size || len > sram_size - dst ||
            src >= img->flash_size || len > img->flash_size - src) {
            error_report("%s: .data outside SRAM or flash", board->chip);
            exit(1);
        }
        memcpy(memory_region_get_ram_ptr(&sram) + dst,
               bes_flash_data(BES_FLASH(fc)) + src, len);
    }

    /* ---- PSRAM：cached 窗口 + NC 别名（固件 sub_C0C0AC8 段复制证实） ---- */
    memory_region_init_ram(&psram, NULL, "best1503.psram",
                           BEST1503_PSRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, BEST1503_PSRAM_BASE, &psram);
    memory_region_init_alias(&psram_nc, NULL, "best1503.psram_nc",
                             &psram, 0, BEST1503_PSRAM_SIZE);
    memory_region_add_subregion(sysmem, BEST1503_PSRAM_NC_BASE,
                                &psram_nc);
    memory_region_init_alias(&psramx, NULL, "best1503.psramx",
                             &psram, 0, BEST1503_PSRAM_SIZE);
    memory_region_add_subregion(sysmem, BEST1503_PSRAMX_BASE, &psramx);

    /* ---- BT 子系统共享 RAM（BT 核本体不模拟，只挂存储） ----
     * SDK plat_addr_map_best1503.h:303-306：
     *   BT_RAM_BASE      0xC0000000  64KB（AP↔BT 共享，bt_drv 的
     *                    data_backup 指针表区 0xC0004xxx/0xC0008xxx/0xC0009xxx）
     *   BT_EXCH_MEM_BASE 0xD0210000  64KB（mailbox 交换内存，固件 MPU
     *                    配置日志含 0xD0200000 区域项）
     * 不挂的后果（实测）：bakeup_init 写 [0xC0004070]=备份指针被总线丢弃，
     * backup_write 读回 0 当指针用 → 空指针写入 → MemManage DACCVIOL
     * （MMFAR=0）→ dump → board_reset(2) → 停机。BT 核不存在时该区域
     * 仅作 AP 自写自读的存储，足够让 bt_drv 的备份机制闭环。 */
    static MemoryRegion bt_ram, bt_exch;
    memory_region_init_ram(&bt_ram, NULL, "best1503.bt_ram", 0x10000,
                           &error_fatal);
    memory_region_add_subregion(sysmem, BES_M33_BT_RAM_BASE, &bt_ram);
    memory_region_init_ram(&bt_exch, NULL, "best1503.bt_exch",
                           BES_M33_BT_EXCH_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, BES_M33_BT_EXCH_BASE, &bt_exch);

    /* ---- flash1：板上的 SPI NAND（resource romfs + yaffs /data）；
     * 后端 -M nand-image=<file>（每页 page+oob 字节，页序排列），缺省
     * emu/nand.img，不存在时创建全擦除镜像；出厂内容由 emu/mknand.py
     * 生成 ---- */
    if (board->nand_blocks) {
        fc1 = qdev_new(TYPE_BES_FLASH);
        qdev_prop_set_string(fc1, "nand-image",
                             bms->nand_image ? bms->nand_image
                                             : "emu/nand.img");
        qdev_prop_set_uint32(fc1, "nand-id", board->nand_id);
        qdev_prop_set_uint32(fc1, "nand-page-size", board->nand_page_size);
        qdev_prop_set_uint32(fc1, "nand-oob-size", board->nand_oob_size);
        qdev_prop_set_uint32(fc1, "nand-pages-per-block",
                             board->nand_pages_per_block);
        qdev_prop_set_uint32(fc1, "nand-blocks", board->nand_blocks);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(fc1), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(fc1), 0, BEST1503_FLASH1_CTRL_BASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(fc1), 1, BEST1503_FLASH1_NC_BASE);
    }

    if (is_1502) {
        sens_image = best1502_sens_flash_init(machine, sysmem);
    }

    /* ---- 伪 boot 向量表 @0x0（模拟 boot ROM 跳转，不碰固件） ---- */
    memory_region_init_ram(&g_bootvec, NULL, "best1503.bootvec", 0x1000,
                           &error_fatal);
    memory_region_set_readonly(&g_bootvec, true);
    memory_region_add_subregion(sysmem, 0, &g_bootvec);
    qemu_register_reset(best1503_bootvec_reset, NULL);
    qemu_register_reset(best1503_cpu_reset, g_cpu);

    /* ---- 外设：仅挂有 SDK 依据（布局+型号+中断号）的设备 ---- */
    {
        static const struct {
            uint32_t base;
            uint32_t freq;
            int irq0;   /* 子定时器 1 的 NVIC 线 */
            int irq1;   /* 子定时器 2 的 NVIC 线 */
        } timers[] = {
            { BEST1503_MCU_TIMER0_BASE, BEST1503_SLOW_TIMER_FRQ,
              BEST1503_MCU_TIMER00_IRQ, BEST1503_MCU_TIMER01_IRQ },
            { BEST1503_MCU_TIMER1_BASE, BEST1503_FAST_TIMER_FRQ,
              BEST1503_MCU_TIMER10_IRQ, BEST1503_MCU_TIMER11_IRQ },
            { BEST1503_AON_TIMER0_BASE, BEST1503_AON_TIMER_FRQ,
              BEST1503_AON_TIMER00_IRQ, BEST1503_AON_TIMER01_IRQ },
        };
        DeviceState *nvic = armv7m;   /* armv7m 容器的 gpio-in 即 NVIC 外部中断线 */
        int i;

        for (i = 0; i < ARRAY_SIZE(timers); i++) {
            best15xx_timer(nvic, timers[i].base, timers[i].freq,
                           timers[i].irq0, timers[i].irq1);
        }
    }

    /* ---- 外设窗口兜底：unimp 侦察日志 ---- */
    create_unimplemented_device("bes.periph", BEST1503_PERIPH_BASE,
                                BEST1503_PERIPH_SIZE);

    /* BES I/D cache controller enable words at 0x07ffa000 / 0x07ffc000.
     * 固件（以及 Canopus 的 Band 11 原生加载器）只读 bit0 判断缓存已开启，
     * clean/invalidate 只是寄存器写入；用 RAM 兜底，复位值 bit0 = 1。 */
    {
        static MemoryRegion cache_ctl[2];
        static const hwaddr cache_base[2] = { 0x07ffa000, 0x07ffc000 };
        static const char *const cache_name[2] = { "bes.icachectl", "bes.dcachectl" };
        for (int i = 0; i < 2; i++) {
            memory_region_init_ram(&cache_ctl[i], NULL, cache_name[i],
                                   0x1000, &error_fatal);
            memory_region_add_subregion(sysmem, cache_base[i], &cache_ctl[i]);
            *(uint32_t *)memory_region_get_ram_ptr(&cache_ctl[i]) = 1;
        }
    }

    /* AON_CMU @0x40080000（后注册覆盖 unimp 窗口） */
    {
        aoncmu = qdev_new(TYPE_BES_AONCMU);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(aoncmu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(aoncmu), 0, BEST1503_AON_CMU_BASE);
        if (is_1502x) {
            qdev_connect_gpio_out_named(aoncmu, "btc-running", 0,
                qemu_allocate_irq(best1502x_btc_running, &bt_ram, 0));
        }
    }

    /* PSC @0x40085000：优先级低于 bes_gpio 的 PSC GPIO 中断子块 */
    psc = qdev_new(TYPE_BES_PSC);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(psc), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(psc), 0, BEST1503_PSC_BASE, -1);

    /* PMU（模拟电源管理芯片）ISPI 窗口 @0x40009000：
     * 固件 MMIO 指针表 0x200B08B8[0] 实证；SDK hal_analogif_best1503.c */
    {
        bool wired = false;
        int i;

        pmu = qdev_new(TYPE_BES_PMU);
        for (i = 0; i < ARRAY_SIZE(board->gpadc_mv); i++) {
            wired |= board->gpadc_mv[i] != 0;
        }
        for (i = 0; wired && i < ARRAY_SIZE(board->gpadc_mv); i++) {
            g_autofree char *prop = g_strdup_printf("gpadc-ch%d-mv", i);

            qdev_prop_set_uint32(pmu, prop, board->gpadc_mv[i]);
        }
        if (is_1502) {
            /* ISPI 3, register 0, bits 15:4. 1502X (o65 0x0c081dac)
             * uses the 0x152 PMU, 1502P (p65 0x0c0c1e40) the 0xc0d. */
            qdev_prop_set_uint32(pmu, "chip-id", is_1502x ? 0x1520 : 0xc0d0);
            qdev_prop_set_bit(pmu, "pwrkey-irq", true);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(pmu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(pmu), 0, 0x40009000);
        sysbus_connect_irq(SYS_BUS_DEVICE(pmu), 0,
                           qdev_get_gpio_in(armv7m, BEST1503_PMU_IRQ));
        if (!is_1502) {
            qdev_connect_gpio_out_named(pmu, "charger-irq", 0,
                                        qdev_get_gpio_in(armv7m,
                                                    BEST1503_CHARGER_IRQ));
        }
        if (is_1502) {
            static MemoryRegion pwrkey;

            memory_region_init_io(&pwrkey, OBJECT(pmu), &best1502p_pwrkey_ops,
                                  pmu, "best1502p.pwrkey", 4);
            memory_region_add_subregion_overlap(sysmem,
                                                BEST1502P_PWRKEY_LEVEL_REG,
                                                &pwrkey, 1);
        }
    }

    /* I2C 主控 ×5（board init 注册 0/2/3/5 + I2C1；NVIC 见 SDK best1503.h） */
    {
        static const struct {
            uint32_t base;
            int irq;
        } i2cs[] = {
            { BEST1503_I2C0_BASE, BEST1503_I2C0_IRQ },
            { BEST1503_I2C1_BASE, BEST1503_I2C1_IRQ },
            { BEST1503_I2C2_BASE, BEST1503_I2C2_IRQ },
            { BEST1503_I2C3_BASE, BEST1503_I2C3_IRQ },
            { BEST1503_I2C4_BASE, BEST1503_I2C4_IRQ },
            { BEST1503_I2C5_BASE, BEST1503_I2C5_IRQ },
            { BEST1503_I2C6_BASE, BEST1503_I2C6_IRQ },
        };
        DeviceState *nvic = armv7m;
        int i;

        /* 1502X stops at I2C3. Its IRQs 53..56 serve the SENS mailbox. */
        for (i = 0; i < (is_1502x ? 4 : ARRAY_SIZE(i2cs)); i++) {
            i2c_bus[i] = best15xx_i2c(nvic, i2cs[i].base, i2cs[i].irq);
        }
    }

    /* GPIO + LCDC @0x40200000（SDK plat_addr_map_best1503.h:283）：QSPI
     * 面板命令通道、TE、帧合成输出到图形控制台、帧完成中断。 */
    {
        DeviceState *lcdc = qdev_new(TYPE_BES_LCDC);
        DeviceState *keys;
        int n;

        gpio = qdev_new(TYPE_BES_GPIO);
        if (sens_image) {
            /* PSC+0xb0..0xc4: the second GPIO route belongs to SENS. */
            qdev_prop_set_uint32(gpio, "psc-size", 0x48);
            for (int i = 0; i < 3; i++) {
                g_autofree char *en = g_strdup_printf("bth-en%d", i);
                g_autofree char *st = g_strdup_printf("bth-st%d", i);

                qdev_prop_set_uint32(gpio, en, 0x30 + i * 4);
                qdev_prop_set_uint32(gpio, st, 0x3c + i * 4);
            }
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, BEST1503_GPIO0_BASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 1, BEST1503_GPIO1_BASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 2, BEST1503_GPIO2_BASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 3, BEST1503_PSC_GPIO_IRQ);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0,
                           qdev_get_gpio_in(armv7m, BEST1503_GPIO_IRQ));

        if (board->id_gpio) {
            qemu_irq_raise(qdev_get_gpio_in(gpio, board->id_gpio));
        }

        /* 面板尺寸与 TE 脚来自板级 profile */
        qdev_prop_set_uint32(lcdc, "panel-width", board->panel_width);
        qdev_prop_set_uint32(lcdc, "panel-height", board->panel_height);
        qdev_prop_set_uint32(lcdc, "panel-x-offset", board->panel_x_offset);
        qdev_prop_set_uint32(lcdc, "panel-y-offset", board->panel_y_offset);
        object_property_add_child(OBJECT(machine), "lcdc", OBJECT(lcdc));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(lcdc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(lcdc), 0, BEST1503_LCDC_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(lcdc), 0,
                           qdev_get_gpio_in(armv7m, BEST1503_LCDC_IRQ));
        if (board->lcd_te_gpio >= 0) {
            qdev_connect_gpio_out_named(lcdc, "te", 0,
                                        qdev_get_gpio_in(gpio,
                                                    board->lcd_te_gpio));
        }
        if (board->dsi_panel_id) {
            DeviceState *dsi = qdev_new(TYPE_BEST1700_DSI);

            object_property_set_link(OBJECT(dsi), "panel", OBJECT(lcdc),
                                     &error_fatal);
            qdev_prop_set_uint32(dsi, "panel-id", board->dsi_panel_id);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dsi), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dsi), 0, BEST1502P_DSI_BASE);
            sysbus_connect_irq(SYS_BUS_DEVICE(dsi), 0,
                               qdev_get_gpio_in(armv7m, BEST1502P_DSI_IRQ));
        }

        bool ap_imu = board->imu.type && !is_1502;
        if (ap_imu || board->crown.link == BES_CROWN_SPI) {
            DeviceState *spi = qdev_new(TYPE_PL022);

            /* AP SPI0, eight-bit words. The HAL uses GPIO chip select. */
            qdev_prop_set_bit(spi, "bes-ssp", true);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(spi), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(spi), 0, 0x40007000);
            if (ap_imu) {
                DeviceState *imu = qdev_new(board->imu.type);

                /* BMI220 uses the BMI270 motion/FIFO register interface. */
                qdev_prop_set_uint8(imu, "chip-id", board->imu.chip_id);
                ssi_realize_and_unref(imu, PL022(spi)->ssi, &error_fatal);
                qdev_connect_gpio_out(gpio, board->imu.cs_gpio,
                    qdev_get_gpio_in_named(imu, SSI_GPIO_CS, 0));
                qdev_connect_gpio_out(imu, 0,
                    qdev_get_gpio_in(gpio, board->imu.irq_gpio));
                bms->imu_input = OBJECT(imu);
            }
            if (board->crown.link == BES_CROWN_SPI) {
                DeviceState *ots = qdev_new(board->crown.type);

                ssi_realize_and_unref(ots, PL022(spi)->ssi, &error_fatal);
                qdev_connect_gpio_out(gpio, board->crown.cs,
                    qdev_get_gpio_in_named(ots, SSI_GPIO_CS, 0));
                bms->crown = ots;
            }
        }
        bes_board_ap_devices(bms, i2c_bus, gpio, lcdc, BES_GPIO_PINS,
                             NULL, 0);
        if (board->charger.type) {
            charger = DEVICE(i2c_slave_create_simple(i2c_bus[board->charger.bus],
                                                     board->charger.type,
                                                     board->charger.addr));
        }

        /* 板上的按键：宿主按键 → GPIO 输入 */
        keys = bes_board_create_keys(board);
        for (n = 0; keys && n < BES_BOARD_MAX_KEYS && board->keys[n].name;
             n++) {
            qemu_irq in;

            if (is_1502 &&
                (board->keys[n].gpio == BEST1502P_PWRKEY_PIN ||
                 board->keys[n].gpio == BEST1502P_PWRKEY_PIN_Q65)) {
                in = qdev_get_gpio_in_named(pmu, "pwrkey", 0);
            } else {
                in = qdev_get_gpio_in(gpio, board->keys[n].gpio);
            }
            qdev_connect_gpio_out_named(keys, "key", n, in);
        }

        /* 电池：PMU GPADC 与 AC_ON、充电芯片、插入检测脚 */
        {
            BesBatteryLinks links = {
                .pmu = BES_PMU(pmu),
                .plug = board->battery.plug_gpio ?
                        qdev_get_gpio_in(gpio, board->battery.plug_gpio) :
                        NULL,
            };

            if (charger) {
                links.charger_vbus = qdev_get_gpio_in_named(charger,
                                                            "vbus", 0);
                links.charger_full = qdev_get_gpio_in_named(charger,
                                                            "full", 0);
            }
            bes_machine_attach_battery(machine, &links);
        }
    }

    /* 2D GPU */
    {
        DeviceState *gpu = qdev_new(TYPE_VSI_VGLITE);
        qdev_prop_set_bit(gpu, "shared-clut", board->vglite_shared_clut);

        object_property_set_link(OBJECT(gpu), "downstream", OBJECT(sysmem),
                                 &error_fatal);
        if (is_1502x) {
            /* GC265 on 1502X: VGLite driver reports REV 2000 CID 413 ECO 1. */
            qdev_prop_set_uint32(gpu, "chip-rev", 0x2000);
            qdev_prop_set_uint32(gpu, "chip-cid", 0x413);
            qdev_prop_set_uint32(gpu, "eco-id", 1);
        } else if (is_1502) {
            /* p65 的 VGLite 按纹素编程坐标（vsi_vglite.c） */
            qdev_prop_set_bit(gpu, "unnormalized", true);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpu), 0, BEST1503_GPU_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpu), 0,
                           qdev_get_gpio_in(armv7m, BEST1503_GPU_IRQ));
    }

    cmu = qdev_new(TYPE_BES_CMU);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(cmu), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(cmu), 0, BEST1503_CMU_BASE);
    cp_vtor = is_1502x ? &BES_CMU(cmu)->regs[0x108 / 4] :
                         &BES_AONCMU(aoncmu)->regs[0x110 / 4];

    /* With an erased slot the AP still releases H_CP, leaving no
     * executable image at the reset trampoline's destination. Keep the
     * CP offline and the rest of the machine usable in that case. */
    if (cp_offset && (g_img->flash_size < cp_offset + 4 ||
                      ldl_le_p(bes_flash_data(BES_FLASH(fc)) + cp_offset) ==
                      UINT32_MAX)) {
        warn_report("%s: audio NOR partition empty, CP unavailable",
                    board->name);
        cp_vtor = NULL;
    }
    cp = best15xx_cp_init(machine, armv7m, cmu, cp_vtor, sysclk, refclk);

    bes_gnss_init(bms, gpio, BES_GPIO_PINS, NULL, 0, &BES_PMU(pmu)->rtc_delta);
    if (sens_image) {
        best1502_sens_init(machine, armv7m, aoncmu, gpio, psc, is_1502x,
                           sysclk, refclk);
    }

    /* 通用 DMA ×2（PL080 兼容 + BES 2D 扩展，见 bes_dma.c） */
    {
        const struct {
            uint32_t base;
            qemu_irq irq;
        } dmas[] = {
            { BEST1503_DMA0_BASE, best15xx_audma_irq(armv7m, cp) },
            { BEST1503_DMA1_BASE, qdev_get_gpio_in(armv7m, BEST1503_DMA1_IRQ) },
        };
        static const struct {
            uint32_t base;
            int irq;
        } uarts[3] = {
            { BEST1503_UART0_BASE, BEST1503_UART0_IRQ },
            { BEST1503_UART1_BASE, BEST1503_UART1_IRQ },
            { BEST1503_UART2_BASE, BEST1503_UART2_IRQ },
        };
        DeviceState *dma[2];
        int i;

        for (i = 0; i < ARRAY_SIZE(dmas); i++) {
            dma[i] = qdev_new(TYPE_BES_DMA);
            object_property_set_link(OBJECT(dma[i]), "downstream",
                                     OBJECT(sysmem), &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dma[i]), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dma[i]), 0, dmas[i].base);
            sysbus_connect_irq(SYS_BUS_DEVICE(dma[i]), 0, dmas[i].irq);
        }
        for (i = 0; i < ARRAY_SIZE(uarts); i++) {
            /* BEST1502 routes navigation to SENS. The single-subsystem
             * BEST1503 uses AP UART1, GPDMA requests 10 (RX) and 11 (TX). */
            Chardev *gnss = is_1502 ? NULL : bes_gnss_uart(bms, i);

            best15xx_uart(armv7m, sysclk, gnss ? gnss : serial_hd(i),
                          uarts[i].base, uarts[i].irq,
                          gnss ? dma[1] : NULL, 10);
        }
        if (fc1) {
            sysbus_connect_irq(SYS_BUS_DEVICE(fc1), 0,
                               qdev_get_gpio_in_named(dma[1], "dma-req",
                                    is_1502 && !is_1502x ?
                                    BEST1502P_FLASH1_DMA_REQ :
                                    BEST1503_FLASH1_DMA_REQ));
        }

        /* Bidirectional FIFO at +0x1c uses AUDMA request lines 0/1. */
        {
            DeviceState *codec = qdev_new(TYPE_BES_CODEC);

            qdev_prop_set_bit(codec, "best1502", is_1502);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(codec), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(codec), 0, BEST1503_CODEC_BASE);
            qdev_connect_gpio_out_named(codec, "dma-rx-req", 0,
                qdev_get_gpio_in_named(dma[0], "dma-req",
                                       BEST1503_CODEC_RX_DMA_REQ));
            qdev_connect_gpio_out_named(codec, "dma-tx-req", 0,
                qdev_get_gpio_in_named(dma[0], "dma-req",
                                       BEST1503_CODEC_TX_DMA_REQ));
            wear_pcm_attach(BES_CODEC(codec)->pcm, OBJECT(machine));
        }
        if (board->amplifier.type) {
            DeviceState *i2s = qdev_new(TYPE_BES_I2S);

            qdev_connect_clock_in(i2s, "bclk", qdev_get_clock_out(cmu, "i2s0"));
            sysbus_realize_and_unref(SYS_BUS_DEVICE(i2s), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(i2s), 0, BEST1502_I2S0_BASE);
            sysbus_connect_irq(SYS_BUS_DEVICE(i2s), 0,
                qdev_get_gpio_in_named(dma[0], "dma-req",
                                       BEST1502_I2S0_TX_DMA_REQ));
            wear_pcm_attach_speaker(BES_I2S(i2s)->pcm, OBJECT(machine));
        }
        if (is_1502x) {
            DeviceState *dump = qdev_new(TYPE_BES_BTDUMP);

            sysbus_realize_and_unref(SYS_BUS_DEVICE(dump), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(dump), 0, 0x40150000);
            qdev_connect_gpio_out_named(dump, "dma-req", 0,
                qdev_get_gpio_in_named(dma[0], "dma-req", 12));
        }
    }

    /* PSRAM 控制器对 @0x40168000（PHY）+ @0x40160000（MC/MGR 引擎） */
    {
        DeviceState *psramc = qdev_new(TYPE_BES_PSRAM);
        qdev_prop_set_uint64(psramc, "psram-ptr",
                             (uint64_t)(uintptr_t)
                             memory_region_get_ram_ptr(&psram));
        qdev_prop_set_uint32(psramc, "psram-size", BEST1503_PSRAM_SIZE);
        qdev_prop_set_uint8(psramc, "vendor-id", BEST1503_PSRAM_VENDOR);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(psramc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(psramc), 0, BEST1503_PSRAM_PHY_BASE);
        sysbus_mmio_map(SYS_BUS_DEVICE(psramc), 1, BEST1503_PSRAM_MC_BASE);
    }

    bes_m33_btss(machine, armv7m, cmu, sysmem, is_1502);
}

static const BesSoc best1503_soc = {
    .chip = "best1503",
    .init = best1503_init,
};

/*
 * best1502p (REDMI Watch 6, p65) on the best1503 model: the SDK's
 * plat_addr_map_best1502p.h keeps the best1503 peripheral map and adds
 * RAM7..9, a sensor subsystem and more IRQ lines (USER_IRQn_QTY 94).
 */
/* 1502X shares the M33 SRAM, sensor flash and DSI layout of 1502P. */
static const BesSoc best1502x_soc = {
    .chip = "best1502x",
    .init = best1503_init,
};

static const BesSoc best1502p_soc = {
    .chip = "best1502p",
    .init = best1503_init,
};

static void best1503_machine_class_init(ObjectClass *oc, const void *data)
{
    static const char *const cpus[] = { ARM_CPU_TYPE_NAME("cortex-m33"), NULL };
    MachineClass *mc = MACHINE_CLASS(oc);

    BES_MACHINE_CLASS(oc)->chip = best1503_soc.chip;
    mc->desc = "BEST1503 / BES2700iMP (Cortex-M33)";
    mc->default_cpu_type = cpus[0];
    mc->valid_cpu_types = cpus;
}

static void best1503_register(void)
{
    static const TypeInfo machine = {
        .name = MACHINE_TYPE_NAME("best1503"),
        .parent = TYPE_BES_MACHINE,
        .class_init = best1503_machine_class_init,
        .interfaces = arm_machine_interfaces,
    };

    type_register_static(&machine);
    bes_soc_register(&best1503_soc);
    bes_soc_register(&best1502p_soc);
    bes_soc_register(&best1502x_soc);
}

type_init(best1503_register)
