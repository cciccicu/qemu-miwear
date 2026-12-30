/*
 * Xiaomi Vela devices on BES chips: board profiles, the SoC registry and
 * the "miwear" / "best1503" / "best1700" machines (see bes_board.h)
 *
 * 板级事实（屏幕、触摸/NFC 控制器及其总线/地址/中断脚、SPI NAND、按键）
 * 只写在这里的设备 profile 里，芯片文件（best1503.c、best1700.c）只持有
 * 芯片事实。每一项都要有固件或真机出处，与 DESIGN.md 的纪律相同；未查实
 * 的外设不写（= 不装配），而不是猜一个值。
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qobject/qlist.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/bes_ispi.h"
#include "hw/misc/ram-haptic.h"
#include "hw/misc/fs1818.h"
#include "hw/arm/bes_board.h"
#include "hw/arm/machines-qom.h"
#include "hw/input/gpio_keys.h"
#include "hw/input/zinitix_ts.h"
#include "hw/input/hynitron_ts.h"
#include "hw/input/tma525_ts.h"
#include "hw/sensor/ak09919c.h"
#include "hw/sensor/bmi270.h"
#include "hw/sensor/icm42607p.h"
#include "hw/sensor/wear_ots.h"
#include "hw/sensor/mspc120.h"
#include "hw/input/raydium_ts.h"
#include "hw/misc/cw2215.h"
#include "hw/misc/bes_btss.h"
#include "hw/misc/da9168.h"
#include "hw/misc/sy6103x.h"
#include "hw/misc/sgm25062.h"
#include "hw/misc/nci_nfcc.h"
#include "hw/misc/sc7061.h"
#include "hw/misc/hp4560x.h"
#include "hw/misc/sgm41551.h"
#include "hw/misc/bes_pmu.h"
#include "hw/core/irq.h"
#include "qapi/visitor.h"
#include "qapi/qapi-builtin-visit.h"
#include "hw/sensor/bes-input.h"
#include "qemu/timer.h"
#include "system/reset.h"
#include "target/arm/cpu-qom.h"

#define SENS_GH3020 { .type = "gh3020", .bus = 1, \
                      .cs_gpio = 21, .irq_gpio = 14 }

/*
 * The soft gauges' VBAT -> charge tables, VBAT in uV by percent, copied
 * from each firmware (the table its gauge picks at room temperature for
 * the battery the emulated board reports). Firmware versions of a
 * product share them.
 */
static const BesBoard bes_boards[] = {
    {
        .name = "p67",
        .gnss = { BES_GNSS_UART, 1, 58, 65, .power_status = true },
        .haptic = { TYPE_SIH6889, 2, 0x6b, -1 },
        .desc = "Xiaomi Smart Band 10 Pro",
        .chip = "best1503",
        .product = "miwear.watch.p67cn",
        .imu = { TYPE_BMI270, 0, 13, 29, 0x26 },
        /* 336x480：固件 LCDC 初始化 sub_C225BA4 的层/输出尺寸；TE 接
         * GPIO 47（LCD TE 引脚配置 sub_C0E3DF0 返回 47，经 sub_C232740
         * 配成边沿中断）。 */
        .panel_width = 336,
        .panel_height = 480,
        .lcd_te_gpio = 47,
        /* Zinitix ZTW662（真机日志 chip id 0xE623）。bes_ts_zinitix_setup
         * (sub_C3F84CC) 打开 I2C 总线 5；板级配置 0x2CD0605C = {I2C 地址
         * 0x20, 400kHz, INT pinset 0x1004C (GPIO 76), RESET 0x1404E}。 */
        .touch = { .type = TYPE_ZINITIX_TS, .bus = 5, .addr = 0x20, .irq_gpio = 76, .reset_gpio = 78 },
        /* bes sn110 驱动 nfc_driver_p67_initialize（sub_C713784）：I2C
         * 总线 6、地址 0x28、400kHz，VEN=69、中断(数据就绪)=77。 */
        .nfc = { TYPE_NCI_NFCC, 6, 0x28, 77 },
        .nfc_ven_gpio = 69,
        /* 固件 ID 表 0x2CCD4134 第 1 项（0x2CCD3FE4）：ID c8-f4-c8，
         * 2048+64B 页，128KB 块，512MB。选 512MB 的依据：
         * bes_board_nand_initialize（sub_C20AB44）按容量选分区表，只有
         * 512MB 表的 resource 分区（0x19000 页 = 200MB）装得下
         * vela_resource.bin（romfs 头标 171754096 字节）。 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* charger probe sub_C404878: I2C3 0x07, SC7061 (revision 7 or 4
         * at 0x01) else HP4570; without one the soft gauge is not
         * registered either */
        .charger = { TYPE_SC7061, 3, 0x07, -1 },
        /* soft gauge: VBAT = 4.9 x ch4 (sub_C3DC1B8), VBUS = 6.8824 x ch3
         * (sub_C3DC740) */
        .battery = {
            /* p67: 0x2CD05168 (sub_C3DC460, 11..50 C) */
            .ocv_uv = (const uint32_t[101]) {
                3500100, 3554200, 3605400, 3630600, 3640800, 3645000,
                3650200, 3655600, 3660000, 3665400, 3671800, 3680200,
                3688600, 3695700, 3702200, 3709000, 3715200, 3721100,
                3726100, 3730400, 3735100, 3739700, 3745000, 3750000,
                3754600, 3759600, 3763900, 3768600, 3773200, 3777500,
                3782200, 3786500, 3791200, 3796100, 3800800, 3805800,
                3810400, 3815700, 3821300, 3826500, 3832100, 3838000,
                3844200, 3850100, 3856300, 3862800, 3869600, 3876400,
                3883600, 3891300, 3898800, 3906800, 3915500, 3924500,
                3934400, 3945600, 3957400, 3969800, 3982200, 3994200,
                4006000, 4017800, 4028000, 4039500, 4051000, 4062800,
                4074200, 4086000, 4096200, 4108000, 4120100, 4131900,
                4144000, 4156400, 4168500, 4180900, 4193000, 4205100,
                4217100, 4229600, 4241300, 4253700, 4265200, 4277300,
                4288500, 4302700, 4313600, 4323500, 4333700, 4343900,
                4353200, 4362200, 4371200, 4379600, 4388000, 4395700,
                4403500, 4411200, 4419000, 4428000, 4438500,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 4, .vbat_ratio = 4900,
            .vbus_ch = 3, .vbus_ratio = 6882,
            .pmu_ac_on = true,
        },
        /* 无实体按键 */
    },
    {
        .name = "q66",
        .desc = "Xiaomi Smart Band 11",
        .chip = "best1503",
        .product = "miwear.watch.q66cn",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x26 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        /* 依据为 q66 4.100.155 IDB（4.100.177 实测行为一致）。
         * 212x520：panel_simple 动态识别（DCS 0xDA 读 ID）落空后用
         * panel.ic.DEFAULT，panel_getvideoinfo 日志 xres 212 yres 520；
         * TE 脚 = sub_C0C5B78 返回的 0x41（te_gpio_irq_handler 校验
         * byte_200FB7A8，由 sub_C934DE4 写入）。 */
        .panel_width = 212,
        .panel_height = 520,
        .lcd_te_gpio = 65,
        /* 触摸配置表 0x200812C4（get_touch_cfg sub_C3659B4，32 字节
         * 一项）：cst92xx 0x5A / zinitix 0x20 / sitronix 0x55，均在 mi2c
         * 适配器 3（sub_C6DF2A8(3)；适配器 N = hal I2C N，
         * sub_C35CBC0），400kHz；引脚表 0x200812A0：reset 28、
         * interrupt 27、vcc_en 74。board_hynitron_setup 先试 cst92xx，
         * 只有 I2C 不应答时才转 zinitix，故装 CST92xx。 */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5A, .irq_gpio = 27, .reset_gpio = 28, .hyn92xx = false, .part_no = 0x9217 },
        /* 板号 0（board.binfos "bt"）：board_bsp_product_init 记
         * "not support nfc"，NFC 栈不启动，不装 */
        /* NAND：固件按 512MB 表分区（实测日志 resource first 0
         * nblocks 65536、nand_data first 65536 nblocks 196608），
         * vela_resource.bin（120946688 字节）装入 resource 分区 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* GPADC（adc ioctl sub_C357D7C）：ch2 电池电压，soft_gauge
         * 配置 0x20081324 换算 vbat = 0 + 7.0 * mV，4.0V = 571 mV；ch5
         * 电池 NTC（get_bat_temp_cool sub_C6EF428，表 0x20081370 中
         * 443..457 mV = 25 C）、ch3 第二路 NTC，均取 450 mV。 */
        .gpadc_mv = { [2] = 571, [3] = 450, [4] = 250, [5] = 450 },
        /* charger table off_2CA09A20: SC7061 (0x07 at 0x01), HP4570,
         * SY6105, all on I2C0 0x07 (get_charger_cfg 0x200815BC) */
        .charger = { TYPE_SC7061, 0, 0x07, -1 },
        /* plug detect: "plugin" device's "detect" pin, GPIO 83, low =
         * plugged in (board_plug_in_initialize in sub_C35C370) */
        .battery = {
            /* q66: 0x2008213C (4.100.155, sub_C36582C "xwd": no battery id; 25..45 C) */
            .ocv_uv = (const uint32_t[101]) {
                3451000, 3531000, 3591000, 3637000, 3674000, 3689000,
                3693000, 3697000, 3698000, 3699000, 3700000, 3703000,
                3711000, 3719000, 3724000, 3730000, 3736000, 3743000,
                3748000, 3752000, 3756000, 3760000, 3764000, 3769000,
                3774000, 3779000, 3783000, 3788000, 3793000, 3797000,
                3801000, 3805000, 3808000, 3812000, 3816000, 3820000,
                3823000, 3828000, 3831000, 3836000, 3840000, 3845000,
                3850000, 3855000, 3860000, 3866000, 3871000, 3877000,
                3883000, 3889000, 3896000, 3903000, 3911000, 3919000,
                3928000, 3940000, 3952000, 3964000, 3976000, 3988000,
                3998000, 4008000, 4018000, 4028000, 4039000, 4049000,
                4060000, 4071000, 4082000, 4093000, 4104000, 4115000,
                4127000, 4138000, 4150000, 4162000, 4174000, 4186000,
                4198000, 4210000, 4222000, 4234000, 4246000, 4259000,
                4270000, 4283000, 4294000, 4307000, 4318000, 4329000,
                4340000, 4350000, 4361000, 4371000, 4382000, 4392000,
                4402000, 4412000, 4422000, 4432000, 4442000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .plug_gpio = 83, .plug_active_low = true,
            .pmu_ac_on = true,
        },
        /* 无实体按键 */
    },
    {
        .name = "q66nfc",
        .desc = "Xiaomi Smart Band 11 NFC",
        .chip = "best1503",
        .product = "miwear.watch.q66nfc",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x26 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        .panel_width = 212, .panel_height = 520, .lcd_te_gpio = 65,
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5a,
                   .irq_gpio = 27, .reset_gpio = 28, .part_no = 0x9217 },
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* 4.100.211 reads GPADC4: 101..200 mV = NFC, 201..300 = CN. */
        .gpadc_mv = { [2] = 571, [3] = 450, [4] = 150, [5] = 450 },
        .charger = { TYPE_SC7061, 0, 0x07, -1 },
        .battery = {
            /* q66: 0x2008213C (4.100.155, sub_C36582C "xwd": no battery id; 25..45 C) */
            .ocv_uv = (const uint32_t[101]) {
                3451000, 3531000, 3591000, 3637000, 3674000, 3689000,
                3693000, 3697000, 3698000, 3699000, 3700000, 3703000,
                3711000, 3719000, 3724000, 3730000, 3736000, 3743000,
                3748000, 3752000, 3756000, 3760000, 3764000, 3769000,
                3774000, 3779000, 3783000, 3788000, 3793000, 3797000,
                3801000, 3805000, 3808000, 3812000, 3816000, 3820000,
                3823000, 3828000, 3831000, 3836000, 3840000, 3845000,
                3850000, 3855000, 3860000, 3866000, 3871000, 3877000,
                3883000, 3889000, 3896000, 3903000, 3911000, 3919000,
                3928000, 3940000, 3952000, 3964000, 3976000, 3988000,
                3998000, 4008000, 4018000, 4028000, 4039000, 4049000,
                4060000, 4071000, 4082000, 4093000, 4104000, 4115000,
                4127000, 4138000, 4150000, 4162000, 4174000, 4186000,
                4198000, 4210000, 4222000, 4234000, 4246000, 4259000,
                4270000, 4283000, 4294000, 4307000, 4318000, 4329000,
                4340000, 4350000, 4361000, 4371000, 4382000, 4392000,
                4402000, 4412000, 4422000, 4432000, 4442000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .plug_gpio = 83, .plug_active_low = true,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "n66",
        .desc = "Xiaomi Smart Band 9",
        .chip = "best1503",
        .product = "miwear.watch.n66cn",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x24 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        /* 依据为 n66 3.1.32 IDB。192x490：LCD 识别（rm690b0 / rm690c0 /
         * sh8601z1 读 ID）落空后默认 rm690b0，日志 "rel_screen_w = 192,
         * rel_screen_h = 490"。TE 脚未实测，沿用 GPIO 65；运行中没有
         * "Bad te gpio" 报错。 */
        .panel_width = 192,
        .panel_height = 490,
        /* 实测 SPU DCS 流：CASET 24..215（RASET 0..489），即 192 列的可见区
         * 从 GRAM 第 24 列开始；偏移若取 14 则窗口超出 192 列，画面右移
         * 10 像素并被截掉右侧 */
        .panel_x_offset = 24,
        /* n66 3.1.32 programs the 1-bit image palette at 0x0B00/01. */
        .vglite_shared_clut = true,
        .lcd_te_gpio = 65,
        /* board_tp_initialize（sub_C3AC660）：I2C 3（sub_C1689A8(3)），
         * 先探测 Zinitix @0x20（devid 须为 0xE623），再探测 CST92xx
         * @0x5A；引脚 INT 0x1041B（GPIO 27）、RESET 0x1401C（28）、
         * 供电 0x1404A / 0x1404D。 */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5A, .irq_gpio = 27, .reset_gpio = 28, .hyn92xx = true, .part_no = 0x9220 },
        /* NAND：固件分区 nand_system first 0 nblocks 65536、nand_data
         * first 65536 nblocks 65536（实测日志），/system 是 YAFFS2
         * （emu/mknand.py --profile n66 --system <固件目录>）；固件 ID 表
         * 0xC739F9C 含 c8-f4-c8（512MB，2048+64B 页） */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* 板号 ADC 用 PMU 默认 ch4 816 mV：hw 版本表 0x2C698FC8
         * 701..900 mV = 3（实测 "get_hw_ver: vol=815, hwver=3"）。
         * 无实体按键 */
        /* hp4560x_initialize (sub_C39F92C): I2C0 0x07; plug-in reaches it
         * through the PMU charger interrupt (hp4560x_charger_handler) */
        .charger = { TYPE_HP4560X, 0, 0x07, -1 },
        /* GPADC: ch3 the battery NTC (sub_C166A34, table 0x2C5EF3A8
         * 443..459 mV = 25 C; 0 mV reads 70 C), ch4 the board id strap */
        .gpadc_mv = { [3] = 450, [4] = 400, [5] = 250 },
        /* soft gauge: VBAT = 7.0 x ch2 (sub_C166994); coulomb counting
         * moves its charge by at most 1% a poll, shown x1.055
         * (gauge_detect_worker sub_C1672A0) */
        .battery = {
            /* n66 and o66: 0x2C72F0F8 (sub_C4E3A38, battery id 0 at 25 C) */
            .ocv_uv = (const uint32_t[101]) {
                3478000, 3540000, 3590000, 3631000, 3665000, 3686000,
                3692000, 3697000, 3698000, 3700000, 3701000, 3707000,
                3714000, 3722000, 3727000, 3733000, 3739000, 3745000,
                3750000, 3755000, 3759000, 3762000, 3768000, 3772000,
                3777000, 3783000, 3788000, 3793000, 3799000, 3804000,
                3808000, 3812000, 3816000, 3820000, 3823000, 3828000,
                3832000, 3836000, 3841000, 3845000, 3850000, 3855000,
                3860000, 3866000, 3871000, 3882000, 3889000, 3895000,
                3901000, 3908000, 3916000, 3924000, 3932000, 3941000,
                3952000, 3964000, 3976000, 3989000, 4001000, 4012000,
                4023000, 4033000, 4043000, 4054000, 4064000, 4075000,
                4085000, 4096000, 4108000, 4119000, 4130000, 4142000,
                4153000, 4165000, 4176000, 4189000, 4200000, 4211000,
                4224000, 4235000, 4248000, 4259000, 4283000, 4294000,
                4306000, 4317000, 4328000, 4339000, 4349000, 4360000,
                4370000, 4379000, 4389000, 4398000, 4408000, 4417000,
                4425000, 4435000, 4444000, 4454000, 4464000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "n66nfc",
        .desc = "Xiaomi Smart Band 9 NFC",
        .chip = "best1503",
        .product = "miwear.watch.n66nfc",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x24 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        .panel_width = 192, .panel_height = 490, .panel_x_offset = 24,
        .vglite_shared_clut = true, .lcd_te_gpio = 65,
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5a,
                   .irq_gpio = 27, .reset_gpio = 28, .hyn92xx = true,
                   .part_no = 0x9220 },
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        .charger = { TYPE_HP4560X, 0, 0x07, -1 },
        /* 3.1.35 reads GPADC4: 150..300 mV = NFC, 301..500 = CN. */
        .gpadc_mv = { [3] = 450, [4] = 225, [5] = 250 },
        .battery = {
            /* n66 and o66: 0x2C72F0F8 (sub_C4E3A38, battery id 0 at 25 C) */
            .ocv_uv = (const uint32_t[101]) {
                3478000, 3540000, 3590000, 3631000, 3665000, 3686000,
                3692000, 3697000, 3698000, 3700000, 3701000, 3707000,
                3714000, 3722000, 3727000, 3733000, 3739000, 3745000,
                3750000, 3755000, 3759000, 3762000, 3768000, 3772000,
                3777000, 3783000, 3788000, 3793000, 3799000, 3804000,
                3808000, 3812000, 3816000, 3820000, 3823000, 3828000,
                3832000, 3836000, 3841000, 3845000, 3850000, 3855000,
                3860000, 3866000, 3871000, 3882000, 3889000, 3895000,
                3901000, 3908000, 3916000, 3924000, 3932000, 3941000,
                3952000, 3964000, 3976000, 3989000, 4001000, 4012000,
                4023000, 4033000, 4043000, 4054000, 4064000, 4075000,
                4085000, 4096000, 4108000, 4119000, 4130000, 4142000,
                4153000, 4165000, 4176000, 4189000, 4200000, 4211000,
                4224000, 4235000, 4248000, 4259000, 4283000, 4294000,
                4306000, 4317000, 4328000, 4339000, 4349000, 4360000,
                4370000, 4379000, 4389000, 4398000, 4408000, 4417000,
                4425000, 4435000, 4444000, 4454000, 4464000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "o66",
        .desc = "Xiaomi Smart Band 10",
        .chip = "best1503",
        .product = "miwear.watch.o66cn",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x24 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        /* 依据为 o66 3.1.28 IDB：rm690b0 vtable 0x2c10b9e4 给出 212x520
         * （0xD4 x 0x208）；实测 SPU DCS 流 CASET 24..235（RASET 0..519），
         * 可见区从 GRAM 第 24 列开始。TE 脚未实测，沿用 q66 的 GPIO 65；
         * 运行中没有 "Bad te gpio" 报错 */
        .panel_width = 212,
        .panel_height = 520,
        .panel_x_offset = 24,
        .lcd_te_gpio = 65,
        /* CST9217M @0x5A on I2C3，INT GPIO 27 */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5A, .irq_gpio = 27, .reset_gpio = 28, .hyn92xx = true, .part_no = 0x9220 },
        /* NAND：固件 512MB 表 nand_system first 0 nblocks 65536、nand_data
         * first 65536 nblocks 196608；/system 是 YAFFS2 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* 板载 GPADC：ch2=电池分压(571 mV 对应 4.0V)，ch3/ch5=NTC 测温
         * (450 mV 对应室温 25℃，低过 84 mV 会报 70℃ 触发过温保护) */
        .gpadc_mv = { [2] = 571, [3] = 450, [4] = 400, [5] = 450 },
        /* the Band 9 charger code and tables: hp4560x then sc7061 */
        .charger = { TYPE_HP4560X, 0, 0x07, -1 },
        .battery = {
            /* n66 and o66: 0x2C72F0F8 (sub_C4E3A38, battery id 0 at 25 C) */
            .ocv_uv = (const uint32_t[101]) {
                3478000, 3540000, 3590000, 3631000, 3665000, 3686000,
                3692000, 3697000, 3698000, 3700000, 3701000, 3707000,
                3714000, 3722000, 3727000, 3733000, 3739000, 3745000,
                3750000, 3755000, 3759000, 3762000, 3768000, 3772000,
                3777000, 3783000, 3788000, 3793000, 3799000, 3804000,
                3808000, 3812000, 3816000, 3820000, 3823000, 3828000,
                3832000, 3836000, 3841000, 3845000, 3850000, 3855000,
                3860000, 3866000, 3871000, 3882000, 3889000, 3895000,
                3901000, 3908000, 3916000, 3924000, 3932000, 3941000,
                3952000, 3964000, 3976000, 3989000, 4001000, 4012000,
                4023000, 4033000, 4043000, 4054000, 4064000, 4075000,
                4085000, 4096000, 4108000, 4119000, 4130000, 4142000,
                4153000, 4165000, 4176000, 4189000, 4200000, 4211000,
                4224000, 4235000, 4248000, 4259000, 4283000, 4294000,
                4306000, 4317000, 4328000, 4339000, 4349000, 4360000,
                4370000, 4379000, 4389000, 4398000, 4408000, 4417000,
                4425000, 4435000, 4444000, 4454000, 4464000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "o66nfc",
        .desc = "Xiaomi Smart Band 10 NFC",
        .chip = "best1503",
        .product = "miwear.watch.o66nfc",
        .imu = { TYPE_BMI270, 0, 53, 71, 0x24 },
        .haptic = { TYPE_AW86225, 2, 0x58, -1 },
        .panel_width = 212, .panel_height = 520, .panel_x_offset = 24,
        .lcd_te_gpio = 65,
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 3, .addr = 0x5a,
                   .irq_gpio = 27, .reset_gpio = 28, .hyn92xx = true,
                   .part_no = 0x9220 },
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* 3.1.33 checks the 150..300 mV strap even with a factory record. */
        .gpadc_mv = { [2] = 571, [3] = 450, [4] = 225, [5] = 450 },
        .charger = { TYPE_HP4560X, 0, 0x07, -1 },
        .battery = {
            /* n66 and o66: 0x2C72F0F8 (sub_C4E3A38, battery id 0 at 25 C) */
            .ocv_uv = (const uint32_t[101]) {
                3478000, 3540000, 3590000, 3631000, 3665000, 3686000,
                3692000, 3697000, 3698000, 3700000, 3701000, 3707000,
                3714000, 3722000, 3727000, 3733000, 3739000, 3745000,
                3750000, 3755000, 3759000, 3762000, 3768000, 3772000,
                3777000, 3783000, 3788000, 3793000, 3799000, 3804000,
                3808000, 3812000, 3816000, 3820000, 3823000, 3828000,
                3832000, 3836000, 3841000, 3845000, 3850000, 3855000,
                3860000, 3866000, 3871000, 3882000, 3889000, 3895000,
                3901000, 3908000, 3916000, 3924000, 3932000, 3941000,
                3952000, 3964000, 3976000, 3989000, 4001000, 4012000,
                4023000, 4033000, 4043000, 4054000, 4064000, 4075000,
                4085000, 4096000, 4108000, 4119000, 4130000, 4142000,
                4153000, 4165000, 4176000, 4189000, 4200000, 4211000,
                4224000, 4235000, 4248000, 4259000, 4283000, 4294000,
                4306000, 4317000, 4328000, 4339000, 4349000, 4360000,
                4370000, 4379000, 4389000, 4398000, 4408000, 4417000,
                4425000, 4435000, 4444000, 4454000, 4464000,
            },
            .lookup = BES_OCV_FROM,
            .ui_permille = 1055,
            .vbat_ch = 2, .vbat_ratio = 7000,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "n67",
        .desc = "Xiaomi Smart Band 9 Pro",
        .chip = "best1503",
        .product = "miwear.watch.n67cn",
        .imu = { TYPE_BMI270, 0, 13, 10, 0x26 },
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .panel_width = 336,
        .panel_height = 480,
        .panel_x_offset = 12,
        .lcd_te_gpio = 47,
        /* N67 3.1.190 selects /system/tp/hyn_wxn_firmware.bin.
         * Header at 0x7f54: 6 x 8 channels, 336 x 480, project 4206. */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 5, .addr = 0x5a,
                   .irq_gpio = 76, .reset_gpio = 77, .hyn92xx = true,
                   .part_no = 0x9217, .project_id = 0x4206, .tx = 6, .rx = 8,
                   .fw_version = 0x01000008, .fw_checksum = 0x433959fb },
        /* W1150 light device on I2C5 at 0x48 (sub_C3913A0 w11xx init) */
        .light = { "w1150.als", 5, 0x48, -1 },
        /* NAND：固件表 nand_system first 0 nblocks 57600、nand_data
         * first 57600 nblocks 73472；/system 是 YAFFS2 目录树 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* 未配 GPADC：沿用 n66 的 ch2/ch3/ch5 标定时固件把电池读成 38 mV，判低电量关机 */
        /* charger probe sub_C0C9F18: I2C3 0x07, SY6103X (0x98 at 0x60),
         * then HP4560, then SC7061 (6 at 0x01) */
        .charger = { TYPE_SY6103X, 3, 0x07, -1 },
        /* soft gauge: VBAT = 4.9 x ch4 (sub_C0E3BB0), looked up 50 mV
         * lower while discharging (sub_C154950); VBUS = 6.8824 x ch3
         * (sub_C0E3D00); online comes from the PMU charger interrupt */
        .battery = {
            /* n67: 0x2C5E3670 (3.1.175, sub_C154950; -10..50 C) */
            .ocv_uv = (const uint32_t[101]) {
                3500200, 3557500, 3603000, 3639300, 3658300, 3665100,
                3670000, 3672500, 3675000, 3676800, 3679300, 3685400,
                3693400, 3699600, 3705700, 3711200, 3718000, 3722900,
                3728500, 3732800, 3736500, 3742000, 3746900, 3751200,
                3756800, 3761100, 3766000, 3770300, 3774000, 3778900,
                3782600, 3786900, 3791200, 3795500, 3799200, 3804100,
                3808400, 3813400, 3817700, 3822600, 3827500, 3833000,
                3838600, 3844100, 3849700, 3855200, 3861300, 3867500,
                3874300, 3880400, 3887800, 3894600, 3902600, 3910600,
                3919200, 3928400, 3938900, 3949300, 3961000, 3972100,
                3983800, 3994800, 4005900, 4016400, 4026800, 4037300,
                4048400, 4058800, 4069900, 4081000, 4092600, 4103700,
                4114800, 4126500, 4137500, 4149200, 4160900, 4173200,
                4184900, 4196600, 4208300, 4220000, 4232300, 4244000,
                4255700, 4267300, 4279000, 4289500, 4300600, 4311000,
                4321500, 4331900, 4342400, 4351600, 4360900, 4370700,
                4379300, 4388500, 4397100, 4405800, 4415000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 4, .vbat_ratio = 4900, .load_uv = 50000,
            .vbus_ch = 3, .vbus_ratio = 6882,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "n67gl",
        .desc = "Xiaomi Smart Band 9 Pro Global",
        .chip = "best1503",
        .product = "miwear.watch.n67gl",
        .imu = { TYPE_BMI270, 0, 13, 10, 0x26 },
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        /* 2.1.59: tp/hyn_wxn_firmware.bin, panel header at 0x7f54. */
        .panel_width = 336, .panel_height = 480, .panel_x_offset = 12,
        .lcd_te_gpio = 47,
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 5, .addr = 0x5a,
                   .irq_gpio = 76, .reset_gpio = 77, .hyn92xx = true,
                   .part_no = 0x9217, .project_id = 0x4206, .tx = 6, .rx = 8,
                   .fw_version = 0x01000008, .fw_checksum = 0x433959fb },
        .light = { "w1150.als", 5, 0x48, -1 },
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        .charger = { TYPE_SY6103X, 3, 0x07, -1 },
        .battery = {
            /* n67: 0x2C5E3670 (3.1.175, sub_C154950; -10..50 C) */
            .ocv_uv = (const uint32_t[101]) {
                3500200, 3557500, 3603000, 3639300, 3658300, 3665100,
                3670000, 3672500, 3675000, 3676800, 3679300, 3685400,
                3693400, 3699600, 3705700, 3711200, 3718000, 3722900,
                3728500, 3732800, 3736500, 3742000, 3746900, 3751200,
                3756800, 3761100, 3766000, 3770300, 3774000, 3778900,
                3782600, 3786900, 3791200, 3795500, 3799200, 3804100,
                3808400, 3813400, 3817700, 3822600, 3827500, 3833000,
                3838600, 3844100, 3849700, 3855200, 3861300, 3867500,
                3874300, 3880400, 3887800, 3894600, 3902600, 3910600,
                3919200, 3928400, 3938900, 3949300, 3961000, 3972100,
                3983800, 3994800, 4005900, 4016400, 4026800, 4037300,
                4048400, 4058800, 4069900, 4081000, 4092600, 4103700,
                4114800, 4126500, 4137500, 4149200, 4160900, 4173200,
                4184900, 4196600, 4208300, 4220000, 4232300, 4244000,
                4255700, 4267300, 4279000, 4289500, 4300600, 4311000,
                4321500, 4331900, 4342400, 4351600, 4360900, 4370700,
                4379300, 4388500, 4397100, 4405800, 4415000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 4, .vbat_ratio = 4900, .load_uv = 50000,
            .vbus_ch = 3, .vbus_ratio = 6882,
            .pmu_ac_on = true,
        },
    },
    {
        .name = "o65",
        .crown = { TYPE_MOT5859, 74, 73, 72, 45, .revision = 0x59,
                   .active_low = true, .reverse = true },
        .desc = "REDMI Watch 5",
        .chip = "best1502x",
        .product = "miwear.watch.o65",
        /* SENS UART1, power then reset released after RX DMA setup. */
        .gnss = { BES_GNSS_UART, 1, 59, 42 },
        .imu = { .type = TYPE_BMI270, .bus = 1, .irq_gpio = 27,
                 .chip_id = 0x26 },
        .sensor_i2c = { { TYPE_AK09919C, 3, 0x0e, -1 } },
        .panel_width = 432,
        .panel_height = 514,
        .panel_x_offset = 24,
        .dsi_panel_id = 0x200135,
        .charger = { TYPE_SY6103X, 1, 0x07, -1 },
        .amplifier = { TYPE_FS1818, 0, 0x34, -1 },
        .haptic = { TYPE_AW86225, 1, 0x58, -1 },
        .light = { "w1150.als", 2, 0x48, -1 },
        .touch = { .type = TYPE_ZINITIX_TS, .bus = 2, .addr = 0x20,
                   .irq_gpio = 40, .reset_gpio = 71, .part_no = 0x3501,
                   .reg_version = 0x18 },
        /* o65: GPADC 2 (skin) and 5 (shell) are NTC inputs. Driving
         * either low reports 127 C and causes a thermal shutdown. */
        .gpadc_mv = { [2] = 450, [3] = 816, [5] = 450 },
        .battery = {
            /* p65: the 10 C and up table of sub_C4F71F0 (file offset 0x1AFC48) */
            .ocv_uv = (const uint32_t[101]) {
                3500000, 3573000, 3623000, 3643000, 3653000, 3657000,
                3662000, 3665000, 3669000, 3677000, 3686000, 3693000,
                3700000, 3706000, 3712000, 3717000, 3722000, 3726000,
                3729000, 3734000, 3738000, 3742000, 3746000, 3750000,
                3753000, 3756000, 3761000, 3764000, 3768000, 3772000,
                3775000, 3779000, 3783000, 3788000, 3791000, 3796000,
                3801000, 3806000, 3810000, 3816000, 3821000, 3826000,
                3831000, 3837000, 3843000, 3849000, 3855000, 3862000,
                3868000, 3876000, 3882000, 3891000, 3900000, 3908000,
                3917000, 3928000, 3938000, 3949000, 3960000, 3970000,
                3981000, 3992000, 4002000, 4012000, 4023000, 4034000,
                4044000, 4056000, 4066000, 4077000, 4089000, 4101000,
                4112000, 4124000, 4136000, 4148000, 4160000, 4172000,
                4184000, 4196000, 4208000, 4220000, 4232000, 4244000,
                4255000, 4267000, 4279000, 4289000, 4301000, 4311000,
                4322000, 4331000, 4342000, 4352000, 4362000, 4371000,
                4381000, 4391000, 4402000, 4415000, 4432000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 3, .vbat_ratio = 4900,
            .pmu_ac_on = true,
        },
        /* nand_system 0..0x18fff, nand_data 0x19000..0x3ffff. */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        .lcd_te_gpio = 65,
        .keys = { { "home", Q_KEY_CODE_HOME, 82, false } },
    },
    {
        .name = "p65",
        .desc = "REDMI Watch 6",
        .chip = "best1502p",
        .crown = { .type = TYPE_HX3507D_SPI, .link = BES_CROWN_SPI,
                   .cs = 53, .irq = 72, .active_low = true },
        .product = "miwear.watch.p65",
        /* SENS spi0, rising interrupt. Power at 0x6013bb0 on p65. */
        .gnss = { BES_GNSS_SPI, 0, 40, 60, 13, 57 },
        .cp_flash_offset = 0xd00000, /* audio: sector 0x6800, 512 B */
        /* lcdc log "rel_screen_w = 432, rel_screen_h = 514"; the rm690c0's
         * full-screen CASET is 24..455 */
        .imu = { .type = TYPE_BMI270, .bus = 1, .cs_gpio = 21,
                 .irq_gpio = 71, .chip_id = 0x26 },
        .sensor_i2c = { { TYPE_AK09919C, 1, 0x0e, -1 } },
        .panel_width = 432,
        .panel_height = 514,
        .panel_x_offset = 24,
        /* rm690c0 "vsn p01" (lcd probe sub_C4DE4DC accepts 0x200135/45,
         * 0x200235/45 for rm690c0, 0x3001xx for icna3312) */
        .lcd_reset_gpio = 64,
        .dsi_panel_id = 0x200145,
        /* charger probe sub_C4DE158: I2C0 0x07, SY6103X then SC7061 */
        .charger = { TYPE_SY6103X, 0, 0x07, -1 },
        /* W1150 on I2C5 at 0x48 (sub_C4DEE58 / sub_C4EE348); without it the
         * probe's error path frees a static pointer and asserts */
        .amplifier = { TYPE_FS1818, 1, 0x34, -1 },
        .haptic = { TYPE_AW86225, 4, 0x58, -1 },
        .light = { "w1150.als", 5, 0x48, -1 },
        /* touch (sub_C4DE8BC): Zinitix on I2C5 at 0x20, interrupt pin
         * 0x10C4C = GPIO 76, reset 0x1404D = GPIO 77; Hynitron fallback.
         * Hardware id and register version as in the driver's bundled
         * image (0x3C16DD64: 0x4502, fw 9.0, reg 0xD2), else it reflashes
         * the controller for 25 s on every boot */
        .touch = { .type = TYPE_ZINITIX_TS, .bus = 5, .addr = 0x20, .irq_gpio = 76, .reset_gpio = 77, .hyn92xx = false, .part_no = 0x4502, .reg_version = 0xD2 },
        /* GPADC, read through /dev/adc by the battery driver: ch2 skin
         * NTC (sub_C4F6F90), ch3 shell NTC (sub_C4F6D98), both 100k
         * against a 200k pull-up to 1.8 V (table 0x3C17F730), so 600 mV =
         * 25 C (0 mV reads 126 C: shutdown "temperature too high");
         * ch4 VBUS / 6 (sub_C4F72D8, 4.0..5.5 V = plugged in), left at 0;
         * ch6 VBAT / 5 (sub_C4F70F0, boot shuts down below 3300 mV):
         * 800 mV = 4.0 V */
        .gpadc_mv = { [2] = 600, [3] = 600, [6] = 800 },
        /* soft gauge sub_C4F5C88: VBAT = 5 x ch6, VBUS = 6 x ch4 */
        .battery = {
            /* p65: the 10 C and up table of sub_C4F71F0 (file offset 0x1AFC48) */
            .ocv_uv = (const uint32_t[101]) {
                3500000, 3573000, 3623000, 3643000, 3653000, 3657000,
                3662000, 3665000, 3669000, 3677000, 3686000, 3693000,
                3700000, 3706000, 3712000, 3717000, 3722000, 3726000,
                3729000, 3734000, 3738000, 3742000, 3746000, 3750000,
                3753000, 3756000, 3761000, 3764000, 3768000, 3772000,
                3775000, 3779000, 3783000, 3788000, 3791000, 3796000,
                3801000, 3806000, 3810000, 3816000, 3821000, 3826000,
                3831000, 3837000, 3843000, 3849000, 3855000, 3862000,
                3868000, 3876000, 3882000, 3891000, 3900000, 3908000,
                3917000, 3928000, 3938000, 3949000, 3960000, 3970000,
                3981000, 3992000, 4002000, 4012000, 4023000, 4034000,
                4044000, 4056000, 4066000, 4077000, 4089000, 4101000,
                4112000, 4124000, 4136000, 4148000, 4160000, 4172000,
                4184000, 4196000, 4208000, 4220000, 4232000, 4244000,
                4255000, 4267000, 4279000, 4289000, 4301000, 4311000,
                4322000, 4331000, 4342000, 4352000, 4362000, 4371000,
                4381000, 4391000, 4402000, 4415000, 4432000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 6, .vbat_ratio = 5000,
            .vbus_ch = 4, .vbus_ratio = 6000,
            .pmu_ac_on = true,
        },
        /* NAND：固件分区表（512MB 档）resource first 0 nblocks 112640、
         * nand_data first 112640 nblocks 149504 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        /* TE: hal_dsi_te_gpio_irq_handler pin (0x3C48EA0E at run time) */
        .lcd_te_gpio = 65,
        /* board_button table 0x3C2B4D40: button 0 GPIO 59 (active low),
         * button 1 "pin 82" = the PMU power key (best1503.c) */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 59, true },
            { "down", Q_KEY_CODE_PGDN, 82, false },
        },
    },
    {
        .name = "p65gl",
        .desc = "REDMI Watch 6 Global",
        .chip = "best1502p",
        .crown = { .type = TYPE_HX3507D_SPI, .link = BES_CROWN_SPI,
                   .cs = 53, .irq = 72, .active_low = true },
        .product = "miwear.watch.p65gl",
        /* SENS spi0, rising interrupt. Power at 0x6013bb0 on p65. */
        .gnss = { BES_GNSS_SPI, 0, 40, 60, 13, 57 },
        .cp_flash_offset = 0xd00000, /* audio: sector 0x6800, 512 B */
        /* 3.200.085 selects M2523W1 for codes 2/3 (GPIO 43 high). */
        .id_gpio = 43,
        .imu = { .type = TYPE_BMI270, .bus = 1, .cs_gpio = 21,
                 .irq_gpio = 71, .chip_id = 0x26 },
        .sensor_i2c = { { TYPE_AK09919C, 1, 0x0e, -1 } },
        .panel_width = 432, .panel_height = 514, .panel_x_offset = 24,
        .lcd_reset_gpio = 64,
        .dsi_panel_id = 0x200145, .lcd_te_gpio = 65,
        .charger = { TYPE_SY6103X, 0, 0x07, -1 },
        .amplifier = { TYPE_FS1818, 1, 0x34, -1 },
        .haptic = { TYPE_AW86225, 4, 0x58, -1 },
        .light = { "w1150.als", 5, 0x48, -1 },
        .touch = { .type = TYPE_ZINITIX_TS, .bus = 5, .addr = 0x20,
                   .irq_gpio = 76, .reset_gpio = 77,
                   .part_no = 0x4502, .reg_version = 0xd2 },
        .gpadc_mv = { [2] = 600, [3] = 600, [6] = 800 },
        .battery = {
            /* p65: the 10 C and up table of sub_C4F71F0 (file offset 0x1AFC48) */
            .ocv_uv = (const uint32_t[101]) {
                3500000, 3573000, 3623000, 3643000, 3653000, 3657000,
                3662000, 3665000, 3669000, 3677000, 3686000, 3693000,
                3700000, 3706000, 3712000, 3717000, 3722000, 3726000,
                3729000, 3734000, 3738000, 3742000, 3746000, 3750000,
                3753000, 3756000, 3761000, 3764000, 3768000, 3772000,
                3775000, 3779000, 3783000, 3788000, 3791000, 3796000,
                3801000, 3806000, 3810000, 3816000, 3821000, 3826000,
                3831000, 3837000, 3843000, 3849000, 3855000, 3862000,
                3868000, 3876000, 3882000, 3891000, 3900000, 3908000,
                3917000, 3928000, 3938000, 3949000, 3960000, 3970000,
                3981000, 3992000, 4002000, 4012000, 4023000, 4034000,
                4044000, 4056000, 4066000, 4077000, 4089000, 4101000,
                4112000, 4124000, 4136000, 4148000, 4160000, 4172000,
                4184000, 4196000, 4208000, 4220000, 4232000, 4244000,
                4255000, 4267000, 4279000, 4289000, 4301000, 4311000,
                4322000, 4331000, 4342000, 4352000, 4362000, 4371000,
                4381000, 4391000, 4402000, 4415000, 4432000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 6, .vbat_ratio = 5000,
            .vbus_ch = 4, .vbus_ratio = 6000,
            .pmu_ac_on = true,
        },
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        .keys = {
            { "home", Q_KEY_CODE_HOME, 59, true },
            { "down", Q_KEY_CODE_PGDN, 82, false },
        },
    },
    {
        .name = "q65",
        .desc = "REDMI Watch 7",
        .chip = "best1502p",
        .product = "miwear.watch.q65",
        .panel_width = 432,
        .panel_height = 514,
        .panel_x_offset = 24,
        /* rm690c0_tm panel ID (DA=0x45, DB=0x02, DC=0x20) */
        .dsi_panel_id = 0x200245,
        /* charger probe: SC7061 on I2C0 at 0x07 (fallback HP4570) */
        .charger = { TYPE_SC7061, 0, 0x07, -1 },
        /* W1150 on I2C5 at 0x48 */
        .light = { "w1150.als", 5, 0x48, -1 },
        /* touch: Hynitron CST9317 on I2C5 at 0x5A, interrupt GPIO 76 (0x4C), reset GPIO 77 */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 5, .addr = 0x5A, .irq_gpio = 76, .reset_gpio = 77, .hyn92xx = false, .part_no = 0x9317 },
        /* GPADC: ch2 skin NTC, ch3 shell NTC (600 mV = 25 C), ch6 VBAT / 5 (800 mV = 4.0 V) */
        .gpadc_mv = { [2] = 600, [3] = 600, [6] = 800 },
        .battery = {
            /* q65: the 10 C and up table of sub_C4FA4DC (file offset 0x1A26CC) */
            .ocv_uv = (const uint32_t[101]) {
                3500000, 3573000, 3623000, 3643000, 3653000, 3657000,
                3662000, 3665000, 3669000, 3677000, 3686000, 3693000,
                3700000, 3706000, 3712000, 3717000, 3722000, 3726000,
                3729000, 3734000, 3738000, 3742000, 3746000, 3750000,
                3753000, 3756000, 3761000, 3764000, 3768000, 3772000,
                3775000, 3779000, 3783000, 3788000, 3791000, 3796000,
                3801000, 3806000, 3810000, 3816000, 3821000, 3826000,
                3831000, 3837000, 3843000, 3849000, 3855000, 3862000,
                3868000, 3876000, 3882000, 3891000, 3900000, 3908000,
                3917000, 3928000, 3938000, 3949000, 3960000, 3970000,
                3981000, 3992000, 4002000, 4012000, 4023000, 4034000,
                4044000, 4056000, 4066000, 4077000, 4089000, 4101000,
                4112000, 4124000, 4136000, 4148000, 4160000, 4172000,
                4184000, 4196000, 4208000, 4220000, 4232000, 4244000,
                4255000, 4267000, 4279000, 4289000, 4301000, 4311000,
                4322000, 4416000, 4426000, 4437000, 4447000, 4458000,
                4468000, 4479000, 4489000, 4500000, 4510000,
            },
            .lookup = BES_OCV_UP_TO,
            .vbat_ch = 6, .vbat_ratio = 5000,
            .vbus_ch = 4, .vbus_ratio = 6000,
            .pmu_ac_on = true,
        },
        /* NAND: 512MB, resource first 0 nblocks 120320 */
        .nand_id = 0xC8F4C8,
        .nand_page_size = 2048,
        .nand_oob_size = 64,
        .nand_pages_per_block = 64,
        .nand_blocks = 4096,
        .lcd_te_gpio = 65,
        /* board_button: button 0 GPIO 59 (active low), button 1 pin 83 = PMU power key */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 59, true },
            { "down", Q_KEY_CODE_PGDN, 83, false },
        },
    },
    /* S3/S4. N62 AP+0x311a64 and O62 AP+0x3b153e: NCI at I2C0,
     * IRQ 59, VEN in the PMU bank. SN100/110/220 revisions from the
     * respective vendor/nfc images. The CST9220 assembly on O62 uses
     * I2C1 and IRQ 36 (AP+0x45d1c); panel IDs and revisions from
     * vendor/touch/hyn_*_fw.bin+0x7f54..0x7f6f. */
    /*
     * DCS 2a gives the actual visible GRAM columns. N62/Sport:
     * 6..471, O62: 0..465, O63: 8..473. On O63 SENS 0x61d556
     * uses GPADC4 for battery ID (0x689ec0: 220..260 mV, open >= 800).
     */
    {
        .name = "n62", .desc = "Xiaomi Watch S3",
        .chip = "best1600", .product = "mijia.watch.n62",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106a,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            { "icp10125", 1, 0x63, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = { .type = TYPE_TMA525_TS, .bus = 1, .addr = 0x24,
                   .irq_gpio = 36, .reset_gpio = 137 },
    },
    {
        .name = "n62lte", .desc = "Xiaomi Watch S3 eSIM",
        .chip = "best1600", .product = "mijia.watch.n62lte",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106a,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            { "icp10125", 1, 0x63, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = { .type = TYPE_TMA525_TS, .bus = 1, .addr = 0x24,
                   .irq_gpio = 36, .reset_gpio = 137 },
    },
    {
        .name = "n62w", .desc = "Xiaomi Watch S3 Global",
        .chip = "best1600", .product = "mijia.watch.n62w",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106a,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            { "icp10125", 1, 0x63, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = { .type = TYPE_TMA525_TS, .bus = 1, .addr = 0x24,
                   .irq_gpio = 36, .reset_gpio = 137 },
    },
    {
        .name = "n62car", .desc = "Xiaomi Watch S3 SU7 (N62CAR)",
        .chip = "best1600", .product = "mijia.watch.n62car",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106a,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            { "icp10125", 1, 0x63, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = { .type = TYPE_TMA525_TS, .bus = 1, .addr = 0x24,
                   .irq_gpio = 36, .reset_gpio = 137 },
    },
    {
        .name = "n62cg", .desc = "Xiaomi Watch S3 SU7 (N62CG)",
        .chip = "best1600", .product = "mijia.watch.n62cg",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106a,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            { "icp10125", 1, 0x63, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = { .type = TYPE_TMA525_TS, .bus = 1, .addr = 0x24,
                   .irq_gpio = 36, .reset_gpio = 137 },
    },
    {
        .name = "n62s", .desc = "Xiaomi Watch S4 Sport",
        /* SENS 0x6118c2: OTS interrupt 1, address 0x75. */
        .crown = { .type = TYPE_PAT9126, .link = BES_CROWN_I2C,
                   .bus = 4, .addr = 0x75, .irq = 1,
                   .active_low = true, .reverse = true },
        .chip = "best1600", .product = "mijia.watch.n62s",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 6,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 1, .nfc_fw_version = 0x106e,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 4, 0x0e, -1 },
            /* MSPC500. SENS 0x611e1a accepts 0x0e or 0x11. */
            { TYPE_MSPC120, 1, 0x64, -1, .part_no = 0x0e },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        /* N62S AP+0x7088ae: three key records. */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
            { "sport", Q_KEY_CODE_PGUP, 116, true },
        },
        .touch = {
            .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
            .irq_gpio = 36, .reset_gpio = 137, .part_no = 0x9220,
            .project_id = 0x3204, .tx = 9, .rx = 9,
            .fw_version = 0x010b0000, .fw_checksum = 0xe1538c7c,
        },
    },
    {
        .name = "o62", .desc = "Xiaomi Watch S4",
        .chip = "best1600", .product = "mijia.watch.o62",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 0,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 3, .nfc_fw_version = 0x14c1,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 1, 0x0e, -1 },
            { TYPE_MSPC120, 1, 0x64, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = {
            .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
            .irq_gpio = 36, .reset_gpio = 137, .part_no = 0x9220,
            .project_id = 0x320a, .tx = 9, .rx = 9,
            .fw_version = 0x01080000, .fw_checksum = 0xa58da5a6,
        },
    },
    {
        .name = "o62gl", .desc = "Xiaomi Watch S4 Global",
        .chip = "best1600", .product = "mijia.watch.o62gl",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 0,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 3, .nfc_fw_version = 0x14c1,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 1, 0x0e, -1 },
            { TYPE_MSPC120, 1, 0x64, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = {
            .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
            .irq_gpio = 36, .reset_gpio = 137, .part_no = 0x9220,
            .project_id = 0x320a, .tx = 9, .rx = 9,
            .fw_version = 0x01080000, .fw_checksum = 0xa58da5a6,
        },
    },
    {
        .name = "o62lte", .desc = "Xiaomi Watch S4 eSIM",
        .chip = "best1600", .product = "mijia.watch.o62lte",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 0,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 3, .nfc_fw_version = 0x14c1,
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "ltr308", 1, 0x53, -1 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 1, 0x0e, -1 },
            { TYPE_MSPC120, 1, 0x64, -1 },
        },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { 900, 450, 900, 900, 250, 450, 450 },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = {
            .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
            .irq_gpio = 36, .reset_gpio = 137, .part_no = 0x9220,
            .project_id = 0x320a, .tx = 9, .rx = 9,
            .fw_version = 0x01080000, .fw_checksum = 0xa58da5a6,
        },
    },
    {
        .name = "o63", .desc = "Xiaomi Watch S4 41mm",
        .chip = "best1600", .product = "miwear.watch.o63",
        .gnss = { BES_GNSS_SPI, 0, 98, 98, 13, 3, true },
        .panel_width = 466, .panel_height = 466, .panel_x_offset = 8,
        .lcd_te_gpio = 47, .icna = true,
        .nfc = { TYPE_NCI_NFCC, 0, 0x28, 59 }, .nfc_ven_gpio = 104,
        .nfc_rom_version = 3, .nfc_fw_version = 0x14c1,
        /* HX322W: AP checks register 0 both before and after driver init. */
        .haptic = { TYPE_AW86225, 0, 0x58, -1 },
        .light = { "hx322x", 1, 0x2b, -1, .part_no = 0x73 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .imu = { .type = TYPE_BMI270, .bus = 0, .irq_gpio = 12 },
        .optical = SENS_GH3020,
        .sensor_i2c = {
            { TYPE_AK09919C, 1, 0x0e, -1 },
            { TYPE_MSPC120, 1, 0x64, -1 },
        },
        .battery = { .pmu_ac_on = true },
        /* O63 SENS 3.100.032 selects pack 1 at 270..470 mV on ADC4.
         * The 220..260 mV strap selects pack 0 (charge inhibited). */
        .gpadc_mv = { 900, 450, 900, 900, 370, 450, 450 },
        .charger = { TYPE_DA9168, 0, 0x68, -1 },
        /* O63 AP 0x2c204b7c: CS 33, IRQ 17 and ID 35:02. */
        .crown = { TYPE_HX3507D, 33, 32, 34, 17,
                   .revision = 2, .active_low = true },
        /* O63 3.100.032 hyn_worker_process swaps electrode axes. */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 117, true },
            { "down", Q_KEY_CODE_PGDN, 118, true },
        },
        .touch = {
            .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
            .irq_gpio = 36, .reset_gpio = 137, .part_no = 0x9220,
            .project_id = 0x320a, .tx = 9, .rx = 9,
            .fw_version = 0x01040000, .fw_checksum = 0x89716cdf,
            .swap_xy = true,
        },
    },
    {
        .name = "q63",
        .haptic = { TYPE_SIH6889, 1, 0x6b, -1 },
        /* BTH 0x0c0880c2: HX3510M on I2C3, ID 35:22, interrupt P5_5. */
        .crown = { .type = TYPE_HX3510M, .link = BES_CROWN_I2C,
                   .bus = 3, .addr = 0x32, .irq = 45,
                   .active_low = true, .reverse = true },
        /* BTH 0x2c289c88: UART2, power via remote GPIO, local reset. */
        .gnss = { BES_GNSS_UART, 2, 141, 94 },
        .desc = "Xiaomi Watch S5 (best1700)",
        .chip = "best1700",
        .product = "miwear.watch.q63",
        /* rm6d031 圆形 AMOLED，DSI 命令模式：AP 日志 "DSI0 init:
         * width:466"、"lcdc_periphconfig: rel_screen_w = 466,
         * rel_screen_h = 466"（实测）；TE 固定接 GPIO 47，由
         * best1700.c 直接连线，不经此处的 lcd_te_gpio */
        .panel_width = 466,
        .panel_height = 466,
        .lcd_te_gpio = -1,
        /* Raydium RM6D03x：挂载在 AP I2C0 (0x40006000)，从机地址 0x39，
         * 中断 GPIO 73（实测 AP 日志与驱动反汇编） */
        .touch = { .type = TYPE_RAYDIUM_TS, .bus = 0, .addr = 0x39, .irq_gpio = 73, .reset_gpio = -1 },
        /* NXP SN110，同 p67 的 bes sn110 驱动与固件文件
         * NXP_01_10_6E.bin：board_sn110_initialize（0x1088DA68，由
         * 0x10878E20 以总线 4 调用）配 I2C 4（0x40077000）地址 0x28、
         * 400kHz，中断(数据就绪)=90，VEN=91（另有 DWL_REQ=89、电源=70，
         * 模型不需要）。没有它 miwear 主线程在支付宝 eSE 开通道上等
         * 两个 20 秒超时才画出第一页。 */
        .nfc = { TYPE_NCI_NFCC, 4, 0x28, 90 },
        /* CW2215：AP 电池驱动 board_cw2215_initialize 在 I2C 3
         * （0x40076000）地址 0x64 读芯片 ID（实测 I2C 访问） */
        .gauge = { TYPE_CW2215, 3, 0x64, -1 },
        /* SGM41551 charger: board_charger_ic_initialize on I2C3 0x6B
         * (probed chip id 0 at 0x38); plug detect driven through the PMU's
         * AC_ON (hal_gpio 163) */
        .charger = { TYPE_SGM41551, 3, 0x6B, -1 },
        .battery = { .pmu_ac_on = true },
        /* sensor bes_switch_setup (0x0c09af0c): bus 2, address 0x18.
         * Its bus number matches the BTH hal_i2c controller ID. */
        .sensor_i2c = {
            { TYPE_SGM25062, 2, 0x18, -1 },
            /* 4.101.020 sensor: AKM ID 48 0e and SPL16 ID 10 on BTH
             * I2C1. The latter uses DPS310 calibration and data registers. */
            { TYPE_AK09919C, 1, 0x0e, -1 },
            { "dps310", 1, 0x77, -1 },
        },
        /* BTH SPI1, 0x50011000. CS P10_5, rising edge on P10_0.
         * 0x0c083efc checks WHO_AM_I for 0x60. */
        .imu = { TYPE_ICM42607P, 2, 85, 80 },
        .optical = { "gh3020", 1, 57, 81 },
        .light = { "hx322x", 0, 0x2b, -1 },
        .nfc_ven_gpio = 91,
        /* 协议栈只接受与自带固件 NXP_01_10_6E.bin 相同的 ROM 01 / 固件
         * 10.6E（sub_10EE2380：ROM 版本须为 1、固件主版本须为 0x10，否则
         * NFA_Enable 报 0xF0 "Unexpected firmware"；文件首帧 c0 00 6e 10
         * 即 6E/10）；ROM 低半字节 1 也是探测表 NXP 项的匹配值。 */
        .nfc_rom_version = 0x01,
        .nfc_fw_version = 0x106E,
        /* 两个侧键接 PMU GPIO，按下接地：AP 板级按键初始化
         * sub_1081D65C 的按键表（PSRAM 0x185F0C0C，8 字节一项：键号、
         * 引脚、iomux 配置、有效电平 0）= {键 2: 114, 键 1: 113}。
         * 实测（miwear 输入管理器日志 btn_queue_cb）：114 是 HOME（表冠），
         * 113 是 DOWN。宿主键 Home / Page Down。 */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 114, true },
            { "down", Q_KEY_CODE_PGDN, 113, true },
        },
    },
    {
        .name = "q64gl",
        .desc = "Xiaomi Watch Q64 (Q64GL)",
        .chip = "best1700",
        .product = "miwear.watch.q64gl",
        /* User-selected QEMU/Mirage preview canvas only: this does not
         * establish the firmware's unobserved fallback or physical panel. */
        .panel_width = 408,
        .panel_height = 480,
        .panel_x_offset = 0,
        .panel_y_offset = 0,
        .lcd_te_gpio = -1,
        .dsi_panel_id = 0x100154,
        .touch = { .type = TYPE_RAYDIUM_TS, .bus = 0, .addr = 0x39,
                   .irq_gpio = 75, .reset_gpio = -1,
                   .fw_version = 0x070E4100 },
        .gauge = { TYPE_CW2215, 3, 0x64, -1 },
        .charger = { TYPE_SGM41551, 3, 0x6B, -1 },
        .battery = { .pmu_ac_on = true },
        .gpadc_mv = { [2] = 250, [3] = 250, [5] = 250, [6] = 800 },
        /* Only the crown key is wired to PMU GPIO 114 (HOME). */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 114, true },
        },
    },
    {
        .name = "p62",
        .desc = "Xiaomi Watch S5 46mm",
        .chip = "best1700",
        .product = "miwear.watch.p62",
        .panel_width = 480,
        .panel_height = 480,
        .dsi_panel_id = 0x200135,
        .lcd_te_gpio = 84,
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5A,
                   .irq_gpio = 86, .reset_gpio = 47, .part_no = 0x9217 },
        .light = { "hx322x", 1, 0x2b, -1 },
        .nfc = { TYPE_NCI_NFCC, 4, 0x28, 90 },
        .nfc_ven_gpio = 91,
        .nfc_rom_version = 0x01,
        .nfc_fw_version = 0x106E,
        /* BMI270, 8-bit transactions on BTH 0x50010000, CS P1_1. */
        .imu = { TYPE_BMI270, 1, 9, 16 },
        .optical = { "gh3020", 2, 21, 88 },
        /* BTH GPIO P0_1..3 switches SDIO to input after eight clocks. */
        .crown = { TYPE_HX3507D, 1, 2, 3, 89 },
        .sensor_i2c = {
            { TYPE_AK09919C, 0, 0x0e, -1 },
            /* SPL06: ID, mode, raw samples and compensation registers
             * follow the same protocol as the DPS310. */
            { "dps310", 0, 0x77, -1 },
            { TYPE_AW86225, 1, 0x58, -1 },
        },
        /* Supply the two NTCs (AP reads 0x59/0x5A) at 25 C. */
        .gpadc_mv = { [3] = 450, [4] = 450 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        /* SC89620. The AP probes register 0x38 for 0x58 on I2C0.
         * It shares the SGM41551 charge state and VBUS registers. */
        .charger = { .type = TYPE_SGM41551, .bus = 0, .addr = 0x6B,
                     .irq_gpio = -1, .part_no = 0x58 },
        .battery = { .pmu_ac_on = true },
        /* p62 4.103.055 button_key_irq, table at 0x182C3672. */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 76, true },
            { "down", Q_KEY_CODE_PGDN, 164, true },
        },
    },
    {
        .name = "p62lte",
        .desc = "Xiaomi Watch S5 46mm eSIM",
        .chip = "best1700",
        .product = "miwear.watch.p62lte",
        .panel_width = 480, .panel_height = 480,
        .dsi_panel_id = 0x200135, .lcd_te_gpio = 84,
        /* 4.113.071: modem_en and modem_pbint GPIOs 0x6c and 0x50. */
        .modem = { .enable = 108, .pbint = 80 },
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5a,
                   .irq_gpio = 86, .reset_gpio = 47, .part_no = 0x9217 },
        .light = { "hx322x", 1, 0x2b, -1 },
        .nfc = { TYPE_NCI_NFCC, 4, 0x28, 90 },
        .nfc_ven_gpio = 91, .nfc_rom_version = 1, .nfc_fw_version = 0x106e,
        .imu = { TYPE_BMI270, 1, 9, 16 },
        .optical = { "gh3020", 2, 21, 88 },
        .crown = { TYPE_HX3507D, 1, 2, 3, 89 },
        .sensor_i2c = {
            { TYPE_AK09919C, 0, 0x0e, -1 },
            { "dps310", 0, 0x77, -1 },
            { TYPE_AW86225, 1, 0x58, -1 },
        },
        .gpadc_mv = { [3] = 450, [4] = 450 },
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        .charger = { .type = TYPE_SGM41551, .bus = 0, .addr = 0x6b,
                     .irq_gpio = -1, .part_no = 0x58 },
        .battery = { .pmu_ac_on = true },
        .keys = {
            { "home", Q_KEY_CODE_HOME, 76, true },
            { "down", Q_KEY_CODE_PGDN, 164, true },
        },
    },
    {
        .name = "r62",
        .desc = "Xiaomi Watch S6 46mm (best1700)",
        .chip = "best1700",
        .product = "miwear.watch.r62",
        /* 480x480 circular AMOLED (panel.ic.RM690F0_480: DCS 0x04 = 62 01 10);
         * TE GPIO = 84 (P10_4, sub_10DC4BA8 / hal_iomux_get_dsi_te_pin,
         * enabled by board TE IRQ handler sub_10C32450; 27 in sub_10DEDE74
         * is the LCDC NVIC IRQn) */
        .panel_width = 480,
        .panel_height = 480,
        .dsi_panel_id = 0x100162,
        .lcd_te_gpio = 84,
        /* Hynitron CST9217 (cst92xx driver, hyn92xx=false) on AP I2C1 @0x5A,
         * IRQ GPIO 86, RESET GPIO 47 (board_hynitron_setup in sub_10C40840) */
        .touch = { .type = TYPE_HYNITRON_TS, .bus = 1, .addr = 0x5A, .irq_gpio = 86, .reset_gpio = 47, .hyn92xx = false, .part_no = 0x9217 },
        /* NXP SN220TU on AP I2C4 @0x28, IRQ GPIO 82, VEN PMU GPIO 150,
         * bundled firmware /vendor/nfc/sn220tu.cesfwu (03 14 C1 ...) */
        .nfc = { TYPE_NCI_NFCC, 4, 0x28, 82 },
        .nfc_ven_gpio = 150,
        .nfc_rom_version = 0x03,
        .nfc_fw_version = 0x14C1,
        /* CW2218 fuel gauge (CW221x register map) on AP I2C0 @0x64 */
        .gauge = { TYPE_CW2215, 0, 0x64, -1 },
        /* SGM41551 charger on AP I2C0 @0x6B; plug detect via PMU AC_ON (163) */
        .charger = { TYPE_SGM41551, 0, 0x6B, -1 },
        .battery = { .pmu_ac_on = true },
        /* Buttons (sub_10BD2418): GPIO 76 active-low, PMU GPIO 164 active-low */
        .keys = {
            { "home", Q_KEY_CODE_HOME, 76, true },
            { "down", Q_KEY_CODE_PGDN, 164, true },
        },
    },
};

/* machine-level facts of each chip (the SoCs register their code later) */
static const struct {
    const char *chip;
    const char *desc;
    const char *cpu_type;
} bes_chips[] = {
    { "best1503", "BEST1503 / BES2700iMP (Cortex-M33)",
      ARM_CPU_TYPE_NAME("cortex-m33") },
    { "best1600", "BEST1600 (Cortex-M55)",
      ARM_CPU_TYPE_NAME("cortex-m55") },
    { "best1700", "BEST1700 (Cortex-M55)",
      ARM_CPU_TYPE_NAME("cortex-m55") },
    { "best1502x", "BEST1502X (Cortex-M33)",
      ARM_CPU_TYPE_NAME("cortex-m33") },
    { "best1502p", "BEST1502P (Cortex-M33)",
      ARM_CPU_TYPE_NAME("cortex-m33") },
};

static GSList *bes_socs;

void bes_soc_register(const BesSoc *soc)
{
    bes_socs = g_slist_append(bes_socs, (gpointer)soc);
}

static const BesSoc *bes_soc_find(const char *chip)
{
    GSList *l;

    for (l = bes_socs; l; l = l->next) {
        const BesSoc *soc = l->data;

        if (g_str_equal(soc->chip, chip)) {
            return soc;
        }
    }
    return NULL;
}

static void bes_board_list(void)
{
    int i;

    printf("Board profiles (profile=<name>):\n");
    for (i = 0; i < ARRAY_SIZE(bes_boards); i++) {
        printf("  %-8s %-9s %s (firmware %s)\n",
               bes_boards[i].name, bes_boards[i].chip, bes_boards[i].desc,
               bes_boards[i].product);
    }
}

/* the board named by profile=, or the one whose product the firmware is */
static const BesBoard *bes_board_resolve(const char *profile,
                                         const BesImage *img,
                                         const char *chip, Error **errp)
{
    const BesBoard *found = NULL;
    int i, matches = 0;

    if (profile) {
        for (i = 0; i < ARRAY_SIZE(bes_boards); i++) {
            if (g_str_equal(bes_boards[i].name, profile)) {
                found = &bes_boards[i];
            }
        }
        if (!found) {
            error_setg(errp, "unknown board profile '%s' "
                       "(profile=help lists them)", profile);
        } else if (!g_str_equal(found->chip, chip)) {
            error_setg(errp, "board profile '%s' is a %s board, the "
                       "firmware is for %s", profile, found->chip, chip);
            found = NULL;
        }
        return found;
    }

    /*
     * A firmware also names products it is compatible with (q66 lists two
     * o66 codes in its model table), so the board is the product the
     * image names most often; a tie is ambiguous.
     */
    unsigned best = 0;

    for (i = 0; i < ARRAY_SIZE(bes_boards); i++) {
        unsigned n;

        if (!g_str_equal(bes_boards[i].chip, chip)) {
            continue;
        }
        n = bes_image_count(img, bes_boards[i].product);
        if (n > best) {
            found = &bes_boards[i];
            best = n;
            matches = 1;
        } else if (n && n == best) {
            matches++;
        }
    }
    if (matches == 1) {
        return found;
    }
    error_setg(errp, "%s %s firmware; pick a board with profile=<name> "
               "(profile=help lists them)",
               matches ? "several board profiles match this" :
                         "no board profile matches this", chip);
    return NULL;
}

void bes_connect_output(DeviceState *gpio, int gpio_count,
                        DeviceState *pmu, int pmu_base, int pin, qemu_irq sink)
{
    if (pin >= 0 && pin < gpio_count) {
        qdev_connect_gpio_out(gpio, pin, sink);
    } else if (pmu && pin >= pmu_base &&
               pin - pmu_base < BES_ISPI_PMU_GPIOS) {
        qdev_connect_gpio_out_named(pmu, "pmu-gpio-out", pin - pmu_base, sink);
    }
}

static void bes_haptic_status(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    QDict *d = qdict_new();
    QObject *out = QOBJECT(d);

    ram_haptic_status(BES_MACHINE(obj)->haptic, d);
    visit_type_any(v, name, &out, errp);
    qobject_unref(out);
}

static void bes_register_haptic(BesMachineState *bms, I2CSlave *dev)
{
    bms->haptic = OBJECT(dev);
    object_property_add(OBJECT(bms), "haptic-status", "any",
                        bes_haptic_status, NULL, NULL, NULL);
}

static I2CSlave *bes_add_sensor(I2CBus *bus, const BesBoardI2C *chip)
{
    I2CSlave *dev = i2c_slave_new(chip->type, chip->addr);

    if (chip->part_no) {
        qdev_prop_set_uint8(DEVICE(dev), "chip-id", chip->part_no);
    }
    i2c_slave_realize_and_unref(dev, bus, &error_fatal);
    return dev;
}

static void bes_connect_crown(BesMachineState *bms, DeviceState *gpio,
                              DeviceState *touch)
{
    const BesBoard *board = bms->board;
    qemu_irq irq = qdev_get_gpio_in(gpio, board->crown.irq);
    DeviceState *ots = bms->crown;

    if (board->crown.link != BES_CROWN_GPIO && !ots) {
        /* No sensor bus without the optional hub image. */
        return;
    }
    if (board->crown.link == BES_CROWN_GPIO) {
        ots = qdev_new(board->crown.type);
        qdev_prop_set_uint8(ots, "revision", board->crown.revision);
        qdev_realize_and_unref(ots, NULL, &error_fatal);
        qdev_connect_gpio_out(gpio, board->crown.cs,
                              qdev_get_gpio_in_named(ots, "cs", 0));
        qdev_connect_gpio_out(gpio, board->crown.clk,
                              qdev_get_gpio_in_named(ots, "clk", 0));
        qdev_connect_gpio_out(gpio, board->crown.data,
                              qdev_get_gpio_in_named(ots, "sdi", 0));
        qdev_connect_gpio_out_named(ots, "sdo", 0,
                                    qdev_get_gpio_in(gpio, board->crown.data));
    }
    if (board->crown.active_low) {
        irq = qemu_irq_invert(irq);
    }
    qdev_connect_gpio_out_named(ots, "int", 0, irq);
    for (int i = 0; i < 2; i++) {
        int input = i ^ board->crown.reverse;

        qdev_connect_gpio_out_named(touch, "wheel", i,
                                    qdev_get_gpio_in_named(ots, "wheel", input));
    }
}

void bes_board_panel_devices(BesMachineState *bms, I2CBus **i2c_bus,
                           DeviceState *gpio, DeviceState *lcdc, int gpio_count,
                           DeviceState *pmu, int pmu_base)
{
    const BesBoard *board = bms->board;

    if (board->lcd_reset_gpio) {
        bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                           board->lcd_reset_gpio,
                           qdev_get_gpio_in_named(lcdc, "reset-n", 0));
    }
    if (board->touch.type) {
        I2CSlave *tp = i2c_slave_new(board->touch.type,
                                     board->touch.addr);

        /* QOM links such as Hynitron's panel are immutable after realize. */
        if (lcdc && object_property_find(OBJECT(tp), "lcdc")) {
            object_property_set_link(OBJECT(tp), "lcdc", OBJECT(lcdc),
                                     &error_fatal);
        }
        qdev_prop_set_uint32(DEVICE(tp), "width", board->panel_width);
        qdev_prop_set_uint32(DEVICE(tp), "height", board->panel_height);
        if (object_property_find(OBJECT(tp), "part-no") &&
            board->touch.part_no) {
            qdev_prop_set_uint32(DEVICE(tp), "part-no", board->touch.part_no);
        }
        if (object_property_find(OBJECT(tp), "hw-id") &&
            board->touch.part_no) {
            qdev_prop_set_uint32(DEVICE(tp), "hw-id", board->touch.part_no);
        }
        if (object_property_find(OBJECT(tp), "reg-version") &&
            board->touch.reg_version) {
            qdev_prop_set_uint32(DEVICE(tp), "reg-version",
                                 board->touch.reg_version);
        }
        if (object_property_find(OBJECT(tp), "fw-version") &&
            board->touch.fw_version) {
            qdev_prop_set_uint32(DEVICE(tp), "fw-version",
                                 board->touch.fw_version);
        }
        if (board->touch.project_id) {
            /* CST92xx: header at 0x7f60, added to the D21C info sum. */
            qdev_prop_set_uint32(DEVICE(tp), "info-header", 0x55aa55aa);
            qdev_prop_set_uint32(DEVICE(tp), "project-id",
                                 board->touch.project_id);
            qdev_prop_set_uint32(DEVICE(tp), "fw-checksum",
                                 board->touch.fw_checksum);
            qdev_prop_set_uint32(DEVICE(tp), "tx-num", board->touch.tx);
            qdev_prop_set_uint32(DEVICE(tp), "rx-num", board->touch.rx);
        }
        if (object_property_find(OBJECT(tp), "hyn92xx")) {
            qdev_prop_set_bit(DEVICE(tp), "hyn92xx", board->touch.hyn92xx);
            qdev_prop_set_bit(DEVICE(tp), "swap-xy", board->touch.swap_xy);
        }
        i2c_slave_realize_and_unref(tp, i2c_bus[board->touch.bus],
                                    &error_fatal);
        if (board->crown.type) {
            bes_connect_crown(bms, gpio, DEVICE(tp));
        }
        if (board->touch.irq_gpio >= 0) {
            qdev_connect_gpio_out_named(DEVICE(tp), "irq", 0,
                                        qdev_get_gpio_in(gpio,
                                                         board->touch.irq_gpio));
        }
        if (board->touch.reset_gpio >= 0) {
            bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                                 board->touch.reset_gpio,
                                 qdev_get_gpio_in_named(DEVICE(tp), "reset", 0));
        }
    }

    if (board->amplifier.type) {
        const BesBoardI2C *a = &board->amplifier;

        i2c_slave_create_simple(i2c_bus[a->bus], a->type, a->addr);
    }

    if (board->haptic.type) {
        const BesBoardI2C *h = &board->haptic;

        bes_register_haptic(bms, bes_add_sensor(i2c_bus[h->bus], h));
    }

    if (board->light.type) {
        I2CSlave *light = bes_add_sensor(i2c_bus[board->light.bus],
                                         &board->light);

        if (object_dynamic_cast(OBJECT(light), "hx322x")) {
            bms->light_input = (BesAnalogInput) {
                OBJECT(light), hx322x_light, hx322x_status,
            };
        } else if (object_dynamic_cast(OBJECT(light), "w1150.als")) {
            bms->light_input = (BesAnalogInput) {
                OBJECT(light), w1150_light, w1150_status,
            };
        } else if (object_dynamic_cast(OBJECT(light), "ltr308")) {
            bms->light_input = (BesAnalogInput) {
                OBJECT(light), ltr308_light, ltr308_status,
            };
        }
    }

    /* 板上的 NFC 控制器：数据就绪脚入、VEN 脚出 */
    if (board->nfc.type) {
        I2CSlave *nfc = i2c_slave_new(board->nfc.type, board->nfc.addr);

        if (board->nfc_rom_version) {
            qdev_prop_set_uint32(DEVICE(nfc), "hw-major",
                                 board->nfc_rom_version);
        }
        if (board->nfc_fw_version) {
            qdev_prop_set_uint32(DEVICE(nfc), "fw-version",
                                 board->nfc_fw_version);
        }
        i2c_slave_realize_and_unref(nfc, i2c_bus[board->nfc.bus],
                                    &error_fatal);
        qdev_connect_gpio_out_named(DEVICE(nfc), "data-ready", 0,
                                    qdev_get_gpio_in(gpio,
                                                     board->nfc.irq_gpio));
        if (board->nfc_ven_gpio >= 0) {
            bes_connect_output(gpio, gpio_count, pmu, pmu_base,
                                 board->nfc_ven_gpio,
                                 qdev_get_gpio_in_named(DEVICE(nfc), "ven", 0));
        }
    }
}

DeviceState *bes_board_create_keys(const BesBoard *board)
{
    DeviceState *dev;
    QList *qcodes;
    uint32_t active_low = 0;
    int n;

    if (!board->keys[0].name) {
        return NULL;
    }
    dev = qdev_new(TYPE_GPIO_KEYS);
    qcodes = qlist_new();
    for (n = 0; n < BES_BOARD_MAX_KEYS && board->keys[n].name; n++) {
        qlist_append_int(qcodes, board->keys[n].qcode);
        if (board->keys[n].active_low) {
            active_low |= 1u << n;
        }
    }
    qdev_prop_set_array(dev, "qcodes", qcodes);
    qdev_prop_set_uint32(dev, "active-low", active_low);
    qdev_realize_and_unref(dev, NULL, &error_fatal);
    return dev;
}

/* ---- battery ---- */

/* the level the board's soft gauge shows for VBAT (uV), as it reads its
 * table */
static unsigned bes_battery_shown(const BesBoardBattery *b, uint64_t uv)
{
    const uint32_t *t = b->ocv_uv;
    uint64_t milli;
    unsigned i;

    if (b->lookup == BES_OCV_UP_TO) {
        for (i = 0; i < 100 && uv > t[i]; i++) {
        }
        return i;
    }
    if (uv < t[0]) {
        return 0;
    }
    for (i = 0; i < 100 && uv >= t[i + 1]; i++) {
    }
    milli = i == 100 ? 100000 :
            i * 1000 + (uv - t[i]) * 1000 / (t[i + 1] - t[i]);
    return MIN(milli * (b->ui_permille ? b->ui_permille : 1000) / 1000000,
               100);
}

/*
 * The VBAT divider's GPADC input (uV) at which the board's soft gauge
 * shows level%. The firmware reads whole millivolts at the pin, so this
 * is the whole millivolt nearest the middle of the level's VBAT band that
 * still reads as that level.
 */
static uint32_t bes_battery_vbat_pin_uv(const BesBoardBattery *b,
                                        unsigned level, bool charging)
{
    const uint32_t *t = b->ocv_uv;
    uint32_t load = charging ? 0 : b->load_uv;
    uint64_t mid;
    int64_t mv, best = -1;

    if (b->lookup == BES_OCV_UP_TO) {
        mid = level ? (t[level - 1] + t[level]) / 2 : t[0] - 20000;
    } else {
        /* table level at the middle of [level, level + 1) once scaled,
         * in 1/1000 percent */
        uint32_t milli = (level * 2 + 1) * 500ULL * 1000 /
                         (b->ui_permille ? b->ui_permille : 1000);
        unsigned i = milli / 1000;

        mid = i >= 100 ? t[100] + 10000 :
              t[i] + (uint64_t)(t[i + 1] - t[i]) * (milli % 1000) / 1000;
    }
    mid += load;
    for (mv = mid / b->vbat_ratio - 4; mv <= mid / b->vbat_ratio + 4; mv++) {
        uint64_t uv = mv * b->vbat_ratio;

        if (uv >= load && bes_battery_shown(b, uv - load) == level &&
            (best < 0 || llabs((int64_t)uv - (int64_t)mid) <
                         llabs(best * b->vbat_ratio - (int64_t)mid))) {
            best = mv;
        }
    }
    if (best < 0) {
        best = (mid + b->vbat_ratio / 2) / b->vbat_ratio;
    }
    /* a quarter millivolt over, so the conversion back truncates to it */
    return best * 1000 + 250;
}

void bes_board_sensor_i2c(BesMachineState *bms, unsigned index, I2CBus *bus)
{
    const BesBoard *board = bms->board;

    if (board->crown.link == BES_CROWN_I2C && board->crown.bus == index) {
        bms->crown = DEVICE(i2c_slave_create_simple(bus, board->crown.type,
                                                     board->crown.addr));
    }
    for (size_t i = 0; i < ARRAY_SIZE(board->sensor_i2c); i++) {
        const BesBoardI2C *chip = &board->sensor_i2c[i];
        I2CSlave *dev;

        if (!chip->type || chip->bus != index) {
            continue;
        }
        dev = bes_add_sensor(bus, chip);
        if (object_dynamic_cast(OBJECT(dev), TYPE_RAM_HAPTIC)) {
            bes_register_haptic(bms, dev);
        } else if (object_dynamic_cast(OBJECT(dev), TYPE_AK09919C)) {
            bms->mag_input = OBJECT(dev);
        } else if (object_dynamic_cast(OBJECT(dev), TYPE_MSPC120)) {
            bms->baro_input = (BesAnalogInput) {
                OBJECT(dev), mspc120_environment, mspc120_status,
            };
        } else if (object_dynamic_cast(OBJECT(dev), "icp10125")) {
            bms->baro_input = (BesAnalogInput) {
                OBJECT(dev), icp10125_environment, icp10125_status,
            };
        } else if (object_dynamic_cast(OBJECT(dev), "dps310")) {
            bms->baro_input = (BesAnalogInput) {
                OBJECT(dev), dps310_environment, dps310_status,
            };
        }
    }
}

static void bes_sensor_status(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    BesMachineState *bms = BES_MACHINE(obj);
    QDict *d = qdict_new();
    QObject *output = QOBJECT(d);

    qdict_put_int(d, "virtual_ms", qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL));
    bes_imu_status(bms->imu_input, d);
    if (bms->gnss) {
        bes_gnss_status(bms->gnss, d);
    }
    if (bms->mag_input) {
        ak09919c_status(bms->mag_input, d);
    }
    if (bms->baro_input.dev) {
        bms->baro_input.status(bms->baro_input.dev, d);
    }
    if (bms->light_input.dev) {
        bms->light_input.status(bms->light_input.dev, d);
    }
    visit_type_any(v, name, &output, errp);
    qobject_unref(output);
}

typedef struct {
    const char *name;
    unsigned first, count;
} SensorInput;

static void bes_sensor_set(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    /* Validate a complete measurement before changing any chip. */
    static const int32_t bounds[][2] = {
        { -16000, 16000 }, { -16000, 16000 }, { -16000, 16000 },
        { -2000000, 2000000 }, { -2000000, 2000000 }, { -2000000, 2000000 },
        { -4912000, 4912000 }, { -4912000, 4912000 }, { -4912000, 4912000 },
        { 30000, 110000 }, { -4000, 8500 }, { 0, 65535 }, { 0, 65535 },
    };
    BesMachineState *bms = BES_MACHINE(obj);
    const SensorInput *input = opaque;
    g_autoptr(int32List) values = NULL;
    int32List *p;
    int32_t data[ARRAY_SIZE(bounds)];
    unsigned end = input->first + input->count;

    if (!visit_type_int32List(v, name, &values, errp)) {
        return;
    }
    p = values;
    for (unsigned i = input->first; i < end; i++) {
        if (!p || p->value < bounds[i][0] || p->value > bounds[i][1]) {
            error_setg(errp, "%s: expected argument %u in [%d, %d]", name,
                       i - input->first + 1, bounds[i][0], bounds[i][1]);
            return;
        }
        data[i] = p->value;
        p = p->next;
    }
    if (p) {
        error_setg(errp, "%s expects %u arguments", name, input->count);
        return;
    }
    if (input->first == 9) {
        bms->baro_input.set(bms->baro_input.dev, data[9], data[10]);
    } else if (input->first == 11) {
        bms->light_input.set(bms->light_input.dev, data[11], data[12]);
    } else {
        if (input->first < 6) {
            bes_imu_motion(bms->imu_input, input->first == 0 ? data : NULL,
                          end >= 6 ? data + 3 : NULL);
        }
        if (end == 9) {
            ak09919c_field(bms->mag_input, data + 6);
        }
    }
}

static void bes_sensor_init(BesMachineState *bms)
{
    static SensorInput inputs[] = {
        { "acceleration-mg", 0, 3 },
        { "angular-rate-mdps", 3, 3 },
        { "magnetic-nt", 6, 3 },
        { "motion-sample", 0, 9 },
        { "barometer", 9, 2 },
        { "light-adc", 11, 2 },
    };

    if (!bms->imu_input) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(inputs); i++) {
        unsigned start = inputs[i].first;
        if ((start == 6 && !bms->mag_input) ||
            (inputs[i].count == 9 && !bms->mag_input) ||
            (start == 9 && !bms->baro_input.dev) ||
            (start == 11 && !bms->light_input.dev)) {
            continue;
        }
        object_property_add(OBJECT(bms), inputs[i].name, "int32List",
                            NULL, bes_sensor_set, NULL, &inputs[i]);
    }
    object_property_add(OBJECT(bms), "sensor-status", "any",
                        bes_sensor_status, NULL, NULL, NULL);
}

/* drive the board from battery-level / battery-charging */
static void bes_battery_apply(BesMachineState *bms)
{
    const BesBoardBattery *b;
    BesBatteryLinks *l = &bms->battery;
    bool plugged = bms->battery_charging;
    bool full = bms->battery_level >= 100;
    uint32_t mv = 3500 + 9 * bms->battery_level;

    if (!bms->board) {
        return;
    }
    b = &bms->board->battery;
    if (l->gauge) {
        /* a typical Li-ion cell, 3.5 V empty .. 4.4 V full */
        cw2215_set_battery(l->gauge, bms->battery_level, mv);
    }
    if (l->pmu && b->ocv_uv) {
        uint32_t pin = bes_battery_vbat_pin_uv(b, bms->battery_level, plugged);

        bes_pmu_set_gpadc_uv(l->pmu, b->vbat_ch, pin);
        mv = (pin / 1000) * b->vbat_ratio / 1000;
    }
    if (bms->haptic) {
        RAM_HAPTIC(bms->haptic)->supply_mv = mv;
    }
    if (l->pmu && b->vbus_ratio) {
        bes_pmu_set_gpadc_uv(l->pmu, b->vbus_ch,
                             plugged ? 5000000000ULL / b->vbus_ratio : 0);
    }
    if (b->pmu_ac_on) {
        qemu_set_irq(l->pmu ? qdev_get_gpio_in_named(DEVICE(l->pmu), "ac-on",
                                                     0) : l->ac_on,
                     plugged);
    }
    qemu_set_irq(l->charger_vbus, plugged);
    qemu_set_irq(l->charger_full, full);
    qemu_set_irq(l->plug, plugged != b->plug_active_low);
}

void bes_machine_attach_battery(MachineState *ms, const BesBatteryLinks *l)
{
    BesMachineState *bms = BES_MACHINE(ms);

    bms->battery = *l;
    bes_battery_apply(bms);
}

static void bes_get_battery_level(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    visit_type_uint8(v, name, &BES_MACHINE(obj)->battery_level, errp);
}

static void bes_set_battery_level(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    BesMachineState *bms = BES_MACHINE(obj);
    uint8_t level;

    if (!visit_type_uint8(v, name, &level, errp)) {
        return;
    }
    if (level > 100) {
        error_setg(errp, "battery-level is a percentage (0..100)");
        return;
    }
    bms->battery_level = level;
    bes_battery_apply(bms);
}

static bool bes_get_battery_charging(Object *obj, Error **errp)
{
    return BES_MACHINE(obj)->battery_charging;
}

static void bes_set_battery_charging(Object *obj, bool value, Error **errp)
{
    BesMachineState *bms = BES_MACHINE(obj);

    bms->battery_charging = value;
    bes_battery_apply(bms);
}

/* ---- machines ---- */

static void bes_machine_init(MachineState *ms)
{
    BesMachineState *bms = BES_MACHINE(ms);
    BesMachineClass *bmc = BES_MACHINE_GET_CLASS(ms);
    BesImage *img = g_new0(BesImage, 1);    /* lives as long as the machine */
    const BesBoard *board;
    const BesSoc *soc;
    const char *chip;
    Error *err = NULL;

    if (bms->profile && g_str_equal(bms->profile, "help")) {
        bes_board_list();
        exit(0);
    }
    if (!ms->kernel_filename) {
        error_report("-kernel <firmware image> is required (vela_ap.bin)");
        exit(1);
    }
    if (!bes_image_load(img, ms->kernel_filename, &err)) {
        error_report_err(err);
        exit(1);
    }
    chip = img->chip[0] ? img->chip : NULL;
    if (bmc->chip) {
        if (chip && !g_str_equal(chip, bmc->chip)) {
            error_report("the firmware is for %s, not %s (use -M miwear to "
                         "follow the firmware)", chip, bmc->chip);
            exit(1);
        }
        chip = bmc->chip;
    }
    if (!chip) {
        error_report("the firmware does not name its chip (no CHIP= in its "
                     "boot info); use -M best1503 or -M best1700");
        exit(1);
    }
    soc = bes_soc_find(chip);
    if (!soc) {
        error_report("no %s SoC in this build", chip);
        exit(1);
    }
    board = bes_board_resolve(bms->profile, img, chip, &err);
    if (!board) {
        error_report_err(err);
        exit(1);
    }
    info_report("%s board '%s' (%s); firmware: xip=0x%08x cached=0x%08x "
                "nc=0x%08x entry=0x%08x msp=0x%08x size=0x%zx",
                chip, board->name, board->desc, img->xip_base,
                img->cached_base, img->nc_base, img->entry, img->msp,
                img->size);
    bms->soc = soc;
    bms->board = board;
    soc->init(ms, img, board);
    bes_sensor_init(bms);
    mirage_profile_start();
}

static void bes_machine_reset(MachineState *ms, ResetType type)
{
    BesMachineState *bms = BES_MACHINE(ms);

    qemu_devices_reset(type);
    if (bms->soc->reset) {
        bms->soc->reset(ms);
    }
    bes_battery_apply(bms);
}

static char *bes_get_profile(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->profile);
}

static void bes_set_profile(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->profile);
    BES_MACHINE(obj)->profile = g_strdup(val);
}

static char *bes_get_flash_image(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->flash_image);
}

static void bes_set_flash_image(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->flash_image);
    BES_MACHINE(obj)->flash_image = g_strdup(val);
}

static char *bes_get_nand_image(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->nand_image);
}

static void bes_set_nand_image(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->nand_image);
    BES_MACHINE(obj)->nand_image = g_strdup(val);
}

static char *bes_get_tee_image(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->tee_image);
}

static void bes_set_tee_image(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->tee_image);
    BES_MACHINE(obj)->tee_image = g_strdup(val);
}

static char *bes_get_sensor_image(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->sensor_image);
}

static void bes_set_sensor_image(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->sensor_image);
    BES_MACHINE(obj)->sensor_image = g_strdup(val);
}

static char *bes_get_sensor_nor(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->sensor_nor);
}

static void bes_set_sensor_nor(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->sensor_nor);
    BES_MACHINE(obj)->sensor_nor = g_strdup(val);
}

static char *bes_get_modem_nor(Object *obj, Error **errp)
{
    return g_strdup(BES_MACHINE(obj)->modem_nor);
}

static void bes_set_modem_nor(Object *obj, const char *val, Error **errp)
{
    g_free(BES_MACHINE(obj)->modem_nor);
    BES_MACHINE(obj)->modem_nor = g_strdup(val);
}

/* the image named by a property, else <name> next to -kernel; "" = none */
static char *bes_machine_sibling_image(MachineState *ms, const char *prop,
                                       const char *name)
{
    g_autofree char *dir = NULL;
    char *path;

    if (prop) {
        return *prop ? g_strdup(prop) : NULL;
    }
    dir = g_path_get_dirname(ms->kernel_filename);
    path = g_build_filename(dir, name, NULL);
    if (g_file_test(path, G_FILE_TEST_IS_REGULAR)) {
        return path;
    }
    g_free(path);
    return NULL;
}

char *bes_machine_sensor_image(MachineState *ms)
{
    return bes_machine_sibling_image(ms, BES_MACHINE(ms)->sensor_image,
                                     "vela_sensor.bin");
}

char *bes_machine_tee_image(MachineState *ms)
{
    return bes_machine_sibling_image(ms, BES_MACHINE(ms)->tee_image,
                                     "vela_tee.bin");
}

static void bes_machine_instance_init(Object *obj)
{
    BES_MACHINE(obj)->battery_level = 80;
}

static void bes_machine_finalize(Object *obj)
{
    BesMachineState *bms = BES_MACHINE(obj);

    bes_gnss_cleanup(bms->gnss);
    g_free(bms->profile);
    g_free(bms->flash_image);
    g_free(bms->nand_image);
    g_free(bms->tee_image);
    g_free(bms->sensor_image);
    g_free(bms->sensor_nor);
    g_free(bms->modem_nor);
}

static void bes_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = bes_machine_init;
    mc->reset = bes_machine_reset;
    mc->ignore_memory_transaction_failures = true;
    /* best1700 also runs its second M55 (M55C1) and the BTH core; the
     * vCPU count sizes MTTCG's contexts. best1503 creates one CPU and
     * leaves the others unused. */
    mc->default_cpus = 3;
    mc->min_cpus = 1;
    mc->max_cpus = 3;

    object_class_property_add_str(oc, "profile", bes_get_profile,
                                  bes_set_profile);
    object_class_property_set_description(oc, "profile",
                                          "board (device) profile; default: "
                                          "the one the firmware is for, "
                                          "'help' lists them");
    object_class_property_add_str(oc, "flash-image", bes_get_flash_image,
                                  bes_set_flash_image);
    object_class_property_set_description(oc, "flash-image",
                                          "backing image file of the boot "
                                          "NOR flash (loaded at startup, "
                                          "written back on exit; the -kernel "
                                          "firmware is installed into its AP "
                                          "partition)");
    object_class_property_add_str(oc, "nand-image", bes_get_nand_image,
                                  bes_set_nand_image);
    object_class_property_set_description(oc, "nand-image",
                                          "backing file of the board's SPI "
                                          "NAND (resource romfs + /data); "
                                          "default emu/nand.img, created "
                                          "erased if missing");
    object_class_property_add_str(oc, "tee-image", bes_get_tee_image,
                                  bes_set_tee_image);
    object_class_property_set_description(oc, "tee-image",
                                          "secure-world (TEE) image booted "
                                          "before the AP on chips that have "
                                          "one; default: vela_tee.bin next "
                                          "to the -kernel firmware, empty "
                                          "for none");
    object_class_property_add_str(oc, "sensor-image", bes_get_sensor_image,
                                  bes_set_sensor_image);
    object_class_property_set_description(oc, "sensor-image",
                                          "sensor hub image, executed in "
                                          "place from the BTH NOR flash on "
                                          "chips that have one; default: "
                                          "vela_sensor.bin next to the "
                                          "-kernel firmware, empty for none");
    object_class_property_add(oc, "battery-level", "uint8",
                              bes_get_battery_level, bes_set_battery_level,
                              NULL, NULL);
    object_class_property_set_description(oc, "battery-level",
                                          "battery charge in percent "
                                          "(default 80), settable while "
                                          "running: the fuel gauge's charge, "
                                          "or the cell voltage the "
                                          "firmware's soft gauge reads it "
                                          "from");
    object_class_property_add_bool(oc, "battery-charging",
                                   bes_get_battery_charging,
                                   bes_set_battery_charging);
    object_class_property_set_description(oc, "battery-charging",
                                          "a charger is plugged in (VBUS, "
                                          "plug detect, charger IC status); "
                                          "settable while running");
    object_class_property_add_str(oc, "modem-nor", bes_get_modem_nor,
                                  bes_set_modem_nor);
    object_class_property_set_description(oc, "modem-nor",
                                          "UWS6121E loader NOR image");
    object_class_property_add_str(oc, "sensor-nor", bes_get_sensor_nor,
                                  bes_set_sensor_nor);
    object_class_property_set_description(oc, "sensor-nor",
                                          "backing image file of the sensor "
                                          "hub's own NOR flash (loaded at "
                                          "startup, written back on exit; "
                                          "the sensor image is installed at "
                                          "its start); see emu/mksensornor.py");
}

static void miwear_machine_class_init(ObjectClass *oc, const void *data)
{
    MACHINE_CLASS(oc)->desc = "Xiaomi Vela device on a BES chip (chip and "
                              "board from the firmware)";
}

static void bes_chip_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    const char *chip = data;
    int i;

    BES_MACHINE_CLASS(oc)->chip = chip;
    for (i = 0; i < ARRAY_SIZE(bes_chips); i++) {
        if (g_str_equal(bes_chips[i].chip, chip)) {
            static const char *valid[ARRAY_SIZE(bes_chips)][2];

            valid[i][0] = bes_chips[i].cpu_type;
            mc->desc = bes_chips[i].desc;
            mc->default_cpu_type = bes_chips[i].cpu_type;
            mc->valid_cpu_types = valid[i];
        }
    }
}

static const TypeInfo bes_machine_types[] = {
    {
        .name = TYPE_BES_MACHINE,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .instance_size = sizeof(BesMachineState),
        .instance_init = bes_machine_instance_init,
        .instance_finalize = bes_machine_finalize,
        .class_size = sizeof(BesMachineClass),
        .class_init = bes_machine_class_init,
    }, {
        .name = MACHINE_TYPE_NAME("miwear"),
        .parent = TYPE_BES_MACHINE,
        .class_init = miwear_machine_class_init,
        .interfaces = arm_machine_interfaces,
    }, {
        .name = MACHINE_TYPE_NAME("best1503"),
        .parent = TYPE_BES_MACHINE,
        .class_init = bes_chip_machine_class_init,
        .class_data = "best1503",
        .interfaces = arm_machine_interfaces,
    }, {
        .name = MACHINE_TYPE_NAME("best1700"),
        .parent = TYPE_BES_MACHINE,
        .class_init = bes_chip_machine_class_init,
        .class_data = "best1700",
        .interfaces = arm_machine_interfaces,
    },
};

DEFINE_TYPES(bes_machine_types)

/* The M33 on 150x and the 1600 BTH use the same two-channel BT link. */
void bes_m33_btss(MachineState *machine, DeviceState *armv7m, DeviceState *cmu,
                  MemoryRegion *sysmem, bool direct)
{
    int i;

    /* intersys IPC（虚拟 BT 核）：tx0/tx1/rx0/rx1 → NVIC 32/33/34/35
     * IRQ 号依据固件 hal_intersys 注册表（0x2CCDACC8 字节表
     * 0x20/0x21/0x22/0x23，handler hal_intersys_tx/rx_irq_handler）。 */
    for (i = 0; i < 4; i++) {
        qdev_connect_gpio_out_named(cmu, "intersys-irq", i,
                                    qdev_get_gpio_in(armv7m, 32 + i));
    }

    /* BT 子系统：CMU ISIRQ 邮箱的对端 */
    DeviceState *btss = qdev_new(TYPE_BES_BTSS);

    object_property_add_child(OBJECT(machine), "btss", OBJECT(btss));
    object_property_set_link(OBJECT(btss), "downstream", OBJECT(sysmem),
                             &error_fatal);
    qdev_prop_set_uint32(btss, "shared-table", BES_M33_BT_RAM_BASE + 0x4000);
    qdev_prop_set_uint32(btss, "exch-base", BES_M33_BT_EXCH_BASE);
    qdev_prop_set_uint32(btss, "exch-size", BES_M33_BT_EXCH_SIZE);
    if (direct) {
        /* best1502 and best1600 (O62 CP+0xedb5e): word [8 * ch] holds descriptor directly */
        qdev_prop_set_bit(btss, "rx-head-direct", true);
        /* channel 0 carries HCI; channel 1 carries 8-byte control messages */
        qdev_prop_set_int32(btss, "hci-channel", 0);
        /* 回复时序（见 bes_btss.c 头注释）：btdrv 发完配置命令即关邮箱，
         * 回复须远早于此；HCI_Reset 则像真控制器一样要一段时间 */
        qdev_prop_set_uint32(btss, "latency-us", 0);
        qdev_prop_set_uint32(btss, "reset-latency-us", 100000);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(btss), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(btss), 0, 0xd0330000);
    for (i = 0; i < 2; i++) {
        qdev_connect_gpio_out_named(cmu, "bt-doorbell", i,
            qdev_get_gpio_in_named(btss, "doorbell", i));
        qdev_connect_gpio_out_named(btss, "ind-ack", i,
            qdev_get_gpio_in_named(cmu, "bt-ind-ack", i));
        qdev_connect_gpio_out_named(btss, "bt2mcu", i,
            qdev_get_gpio_in_named(cmu, "bt2mcu", i));
    }
}
