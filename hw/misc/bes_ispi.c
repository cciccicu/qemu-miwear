/*
 * BES ISPI (Internal SPI) master + PMU slave model for best1700
 *
 * 实证来源（contest2026 best1700_ep BSP，libnx_bestbsp_ap.a）：
 *
 * 控制器基址：
 *   hal_spi.o .rodata.spi = {0x4000A000, 0x40008000, 0x40009000}；
 *   hal_ispi_send/recv wrapper 固定使用控制器 0 → 0x4000A000。
 *   q63 固件运行时在 SRAM 0x202C2280 自建的基址表与之一致（实测 dump）。
 *
 * 寄存器语义（hal_spi.o hal_spi_send_id/hal_spi_recv_id/hal_spi_busy_id）：
 *   +0x04  bit1      引擎运行：send/recv 收发循环与 busy_id 的前置，
 *                    恒报 1（busy_id: +0x04&2 ? (+0x0C>>4)&1 : 0）
 *   +0x08  DATA      TX 写 / RX 读（收发共用）
 *   +0x0C  bit1      TX 可写（恒 1）
 *          bit2      RX 非空
 *          bit4      busy（恒 0，否则 busy_id 死等）
 *   +0x20  INTC      写 1 清中断（消费）
 *   +0x30  CNT_RST   写 0 复位传输计数（复位 TX 收集状态）
 *   其余偏移（含 +0x88 等 hal_spi_get_ctrl_id 回读的配置寄存器）：
 *                    普通 RAM 存储。
 *
 * 事务模型（hal_analogif_best1700.o hal_analogif_reg_read/reg_write）：
 *   命令字 32 位，小端字节流逐字节/半字/字写入 DATA 收集：
 *     读：(reg << 18) | 0x10000000（bit28 = 读标志）
 *     写：(reg << 18) | (value16 << 2)
 *   reg 10 位（bit[27:18]），值在 bit[17:2]：hal_analogif_best1700.o
 *   hal_analogif_reg_read 的普通 ISPI 路径（reg & 0x3FF，<< 0x12，
 *   orr 0x10000000）与 hal_analogif_rawwrite（((reg << 16) | value)
 *   << 2）。q63 TEE 的 pmu_boot_init 与 BSP 逐条对得上（写 0x3F =
 *   0x1100 发 0x00FC4400，读 0x4F 发 0x113C0000，实测）。另一条
 *   bit24 读标志、8 位地址的路径（hal_ispi_recv_ex）用于片选 0/3 的
 *   其他从设备，此处未建模。
 *   SPI 全双工：命令字 4 字节发完的同一时钟内从机已回 4 字节 ——
 *   本模型在命令字收集满时立即执行并把 32 位应答装入 RX，
 *   固件按传输宽度从 DATA 逐字节/半字/字弹出，取低 16 位为寄存器值
 *   （运行时实证：boot ROM recv 循环 tx=命令缓冲 len=4，发完即等
 *   +0x0C bit2 读 DATA，再无第二次 TX 写）。
 *
 * 从设备按片选分开：片选 = +0x04 bit[10:7]（hal_spi.o
 *   hal_ispi_activate_cs: bfi r3, cs, #7, #4）。q63 用到片选 0/2/5/6/7
 *   （PMU 及 PSRAM 模拟 PHY 等，实测），各自一套 10 位地址寄存器。
 *
 * 芯片标识：
 *   hal_analogif_open 连续两次读 reg0 做芯片校验：第一次要求
 *   >>4 == 0x170（chip id），第二次 == 0x18F（metal id；
 *   pmu_best1700.o read_hw_metal_id 的 switch 范围 0x183-0x18F 互证，
 *   且其低 4 位为修订号，读 0 走默认路径）。两次读分别在片选 7 与
 *   片选 0（PMU）上（q63 TEE/AP 实测：先置 +0x04 = 0x382 读，再置
 *   0x002 读），故片选 7 的 reg0 复位值 0x1700、片选 0 的 0x18F0。
 *   PMU 型号：pmu_best1700.o read_hw_metal_id 在 reg0>>4 == 0x18F 时再读
 *   reg1，0x650 = PMU_CHIP_TYPE_1806P、0x1050 = 1810P；q63 AP 含
 *   pmu1806p_gpio_setup_irq 等 1806P 专用代码（字符串实证），TEE 的
 *   pmu_open 遇 1803/1808 即断言，故 reg1 复位值 0x0650。其余寄存器为普通存储（DCDC/GPIO 等配置
 *   由固件写入后回读，闭环即可），除：
 *   reg 0x4F：pmu_boot_init（pmu_best1700.o）写 bit15|bit13（0xA000）
 *   启动 DCDC 校准，50ms 内轮询 bit[7:6] == 01 为完成，超时死循环。
 *   校准即刻完成：写入带 bit15 时 bit[7:6] 置 01。
 *   reg 0xBC / 0xBD：PMU GPIO 99..114 / 115..130 的输入电平（bit n =
 *   99 + n / 115 + n 号脚），只读。q63 AP 的 hal_gpio_pin_get_val
 *   （sub_108BB5AC）把 99..164 号脚交给 PMU GPIO 驱动（ITCM 0x138F74），
 *   1806P（reg 0x202C3CD6 记的 PMU 类型 6）上 ≤130 号脚读这两个寄存器；
 *   方向/输出等配置走其他寄存器（ITCM 0x139060）。电平由 "pmu-gpio"
 *   输入线给出（第 n 根 = 99 + n 号脚），板上的按键接在这里。
 *   PMU GPIO 中断（hal_gpio_setup_irq → ITCM 0x139328）：每 8 脚一组，
 *   组 g 的寄存器从 0xBE + {0, 6, 11, 17}[g] 起，+0 写 1 清中断，+1 的
 *   bit k 是组内第 k 脚的中断使能（q63 开键时写 0xC5 = 0x00C0）；
 *   状态在 0xDE（99..114）/ 0xDF（115..130）。这里使能脚的电平一变
 *   （双沿）就置状态位，按键驱动在处理函数里自己读电平分辨按下/松开。
 *   状态非 0 时拉高 "pmu-irq"（AP NVIC 23，pmu_set_irq_handler 0x137E3C
 *   挂 0x134B9C；1806P 上它每次都调 GPIO 类处理函数 0x135394，由其读
 *   0xDE/0xDF 并按位清除）。
 *   163 / 164 号脚是 PMU 0x5E（充电器状态）的位：163 = AC_ON（bit 2，
 *   ITCM 0x137D3C 即 pmu_charger_get_status，插入为 0 = PMU_CHARGER_
 *   PLUGIN），164 = bit 9 取反。AC_ON 由 "ac-on" 输入线给出（板上 VBUS），
 *   充电器插拔板级驱动经 hal_gpio 163 读取（plug_in_handle）。
 *
 * PSRAM 模拟 PHY（片选 5，psramphy_best1700.o 以 0x5051/0x5052 访问，
 * 高 4 位即片选）：reg 0x51 为 DLL 状态，bit6 = 锁定、bit7 = 全 0、
 * bit8 = 全 1、bit[5:0] = 延时输入码（psramphy_is_dll_lock/
 * _all_zero/_all_one/psramphy_dll_dly_in_get）。DLL 即刻锁定在中间码
 * 0x10，否则 hal_psram_phy_dll_range_dyn_config 断言失败（q63 TEE 实测）。
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/bes_ispi.h"
#include "bes_charger.h"
#include "hw/rtc/bes_rtc.h"
#include "trace.h"

#define ISPI_OFF_STATUS       0x00
#define ISPI_OFF_CTRL         0x04
#define ISPI_OFF_DATA         0x08
#define ISPI_OFF_FIFO         0x0C
#define ISPI_OFF_INTC         0x20
#define ISPI_OFF_CNT_RST      0x30

#define ISPI_CS(s)            (((s)->ctrl >> 7) & 0xF)
#define ISPI_CS_PMU           0
#define PMU_RTC_CONFIG        0x178
#define PMU_RTC_BASE          0x179
#define ISPI_CS_PSRAM_PHY     5
#define ISPI_CS_CHIPID        7

#define PMU_REG_GPIO_IN0      0xBC    /* PMU GPIO 99..114 */
#define PMU_REG_GPIO_IN1      0xBD    /* PMU GPIO 115..130 */
#define PMU_REG_GPIO_IRQ0     0xDE    /* interrupt status, 99..114 */
#define PMU_REG_GPIO_IRQ1     0xDF    /* interrupt status, 115..130 */
#define PMU_REG_GPIO_GROUP    0xBE    /* + group offset: clear, enable */

static const uint8_t pmu_gpio_group_off[4] = { 0, 6, 11, 17 };

/* BEST1700 hal_gpadc_adc2volt_calib: at 800 and 1050 mV the
 * untrimmed converter reads 1712 and 2260 (p62 boot UART). The
 * 150x PMU uses a different ADC and register width. */
static uint16_t bes_ispi_adc_code(BesIspiState *s, unsigned ch)
{
    int64_t mv = s->gpadc_mv[ch];
    int64_t code = 1712 + (mv - 800) * (2260 - 1712) / 250;

    if (s->best1600) {
        /* 12-bit GPADC with two input ranges. Inverse of the two
         * untrimmed linear segments in O63 AP+0x575c50. */
        if (ch == 1 || ch == 5 || ch == 6) {
            return MIN(MAX(code, 0), 0xfff);
        } else {
            code = 1984 + (mv - 900) * (mv <= 900 ? 272 : 276) / 500;
        }
    }
    return MIN(MAX(code, 0), 0xfff);
}

static bool bes_ispi_gpadc_wired(const BesIspiState *s)
{
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(s->gpadc_mv); i++) {
        if (s->gpadc_mv[i]) {
            return true;
        }
    }
    return false;
}

/*
 * Q63 pmu_general_irq_handler (ITCM 0x134b9c) shares the line with
 * power key and dispatches on 0x5e bits 3:4. The registered handler
 * at 0x137d5c re-reads bit 2 to distinguish insertion from removal.
 */
static uint16_t bes_ispi_chg_masked(BesIspiState *s)
{
    uint16_t cfg = s->regs_slave[ISPI_CS_PMU][BES_PMU_REG_CHARGER_CFG];

    return bes_charger_masked(cfg, s->chg_events);
}

static void bes_ispi_pmu_irq_update(BesIspiState *s)
{
    uint16_t *reg = s->regs_slave[ISPI_CS_PMU];
    bool adc = s->best1600 && (reg[0x52] & reg[0x26] & reg[0x27]);

    qemu_set_irq(s->pmu_irq, s->pmu_gpio_isr || s->pwr_key_irq ||
                  bes_ispi_chg_masked(s) || adc);
}

/* GPADC_CTRL_VER >= 5 (PMU 0x186). Acknowledge via RAW_STS itself.
 * The interval counter is in 1.024 us units, per hal_gpadc_open().
 * Complete one sample on START, then periodically while INTVL_EN is set.
 * An unread sample stays latched, irrespective of the interrupt mask. */
static void bes_ispi_gpadc_done(void *opaque)
{
    BesIspiState *s = opaque;
    uint16_t *r = s->regs_slave[ISPI_CS_PMU];

    r[0x52] |= r[0x24] & r[0x27] & 0xff;
    bes_ispi_pmu_irq_update(s);
    if ((r[0x1f] & BIT(12)) && r[0x23] && (r[0x24] & 0xff)) {
        timer_mod(&s->gpadc_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1024 * r[0x23]);
    }
}

/*
 * O62 ITCM 0x562d4/0x563a8: pins 82..141 use low data bytes, in
 * irregularly spaced banks. The 1806P uses the high byte of the first
 * register of each three-register group for pins 99..130
 * (pmu_best1700.o:pmu_gpio_pin_set). The low byte controls direction.
 */
static void bes_ispi_gpio_drive(BesIspiState *s, unsigned reg, uint16_t diff)
{
    static const uint16_t data1600[] = {
        0x12b, 0x130, 0x133, 0x137, 0x13a, 0x13e, 0x141, 0x144,
    };
    static const uint16_t data1700[] = { 0xb1, 0xb4, 0xb7, 0xba };
    const uint16_t *data = s->best1600 ? data1600 : data1700;
    unsigned groups = s->best1600 ? ARRAY_SIZE(data1600) : ARRAY_SIZE(data1700);
    unsigned shift = s->best1600 ? 0 : 8;
    unsigned i, bit;

    if (!extract32(diff, shift, 8)) {
        return;
    }
    for (i = 0; i < groups; i++) {
        if (data[i] != reg) {
            continue;
        }
        for (bit = 0; bit < 8 && i * 8 + bit < BES_ISPI_PMU_GPIOS; bit++) {
            if (diff & BIT(shift + bit)) {
                qemu_set_irq(s->pmu_out[i * 8 + bit],
                             extract32(s->regs_slave[ISPI_CS_PMU][reg],
                                       shift + bit, 1));
            }
        }
        return;
    }
}

static void bes_ispi_tx(BesIspiPort *port, uint32_t value, unsigned size)
{
    BesIspiState *s = port->owner;

    /* 命令字按小端字节流收集，满 4 字节立即执行（全双工，应答同时入 RX） */
    while (size--) {
        port->tx |= (value & 0xFF) << (8 * port->tx_cnt);
        value >>= 8;
        if (++port->tx_cnt == 4) {
            uint32_t cmd = port->tx;
            uint32_t read_bit = s->best1600 ? (1u << 26) : (1u << 28);
            uint16_t reg = (cmd & (read_bit - 1)) >> 18;

            if (s->best1600) {
                unsigned cs = ISPI_CS(port);
                uint16_t data = (cmd >> 2) & 0xffff;

                /* ITCM+0x518c4: eight-bit addresses, page latch on
                 * register zero. Selecting a page does not change ID. */
                if (!(cmd & read_bit) && reg == 0 &&
                    (data & 0xff0f) == 0xa000 && ((data >> 4) & 15) <= 4) {
                    port->page[cs] = (data >> 4) & 15;
                    port->rx = 0;
                    port->rx_bits = 32;
                    port->tx = 0;
                    port->tx_cnt = 0;
                    return;
                }
                reg |= port->page[cs] << 8;
            }
            if (cmd & read_bit) {
                /* 读命令：从设备寄存器值。SPI 全双工应答带 2 位前导：
                 * 从机在收到命令后第 2 拍才开始回数据，32 位 RX 里
                 * 有效值在 bit[17:2]（固件 (rx>>2)&0xFFFF 取用——
                 * 运行时实证：RX=0x1700 时固件算得 buf=0x05C0）。 */
                uint16_t v;

                v = s->regs_slave[ISPI_CS(port)][reg];
                if (ISPI_CS(port) == ISPI_CS_PMU &&
                    reg >= PMU_RTC_BASE + BES_RTC_MIN_SEC &&
                    reg <= PMU_RTC_BASE + BES_RTC_YEARS) {
                    v = bes_rtc_read(s->rtc_delta, reg - PMU_RTC_BASE);
                } else if (ISPI_CS(port) == ISPI_CS_PSRAM_PHY && reg == 0x51) {
                    v = (v & ~0x1FF) | 0x40 | 0x10;
                } else if (s->best1600 && ISPI_CS(port) == ISPI_CS_PMU &&
                           reg >= 0x145 && reg <= 0x148) {
                    v = s->pmu_gpio_in >> (16 * (reg - 0x145));
                } else if (s->best1600 && ISPI_CS(port) == ISPI_CS_PMU &&
                           reg >= 0x169 && reg <= 0x170) {
                    v = s->pmu_gpio_isr >> (16 * ((reg - 0x169) % 4));
                } else if (!s->best1600 && ISPI_CS(port) == ISPI_CS_PMU &&
                           (reg == PMU_REG_GPIO_IN0 ||
                            reg == PMU_REG_GPIO_IN1)) {
                    v = s->pmu_gpio_in >> (reg == PMU_REG_GPIO_IN1 ? 16 : 0);
                } else if (ISPI_CS(port) == ISPI_CS_PMU && reg == 0x5E) {
                    v = (v & ~0xe1f) | s->pwr_key_irq |
                        (s->ac_on ? BES_PMU_AC_ON : 0) |
                        s->chg_events | bes_ispi_chg_masked(s) |
                        (s->pwr_key ? 0x200 : 0);
                } else if (!s->best1600 && ISPI_CS(port) == ISPI_CS_PMU &&
                           (reg == PMU_REG_GPIO_IRQ0 ||
                            reg == PMU_REG_GPIO_IRQ1)) {
                    v = s->pmu_gpio_isr >>
                        (reg == PMU_REG_GPIO_IRQ1 ? 16 : 0);
                } else if (ISPI_CS(port) == ISPI_CS_PMU && s->best1600 &&
                           reg == 0x53) {
                    const uint16_t *pmu = s->regs_slave[ISPI_CS_PMU];

                    v = pmu[0x52] & pmu[0x26] & pmu[0x27];
                } else if (ISPI_CS(port) == ISPI_CS_PMU && !s->best1600 &&
                           reg == 0x50 &&
                           bes_ispi_gpadc_wired(s)) {
                    /* GPADC conversion ready for all channels */
                    v |= 0xFF;
                } else if (ISPI_CS(port) == ISPI_CS_PMU &&
                           reg >= 0x56 && reg <= 0x5D &&
                           bes_ispi_gpadc_wired(s)) {
                    unsigned ch = reg - 0x56;

                    v = bes_ispi_adc_code(s, ch);
                }
                trace_bes_ispi_read(ISPI_CS(port), reg >> 8, reg & 0xff, v);
                port->rx = (uint32_t)v << 2;
                qemu_log_mask(LOG_UNIMP, "bes.ispi: cs%u read reg 0x%03x -> "
                              "0x%04x\n", ISPI_CS(port), reg, v);
            } else {
                /* 写命令：值在 bit[17:2]；写事务的 RX 内容无效 */
                uint16_t *r = s->regs_slave[ISPI_CS(port)];
                uint16_t data = (cmd >> 2) & 0xffff;
                uint16_t diff = r[reg] ^ data;

                trace_bes_ispi_write(ISPI_CS(port), reg >> 8, reg & 0xff, data);
                if (s->best1600 && ISPI_CS(port) == ISPI_CS_PMU &&
                    reg == 0x52) {
                    r[reg] &= ~data;
                } else {
                    r[reg] = data;
                }
                /*
                 * Q63 BTH switch_power(0x0c080664) sets GPIO 141 via
                 * RPMsg. The AP drives it through ISPI CS3, bit 2 of
                 * register 0x26, outside the 1806P's first 32 outputs.
                 */
                if (!s->best1600 && ISPI_CS(port) == 3 && reg == 0x26 &&
                    (diff & BIT(2))) {
                    qemu_set_irq(s->pmu_out[141 - 99], !!(data & BIT(2)));
                }
                if (ISPI_CS(port) == ISPI_CS_PMU && reg == 0x4F &&
                    (r[reg] & 0x8000)) {
                    r[reg] = (r[reg] & ~0xC0) | 0x40;
                }
                if (ISPI_CS(port) == ISPI_CS_PMU) {
                    int g;

                    /*
                     * Both PMUs use the same BCD fields. 0x186 loads
                     * them on a minutes/seconds write with a staged date
                     * (N62 AP +e70). 0x18f has a separate TIME_LOAD
                     * strobe in CFG (Q63 AP +8494).
                     */
                    if (s->best1600 && reg == PMU_RTC_BASE &&
                        r[PMU_RTC_BASE + BES_RTC_LOAD_DATE]) {
                        bes_rtc_load(&s->rtc_delta, r + PMU_RTC_BASE);
                    } else if (!s->best1600 && reg == PMU_RTC_CONFIG &&
                               (data & BIT(0))) {
                        r[reg] &= ~BIT(0);
                        bes_rtc_load(&s->rtc_delta, r + PMU_RTC_BASE);
                    }
                    bes_ispi_gpio_drive(s, reg, diff);
                    if (s->best1600) {
                        if (reg == 0x4f) {
                            if ((data & BIT(5)) && (r[0x24] & 0xff)) {
                                /* First conversion, independent of interval. */
                                timer_mod(&s->gpadc_timer,
                                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                    20 * SCALE_US);
                            } else {
                                timer_del(&s->gpadc_timer);
                            }
                        }
                        /* PMU GPIO W1C. O62 ITCM 0x54108 and 0x54272. */
                        if (reg >= 0x161 && reg <= 0x168) {
                            s->pmu_gpio_isr &= ~((uint64_t)r[reg] <<
                                (16 * ((reg - 0x161) % 4)));
                        }
                        bes_ispi_pmu_irq_update(s);
                    }
                    if (reg == 0x5e) {
                        /* Raw charger and power key events are W1C. */
                        s->chg_events &= ~data;
                        s->pwr_key_irq &= ~data;
                        bes_ispi_pmu_irq_update(s);
                    } else if (reg == BES_PMU_REG_CHARGER_CFG) {
                        bes_ispi_pmu_irq_update(s);
                    }
                    for (g = 0; !s->best1600 && g < 4; g++) {
                        if (reg == PMU_REG_GPIO_GROUP +
                                   pmu_gpio_group_off[g]) {
                            s->pmu_gpio_isr &= ~((r[reg] & 0xFFu) << (8 * g));
                            bes_ispi_pmu_irq_update(s);
                        }
                    }
                }
                port->rx = 0;
                qemu_log_mask(LOG_UNIMP, "bes.ispi: cs%u write reg 0x%03x = "
                              "0x%04x\n", ISPI_CS(port), reg, r[reg]);
            }
            port->rx_bits = 32;
            port->tx = 0;
            port->tx_cnt = 0;
        }
    }
}

/* BEST1600 has four 16-bit banks, BEST1700 four 8-bit banks. */
static void bes_ispi_pmu_gpio_in(void *opaque, int n, int level)
{
    BesIspiState *s = BES_ISPI(opaque);
    const uint16_t *regs = s->regs_slave[ISPI_CS_PMU];
    bool enabled;

    if (extract64(s->pmu_gpio_in, n, 1) == (level != 0)) {
        return;
    }
    s->pmu_gpio_in = deposit64(s->pmu_gpio_in, n, 1, level != 0);
    if (s->best1600) {
        enabled = regs[0x149 + n / 16] & BIT(n % 16);
    } else if (n < 32) {
        int off = PMU_REG_GPIO_GROUP + 1 + pmu_gpio_group_off[n / 8];

        enabled = regs[off] & BIT(n % 8);
    } else {
        return;
    }
    if (enabled) {
        s->pmu_gpio_isr |= BIT_ULL(n);
        bes_ispi_pmu_irq_update(s);
    }
}

static uint64_t bes_ispi_read(void *opaque, hwaddr offset, unsigned size)
{
    BesIspiPort *port = opaque;
    uint32_t v;

    switch (offset) {
    case ISPI_OFF_CTRL:
        v = port->ctrl | 0x2;              /* bit1: 引擎运行 */
        break;
    case ISPI_OFF_DATA:
        /* RX 按读取宽度从低位弹出 */
        if (size >= 4) {
            v = port->rx;
        } else if (size == 2) {
            v = port->rx & 0xFFFF;
        } else {
            v = port->rx & 0xFF;
        }
        port->rx = size >= 4 ? 0 : port->rx >> (8 * size);
        port->rx_bits = (port->rx_bits > 8 * (int)size) ?
                     port->rx_bits - 8 * size : 0;
        break;
    case ISPI_OFF_FIFO:
        v = 0x2 | (port->rx_bits ? 0x4 : 0);
        break;
    default:
        v = port->regs[offset >> 2];
        break;
    }

    qemu_log_mask(LOG_UNIMP, "bes.ispi: read  off=0x%03x -> 0x%08x\n",
                  (unsigned)offset, v);
    return v;
}

static void bes_ispi_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    BesIspiPort *port = opaque;

    qemu_log_mask(LOG_UNIMP, "bes.ispi: write off=0x%03x = 0x%08x\n",
                  (unsigned)offset, (unsigned)value);

    switch (offset) {
    case ISPI_OFF_DATA:
        bes_ispi_tx(port, (uint32_t)value, size);
        break;
    case ISPI_OFF_CNT_RST:
        port->tx = 0;                      /* 计数复位：丢弃收集状态 */
        port->tx_cnt = 0;
        break;
    case ISPI_OFF_INTC:
        break;                          /* 清中断：消费 */
    case ISPI_OFF_CTRL:
        port->ctrl = (uint32_t)value & ~0x2u;  /* bit1 恒报运行；片选等存下 */
        break;
    case ISPI_OFF_FIFO:
        break;                          /* 状态寄存器：只读 */
    default:
        port->regs[offset >> 2] = (uint32_t)value;
        break;
    }
}

static const MemoryRegionOps bes_ispi_ops = {
    .read = bes_ispi_read,
    .write = bes_ispi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void bes_ispi_reset(DeviceState *dev)
{
    BesIspiState *s = BES_ISPI(dev);

    for (unsigned i = 0; i < ARRAY_SIZE(s->ports); i++) {
        BesIspiPort *port = &s->ports[i];

        memset(port->regs, 0, sizeof(port->regs));
        memset(port->page, 0, sizeof(port->page));
        port->tx = port->tx_cnt = 0;
        port->rx = port->rx_bits = 0;
        port->ctrl = 0;
    }
    timer_del(&s->gpadc_timer);
    memset(s->regs_slave, 0, sizeof(s->regs_slave));
    if (s->best1600) {
        s->regs_slave[8][0] = 0x1600;
        /* O62 AP+0x1258 reads the chip ID in bits 15:4. 0x186
         * selects the PMU with GPIO IRQs (ITCM 0x566f4). */
        s->regs_slave[ISPI_CS_PMU][0] = 0x1860;
    } else {
        s->regs_slave[ISPI_CS_CHIPID][0] = 0x1700;  /* chip id 0x170 */
        s->regs_slave[ISPI_CS_PMU][0] = 0x18F0;     /* metal id 0x18F */
        s->regs_slave[ISPI_CS_PMU][1] = 0x0650;     /* PMU 1806P */
        /* pmu_boot_init tests the battery domain's first-power latch. */
        s->regs_slave[ISPI_CS_PMU][0x197] = BIT(11);
    }
    s->pmu_gpio_isr = 0;
    s->pwr_key_irq = 0;
    s->chg_events = 0;
    bes_ispi_pmu_irq_update(s);
}

static void bes_ispi_ac_on(void *opaque, int n, int level)
{
    BesIspiState *s = BES_ISPI(opaque);
    uint16_t cfg = s->regs_slave[ISPI_CS_PMU][BES_PMU_REG_CHARGER_CFG];

    if (s->ac_on != !!level) {
        s->ac_on = level;
        s->chg_events |= bes_charger_edge(cfg, level);
        bes_ispi_pmu_irq_update(s);
    }
}

/* hal_gpio 164 is active-low (bit 9 of PMU reg 0x5E, inverted by ROM) */
static void bes_ispi_pwr_key(void *opaque, int n, int level)
{
    BesIspiState *s = BES_ISPI(opaque);
    uint16_t edge = level ? 2 : 1;

    if (s->pwr_key == !level) {
        return;
    }
    s->pwr_key = !level;
    /* pmu_best1700.o: hal_pwrkey_set_irq uses bits 3:4 of 0x44.
     * pmu_pwrkey_irq_value_to_state extracts bits 10:11 of 0x5e. */
    if (s->regs_slave[ISPI_CS_PMU][0x44] & (edge << 3)) {
        s->pwr_key_irq |= edge << 10;
        bes_ispi_pmu_irq_update(s);
    }
}

static const Property bes_ispi_props[] = {
    DEFINE_PROP_BOOL("best1600", BesIspiState, best1600, false),
    DEFINE_PROP_UINT32("gpadc-ch0-mv", BesIspiState, gpadc_mv[0], 0),
    DEFINE_PROP_UINT32("gpadc-ch1-mv", BesIspiState, gpadc_mv[1], 0),
    DEFINE_PROP_UINT32("gpadc-ch2-mv", BesIspiState, gpadc_mv[2], 0),
    DEFINE_PROP_UINT32("gpadc-ch3-mv", BesIspiState, gpadc_mv[3], 0),
    DEFINE_PROP_UINT32("gpadc-ch4-mv", BesIspiState, gpadc_mv[4], 0),
    DEFINE_PROP_UINT32("gpadc-ch5-mv", BesIspiState, gpadc_mv[5], 0),
    DEFINE_PROP_UINT32("gpadc-ch6-mv", BesIspiState, gpadc_mv[6], 0),
    DEFINE_PROP_UINT32("gpadc-ch7-mv", BesIspiState, gpadc_mv[7], 0),
};

static void bes_ispi_realize(DeviceState *dev, Error **errp)
{
    BesIspiState *s = BES_ISPI(dev);

    timer_init_ns(&s->gpadc_timer, QEMU_CLOCK_VIRTUAL,
                  bes_ispi_gpadc_done, s);
    for (unsigned i = 0; i < (s->best1600 ? 2 : 1); i++) {
        BesIspiPort *port = &s->ports[i];

        port->owner = s;
        memory_region_init_io(&port->iomem, OBJECT(dev), &bes_ispi_ops, port,
                              i ? "bes.ispi.bth" : "bes.ispi", 0x1000);
        sysbus_init_mmio(SYS_BUS_DEVICE(dev), &port->iomem);
    }
    qdev_init_gpio_out_named(dev, s->pmu_out, "pmu-gpio-out",
                             BES_ISPI_PMU_GPIOS);
    qdev_init_gpio_in_named(dev, bes_ispi_pmu_gpio_in, "pmu-gpio",
                            BES_ISPI_PMU_GPIOS);
    qdev_init_gpio_in_named(dev, bes_ispi_ac_on, "ac-on", 1);
    qdev_init_gpio_in_named(dev, bes_ispi_pwr_key, "pwr-key", 1);
    qdev_init_gpio_out_named(dev, &s->pmu_irq, "pmu-irq", 1);
}

static void bes_ispi_unrealize(DeviceState *dev)
{
    timer_del(&BES_ISPI(dev)->gpadc_timer);
}

static void bes_ispi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = bes_ispi_realize;
    dc->unrealize = bes_ispi_unrealize;
    device_class_set_props(dc, bes_ispi_props);
    device_class_set_legacy_reset(dc, bes_ispi_reset);
}

static const TypeInfo bes_ispi_info = {
    .name = TYPE_BES_ISPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BesIspiState),
    .class_init = bes_ispi_class_init,
};

static void bes_ispi_register_types(void)
{
    type_register_static(&bes_ispi_info);
}

type_init(bes_ispi_register_types)
