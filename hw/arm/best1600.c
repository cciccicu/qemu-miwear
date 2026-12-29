/*
 * BEST1600: Cortex-M55 SYS / M33 BTH. SYS is on the 0x5 bus and BTH
 * on the 0x4 bus (reversed on BEST1700). IRQ assignments from
 * platform/cmsis/inc/best1600.h, peripheral tables in N62 4.8.0.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/irq.h"
#include "hw/arm/armv7m.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/multiprocessing.h"
#include "qemu/bswap.h"
#include "hw/arm/bes_board.h"
#include "hw/arm/bes_m55.h"
#include "hw/misc/bes_image.h"
#include "hw/misc/bes_flash.h"
#include "hw/misc/best1700_cmu.h"
#include "hw/misc/bes_mailbox.h"
#include "hw/misc/bes_ispi.h"
#include "hw/misc/bes_psram.h"
#include "hw/misc/bes_dma.h"
#include "hw/misc/bes_i2c.h"
#include "hw/ssi/pl022.h"
#include "hw/ssi/ssi.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/bes_gpio.h"
#include "hw/misc/bes_cmu.h"
#include "hw/misc/cw2215.h"
#include "hw/misc/bes_lcdc.h"
#include "hw/misc/unimp.h"
#include "chardev/char-fe.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "system/reset.h"

typedef struct Best1600State {
    ARMv7MState *ap;
    ARMv7MState *bth;
    ARMv7MState *sens;
    Best1700CmuState *aon;
    Clock *refclk;
    MemoryRegion itcm;
    BesImage tee;
    Clock *clk;
} Best1600State;

static Best1600State sys;

static void best1600_reset(MachineState *ms)
{
    CPUARMState *env = &sys.ap->cpu->env;
    uint32_t *vec = memory_region_get_ram_ptr(&sys.itcm);

    vec[0] = cpu_to_le32(sys.tee.msp);
    vec[1] = cpu_to_le32(sys.tee.entry | 1);
    cpu_reset(CPU(sys.bth->cpu));
    cpu_reset(CPU(sys.sens->cpu));
    cpu_reset(CPU(sys.ap->cpu));
    env->v7m.cpacr[M_REG_S] |= 0x00f00000;
    env->v7m.cpacr[M_REG_NS] |= 0x00f00000;
}

static MemoryRegion *ram(MemoryRegion *bus, uint32_t addr, uint32_t size,
                         const char *name)
{
    MemoryRegion *r = g_new0(MemoryRegion, 1);

    memory_region_init_ram(r, NULL, name, size, &error_fatal);
    memory_region_add_subregion(bus, addr, r);
    return r;
}

static void alias(MemoryRegion *bus, uint32_t addr, MemoryRegion *r)
{
    MemoryRegion *a = g_new0(MemoryRegion, 1);

    memory_region_init_alias(a, NULL, memory_region_name(r), r, 0,
                             memory_region_size(r));
    memory_region_add_subregion(bus, addr, a);
}

static void map_device(DeviceState *dev, uint32_t base)
{
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
}

static void dual_timer(uint32_t base, uint32_t freq,
                       qemu_irq irq0, qemu_irq irq1)
{
    DeviceState *tmr = qdev_new("sp804");

    qdev_prop_set_uint32(tmr, "freq0", freq);
    qdev_prop_set_uint32(tmr, "freq1", freq);
    qdev_prop_set_bit(tmr, "split-irq", true);
    qdev_prop_set_bit(tmr, "count-zero", true);
    map_device(tmr, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(tmr), 0, irq0);
    sysbus_connect_irq(SYS_BUS_DEVICE(tmr), 1, irq1);
}

static void timer_block(DeviceState *cpu, uint32_t base, uint32_t freq, int irq)
{
    dual_timer(base, freq, qdev_get_gpio_in(cpu, irq),
               qdev_get_gpio_in(cpu, irq + 1));
}

static DeviceState *serial_port(DeviceState *cpu, uint32_t base, int irq, int index)
{
    DeviceState *uart = qdev_new("pl011");

    if (serial_hd(index)) {
        qdev_prop_set_chr(uart, "chardev", serial_hd(index));
    }
    qdev_connect_clock_in(uart, "clk", sys.clk);
    map_device(uart, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(uart), 0, qdev_get_gpio_in(cpu, irq));
    return uart;
}

/* Both AP and TEE boot from the non-cacheable alias. The AP's FLASH_SIZE
 * excludes its offset and the reserved sectors; TEE describes the full NOR. */
static void sys_nor(MachineState *ms, MemoryRegion *bus, BesImage *ap)
{
    g_autofree char *tee = bes_machine_tee_image(ms);
    BesImage *t = &sys.tee;
    DeviceState *fc = qdev_new(TYPE_BES_FLASH);
    MemoryRegion *storage;
    uint8_t *bytes;

    if (!tee) {
        error_report("best1600: vela_tee.bin is required");
        exit(1);
    }
    bes_image_load(t, tee, &error_fatal);
    if (strcmp(t->chip, ap->chip) || t->flash_base != ap->flash_base ||
        t->flash_size != 16 * MiB || t->ota_code_offset >= ap->ota_code_offset ||
        t->size > ap->ota_code_offset - t->ota_code_offset ||
        ap->ota_code_offset >= t->flash_size ||
        ap->size > t->flash_size - ap->ota_code_offset) {
        error_report("best1600: inconsistent AP and TEE flash layout");
        exit(1);
    }
    qdev_prop_set_uint32(fc, "size", t->flash_size);
    qdev_prop_set_uint32(fc, "jedec-id", 0xc86017);
    if (BES_MACHINE(ms)->flash_image) {
        qdev_prop_set_string(fc, "image", BES_MACHINE(ms)->flash_image);
    }
    map_device(fc, 0x50190000);
    storage = bes_flash_storage(BES_FLASH(fc));
    bytes = bes_flash_data(BES_FLASH(fc));
    memcpy(bytes + t->ota_code_offset, t->data, t->size);
    memcpy(bytes + ap->ota_code_offset, ap->data, ap->size);
    alias(bus, ap->flash_base, storage);
    alias(bus, ap->flash_nc_base, storage);
}

/* AP writes BTH_VTOR and SENS_VTOR, populates the two reset vectors in
 * shared RAM and releases the two cores via AON_CMU+0xcc. */
static void best1600_run(void *opaque, int offset, int level)
{
    ARMCPU *cpu = opaque;
    uint64_t id = arm_cpu_mp_affinity(cpu);

    if (level && cpu->power_state == PSCI_OFF) {
        cpu->init_svtor = sys.aon->regs[offset / 4] & ~0x7fu;
        arm_set_cpu_on_and_reset(id);
    } else if (!level && cpu->power_state != PSCI_OFF) {
        arm_set_cpu_off(id);
    }
}

static ARMv7MState *peer(MachineState *ms, const char *name, int vtor)
{
    DeviceState *dev = qdev_new(TYPE_ARMV7M);
    MemoryRegion *bus = g_new0(MemoryRegion, 1);
    g_autofree char *pin = g_strdup_printf("%s-run", name);

    object_property_add_child(OBJECT(ms), name, OBJECT(dev));
    qdev_prop_set_uint32(dev, "num-irq", 64);
    qdev_prop_set_uint8(dev, "num-prio-bits", 3);
    qdev_prop_set_string(dev, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
    qdev_prop_set_bit(dev, "start-powered-off", true);
    qdev_connect_clock_in(dev, "cpuclk", sys.clk);
    qdev_connect_clock_in(dev, "refclk", sys.refclk);
    memory_region_init_alias(bus, NULL, name, get_system_memory(), 0, 1ull << 32);
    object_property_set_link(OBJECT(dev), "memory", OBJECT(bus), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    qdev_connect_gpio_out_named(DEVICE(sys.aon), pin, 0,
        qemu_allocate_irq(best1600_run, ARMV7M(dev)->cpu, vtor));
    return ARMV7M(dev);
}

static void best1600_peers(MachineState *ms, MemoryRegion *bus)
{
    DeviceState *fc = qdev_new(TYPE_BES_FLASH);
    const char *image = BES_MACHINE(ms)->sensor_nor;
    MemoryRegion *flash;

    if (!image) {
        error_report("best1600: sensor-nor= requires the BTH NOR image");
        exit(1);
    }
    qdev_prop_set_uint32(fc, "size", 4 * MiB);
    qdev_prop_set_uint32(fc, "jedec-id", 0xc86016);
    qdev_prop_set_string(fc, "image", image);
    map_device(fc, 0x40140000);
    flash = bes_flash_storage(BES_FLASH(fc));
    alias(bus, 0x30000000, flash);
    alias(bus, 0x34000000, flash);
    alias(bus, 0x10000000, flash);
    alias(bus, 0x14000000, flash);

    sys.bth = peer(ms, "bth", 0xd8);
    sys.sens = peer(ms, "sens", 0xac);
    timer_block(DEVICE(sys.bth), 0x40002000, 6000000, 12);
    timer_block(DEVICE(sys.bth), 0x40010000, 16384, 27);
    timer_block(DEVICE(sys.sens), 0x58002000, 16384, 8);
    timer_block(DEVICE(sys.sens), 0x58003000, 6000000, 19);
    serial_port(DEVICE(sys.bth), 0x4000b000, 17, 2);
    serial_port(DEVICE(sys.bth), 0x4000c000, 18, 3);
    serial_port(DEVICE(sys.sens), 0x5800c000, 13, 4);
}

static I2CBus *i2c_port(DeviceState *cpu, uint32_t base, int irq)
{
    DeviceState *i2c = qdev_new(TYPE_BES_I2C);

    map_device(i2c, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(i2c), 0, qdev_get_gpio_in(cpu, irq));
    return I2C_BUS(qdev_get_child_bus(i2c, "i2c"));
}

static void sens_motion(MachineState *ms, const BesBoard *board,
                        MemoryRegion *bus, DeviceState *gpio)
{
    /* N62 SENS hal_dma_open at 0x67e87c enables NVIC 2. RX and TX
     * requests are selected by bits 1..5 / 6..10 of channel config. */
    DeviceState *sens_dma = qdev_new(TYPE_BES_DMA);

    object_property_set_link(OBJECT(sens_dma), "downstream", OBJECT(bus),
                             &error_fatal);
    map_device(sens_dma, 0x58120000);
    sysbus_connect_irq(SYS_BUS_DEVICE(sens_dma), 0,
                       qdev_get_gpio_in(DEVICE(sys.sens), 2));
    for (int i = 0; i < 2; i++) {
        DeviceState *spi = qdev_new(TYPE_PL022);
        int req = 6 + 2 * i;

        qdev_prop_set_bit(spi, "bes-ssp", true);
        map_device(spi, 0x58009000 + i * 0x1000);
        for (int j = 0; j < 2; j++) {
            qdev_connect_gpio_out_named(spi, "dma", j,
                qdev_get_gpio_in_named(sens_dma, "dma-req", req + j));
        }
        qdev_connect_gpio_out_named(sens_dma, "tx-done", req + 1,
            qdev_get_gpio_in_named(spi, "tx-done", 0));
        if (board->imu.bus == i) {
            DeviceState *imu = ssi_create_peripheral(PL022(spi)->ssi,
                                                     board->imu.type);

            qdev_connect_gpio_out_named(spi, "cs0", 0,
                qdev_get_gpio_in_named(imu, SSI_GPIO_CS, 0));
            qdev_connect_gpio_out(imu, 0,
                                  qdev_get_gpio_in(gpio, board->imu.irq_gpio));
            BES_MACHINE(ms)->imu_input = OBJECT(imu);
        }
    }
}

static void best1600_init(MachineState *ms, BesImage *img, const BesBoard *board)
{
    MemoryRegion *bus = get_system_memory();
    MemoryRegion *dtcm, *psram;
    DeviceState *ap, *psramc;
    I2CBus *i2c[2], *sens_i2c[5];
    /* hal_i2c: N62 sensor table 0x206a7464. */
    static const uint8_t sens_irq[] = { 10, 21, 42, 43, 0 };
    int i;
    static const uint16_t mpc_pages[] = {
        0x40, 0x42, 0x44, 0x46, 0x4a, 0x4c, 0x4e, 0x50, 0x51, 0x52, 0x53,
        0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x5b,
    };

    sys.clk = clock_new(OBJECT(ms), "SYSCLK");
    clock_set_hz(sys.clk, 208000000);
    /* SysTick selects the external 32.768 kHz oscillator divided by 2.
     * N62: lower half freq=0x4000, CSR=3, RVR=16 for a 1 ms tick. */
    Clock *refclk = clock_new(OBJECT(ms), "REFCLK");
    clock_set_hz(refclk, 16384);
    sys.refclk = refclk;
    ap = bes_m55_create(ms, bus, sys.clk, refclk, 80, TYPE_BEST1600_IDAU);
    sys.ap = ARMV7M(ap);
    memory_region_init_ram(&sys.itcm, NULL, "best1600.itcm", 2 * MiB, &error_fatal);
    memory_region_add_subregion(bus, 0, &sys.itcm);
    alias(bus, 0x04000000, &sys.itcm);
    dtcm = ram(bus, 0x20000000, 8 * MiB, "best1600.dtcm");
    alias(bus, 0x24000000, dtcm);
    MemoryRegion *ramx = g_new0(MemoryRegion, 1);

    memory_region_init_alias(ramx, NULL, "best1600.ramx", dtcm, 2 * MiB, 6 * MiB);
    memory_region_add_subregion(bus, 0x00200000, ramx);
    create_unimplemented_device("sensor", 0x58000000, 4 * MiB);
    psram = ram(bus, 0x38000000, 32 * MiB, "best1600.psram");
    alias(bus, 0x18000000, psram);
    alias(bus, 0x3c000000, psram);
    alias(bus, 0x1c000000, psram);

    for (i = 0; i < 2; i++) {
        uint32_t base = 0x40000000 + 0x10000000 * i;
        MemoryRegion *secure = g_new0(MemoryRegion, 1);

        create_unimplemented_device(i ? "sys" : "bth", base, 64 * MiB);
        memory_region_init_alias(secure, NULL, "best1600.sec", bus, base,
                                 64 * MiB);
        memory_region_add_subregion(bus, base + 0x04000000, secure);
    }
    for (i = 0; i < ARRAY_SIZE(mpc_pages); i++) {
        bes_m55_add_mpc(bus, 0x50000000 + 0x1000 * mpc_pages[i]);
    }
    sys_nor(ms, bus, img);
    psramc = qdev_new(TYPE_BES_PSRAM);
    qdev_prop_set_uint32(psramc, "version", 4);
    qdev_prop_set_uint64(psramc, "psram-ptr",
                         (uint64_t)(uintptr_t)memory_region_get_ram_ptr(psram));
    qdev_prop_set_uint32(psramc, "psram-size", memory_region_size(psram));
    map_device(psramc, 0x50188000);
    sysbus_mmio_map(SYS_BUS_DEVICE(psramc), 1, 0x50180000);

    DeviceState *cmu = qdev_new(TYPE_BEST1600_CMU);

    map_device(cmu, 0x50000000);
    qdev_connect_gpio_out_named(cmu, "tz-trigger", 4, qdev_get_gpio_in(ap, 42));
    best1600_audio_link(dtcm, qdev_get_gpio_in_named(cmu, "dsp-rx", 0));
    /* SYS2DSP channels 2/3 are the secure -> NS and NS -> secure triggers. */
    qdev_connect_gpio_out_named(cmu, "tz-trigger", 6, qdev_get_gpio_in(ap, 44));
    qdev_connect_gpio_out_named(cmu, "tz-trigger", 7, qdev_get_gpio_in(ap, 45));
    sys.aon = BEST1700_CMU(qdev_new(TYPE_BEST1600_AONCMU));
    map_device(DEVICE(sys.aon), 0x40080000);
    best1600_peers(ms, bus);
    DeviceState *bth_cmu = qdev_new(TYPE_BES_CMU);

    qdev_prop_set_bit(bth_cmu, "lpu-gated", true);
    map_device(bth_cmu, 0x40000000);
    ram(bus, BES_M33_BT_RAM_BASE, 64 * KiB, "best1600.bt_ram");
    ram(bus, BES_M33_BT_EXCH_BASE, BES_M33_BT_EXCH_SIZE, "best1600.bt_exch");
    bes_m33_btss(ms, DEVICE(sys.bth), bth_cmu, bus, true);
    map_device(qdev_new(TYPE_BEST1600_SUBCMU), 0x58000000);
    best1600_mailboxes(ap, DEVICE(sys.bth), DEVICE(sys.sens));
    DeviceState *ispi = qdev_new(TYPE_BES_ISPI);
    qdev_prop_set_bit(ispi, "best1600", true);
    bes_m55_gpadc(board, ispi);
    map_device(ispi, 0x5000a000);
    sysbus_mmio_map(SYS_BUS_DEVICE(ispi), 1, 0x40009000);
    timer_block(ap, 0x50002000, 6000000, 24);
    timer_block(ap, 0x50003000, 6500000, 26);
    timer_block(ap, 0x50004000, 16000, 28);
    /* AON TIMER0 is shared. O62 AP+0x573224 registers channel 0
     * (IRQ30); CP+0xe6f60 registers channel 1 (IRQ46). Each drives
     * wakeups while its CPU's SysTick is stopped in deep sleep. */
    dual_timer(0x40083000, 16384, qdev_get_gpio_in(ap, 30),
               qdev_get_gpio_in(DEVICE(sys.bth), 46));
    DeviceState *console = serial_port(ap, 0x5000b000, 23, 0);
    serial_port(ap, 0x5000c000, 32, 1);

    /* N62 HAL DMA table at AP+0x7720a0: AUDMA and GPDMA; UART0 RX/TX
     * occupies GPDMA channels 9/10. */
    for (i = 0; i < 2; i++) {
        DeviceState *dma = qdev_new(TYPE_BES_DMA);

        object_property_set_link(OBJECT(dma), "downstream", OBJECT(bus),
                                 &error_fatal);
        map_device(dma, 0x501a0000 + 0x10000 * i);
        sysbus_connect_irq(SYS_BUS_DEVICE(dma), 0, qdev_get_gpio_in(ap, 35 + i));
        if (i == 1) {
            qemu_irq_raise(qdev_get_gpio_in_named(dma, "dma-req", 10));
            qdev_connect_gpio_out_named(console, "dma-rx", 0,
                qdev_get_gpio_in_named(dma, "dma-req", 9));
        }
    }
    /* eMMC SDR, 52 MHz x 4 data bits. */
    bes_m55_emmc(bus, 0x50150000, qdev_get_gpio_in(ap, 19),
                 0x16000001, 26000000);

    DeviceState *gpio = qdev_new(TYPE_BES_GPIO);

    /* N62 hal_gpio_pin_to_bank: 24 AON, 32 + 24 SYS. Only AON
     * sources use PSC. SYS reports RAW_INTSTATUS to the same ISR. */
    qdev_prop_set_uint32(gpio, "first-width", 24);
    qdev_prop_set_uint32(gpio, "psc-banks", 1);
    qdev_prop_set_uint32(gpio, "psc-size", 0x200);
    qdev_prop_set_uint32(gpio, "psc-en0", 0xfc);
    qdev_prop_set_uint32(gpio, "psc-st0", 0x108);
    /* On BEST1600 the secondary PSC route belongs to SENS. */
    qdev_prop_set_uint32(gpio, "bth-en0", 0x144);
    qdev_prop_set_uint32(gpio, "bth-st0", 0x150);
    map_device(gpio, 0x40081000);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 1, 0x50011000);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 2, 0x50020000);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 3, 0x40085000);
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0, qdev_get_gpio_in(ap, 22));
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 1,
                       qdev_get_gpio_in(DEVICE(sys.sens), 31));
    DeviceState *lcdc = qdev_new(TYPE_BES_LCDC);

    /* 1600 lcd_irq checks transfer 0 / 1 in bits 31 / 30 only
     * (N62 AP+0x4c23ce), not the second output in bits 27 / 26. */
    qdev_prop_set_bit(lcdc, "primary-output", true);
    bes_m55_display(ms, board, lcdc, bus, 0x501c0000, 0x501f0000,
                    qdev_get_gpio_in(ap, 0), qdev_get_gpio_in(ap, 1),
                    board->lcd_te_gpio < 0 ? NULL :
                    qdev_get_gpio_in(gpio, board->lcd_te_gpio));
    bes_m55_gpu(bus, 0x501e0000, bus, qdev_get_gpio_in(ap, 13), 0x1001, 0x40c);
    qdev_connect_gpio_out_named(ispi, "pmu-irq", 0, qdev_get_gpio_in(ap, 16));
    for (i = 0; i < ARRAY_SIZE(i2c); i++) {
        i2c[i] = i2c_port(ap, 0x50006000 + i * 0x1000, i ? 61 : 8);
    }
    for (i = 0; i < ARRAY_SIZE(sens_i2c); i++) {
        sens_i2c[i] = i2c_port(DEVICE(sys.sens), 0x58004000 + i * 0x1000,
                               sens_irq[i]);
        bes_board_sensor_i2c(BES_MACHINE(ms), i, sens_i2c[i]);
    }
    bes_m55_keys(board, gpio, ispi, 82, 142);
    bes_board_panel_devices(BES_MACHINE(ms), i2c, gpio, lcdc, 80, ispi, 82);
    if (board->imu.type) {
        sens_motion(ms, board, bus, gpio);
    }
    if (board->gauge.type) {
        I2CSlave *gauge = i2c_slave_create_simple(sens_i2c[board->gauge.bus],
                                                   board->gauge.type,
                                                   board->gauge.addr);
        BesBatteryLinks battery = {
            .gauge = CW2215(gauge),
            .ac_on = qdev_get_gpio_in_named(ispi, "ac-on", 0),
        };

        bes_machine_attach_battery(ms, &battery);
    }
}

static const BesSoc best1600_soc = {
    .chip = "best1600",
    .init = best1600_init,
    .reset = best1600_reset,
};

static void best1600_register(void)
{
    bes_soc_register(&best1600_soc);
}
type_init(best1600_register)
