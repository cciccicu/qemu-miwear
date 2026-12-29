/*
 * Marconi sensor processor (SP), private SRAM view and reset control.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "target/arm/arm-powerctl.h"
#include "t1.h"

void xring_sensor_init(XRingState *s)
{
    XRingSensor *sp = &s->sensor;
    DeviceState *mcu;
    Clock *clk;

    if (!sp->enabled) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(sp->ssi); i++) {
        xring_ssi_init(s, &sp->ssi[i], 0x4c0a0000 + 0x10000 * i,
                        i == XRING_IMU_SSI ? xring_imu_transfer : NULL);
    }
    memory_region_init(&sp->view, OBJECT(s), "xring.sp", 1ull << 32);
    memory_region_init_alias(&sp->sram, OBJECT(s), "xring.sp-sram",
                             &s->aon.ram, 0, memory_region_size(&s->aon.ram));
    memory_region_add_subregion(&sp->view, 0, &sp->sram);
    memory_region_init_alias(&sp->aon, OBJECT(s), "xring.sp-aon",
                             &s->aon.ram, 0, memory_region_size(&s->aon.ram));
    memory_region_add_subregion(&sp->view, 0x22000000, &sp->aon);
    memory_region_init_alias(&sp->bus, OBJECT(s), "xring.sp-peripherals",
                             &s->apb, 0, memory_region_size(&s->apb));
    memory_region_add_subregion(&sp->view, XR_APB, &sp->bus);
    memory_region_init_alias(&sp->map, OBJECT(s), "xring.sp-map",
                             &s->ddr.ram, 0, 4096);
    memory_region_add_subregion(&sp->view, XR_DDR, &sp->map);
    clk = clock_new(OBJECT(s), "spclk");
    clock_set_hz(clk, 100000000);
    object_initialize_child(OBJECT(s), "sp", &sp->cpu, TYPE_ARMV7M);
    mcu = DEVICE(&sp->cpu);
    qdev_prop_set_uint32(mcu, "num-irq", 160);
    qdev_prop_set_uint8(mcu, "num-prio-bits", 4);
    qdev_prop_set_string(mcu, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
    qdev_prop_set_bit(mcu, "start-powered-off", true);
    qdev_connect_clock_in(mcu, "cpuclk", clk);
    qdev_connect_clock_in(mcu, "refclk", clk);
    object_property_set_link(OBJECT(mcu), "memory", OBJECT(&sp->view),
                             &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(mcu), &error_fatal);
    /* IRQ 18 in the NuttX vector table, for mailbox destination 3. */
    s->mailbox[3].irq = qdev_get_gpio_in(mcu, 2);
    /* The two AON GPIO banks route each pin to the AP or the SP. */
    s->gpio[0].sensor_irq = qdev_get_gpio_in(mcu, 0);
    s->gpio[1].sensor_irq = qdev_get_gpio_in(mcu, 1);
    xring_imu_init(s);
    xring_sensor_i2c_init(s);
    xring_gnss_init(s);
}

/*
 * The TEE chooses the VTOR after the original AP has loaded the SP
 * partition into shared SRAM. Do not preload a second copy in QEMU.
 */
void xring_sensor_control(XRingState *s, uint32_t base, uint32_t value)
{
    XRingSensor *sp = &s->sensor;
    ARMCPU *cpu = sp->cpu.cpu;
    uint32_t vtor = (base & 0x1ffff) << 7;
    int ret;

    if (!cpu || !(value & BIT(0)) || cpu->power_state != PSCI_OFF) {
        return;
    }
    if (!vtor || vtor + 8 > memory_region_size(&s->aon.ram)) {
        qemu_log_mask(LOG_GUEST_ERROR, "xring-sp: bad VTOR %x\n", vtor);
        return;
    }
    cpu->init_svtor = vtor;
    ret = arm_set_cpu_on_and_reset(arm_cpu_mp_affinity(cpu));
    info_report("xring-sp release vtor=0x%x ret=%d", vtor, ret);
}
