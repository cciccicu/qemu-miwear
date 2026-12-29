/*
 * Xiaomi XRING T1 (Marconi) application processor.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_XRING_T1_H
#define HW_ARM_XRING_T1_H

#include "hw/core/boards.h"
#include "hw/arm/armv7m.h"
#include "target/arm/cpu.h"
#include "chardev/char-fe.h"
#include "qemu/timer.h"
#include "qemu/fifo8.h"
#include "hw/core/irq.h"
#include "ui/console.h"
#include "ui/input.h"

#define TYPE_XRING_MACHINE MACHINE_TYPE_NAME("xring-t1")
OBJECT_DECLARE_SIMPLE_TYPE(XRingState, XRING_MACHINE)

#define XR_DDR        0x60000000u
#define XR_ALIAS      0x10000000u
#define XR_APB        0x40000000u
#define XR_UART       0x4a030000u
#define XR_SYSCLK     400000000u
#define XR_AONCLK     32768

typedef struct XRingBoard {
    const char *name;
    uint16_t width, height;
    uint16_t adc_straps[2]; /* AUXADC inputs 3 and 4 */
    uint32_t display_id;
    bool da9168, mspc120, sn220;
    bool crown_spi, crown_y, bmi270, stk31850, sh8601z;
    unsigned num_keys;
    QKeyCode keys[2]; /* In PMIC latch order */
} XRingBoard;

typedef struct XRingBank {
    MemoryRegion ram;
    MemoryRegion alias;
} XRingBank;

typedef struct XRingPvt {
    QEMUTimer clock;
    qemu_irq irq;
    uint32_t reg[0x54 / 4];
    uint16_t input, sample;
    uint64_t samples, reads;
} XRingPvt;

typedef struct XRingTimer {
    MemoryRegion iomem;
    QEMUTimer clock;
    qemu_irq line;
    uint64_t load, count, latch, irqs;
    int64_t start;
    uint32_t ctrl;
    bool pending, aon;
} XRingTimer;

#define XR_NGPIO 5
typedef struct XRingGPIO {
    MemoryRegion mmio;
    qemu_irq irq, sensor_irq;
    uint32_t base, route, mask;
    uint32_t regs[0x80 / 4];
    uint32_t pins, edges, driven;
    qemu_irq output[32];
} XRingGPIO;

#define XR_DPU 0x40302000u
#define XR_DSI 0x40e00000u
typedef struct XRingPanel {
    uint32_t dpu[128];
    uint32_t dsi[128];
    uint32_t submitted, rejected;
    bool pll, clock_ulps, data_ulps;
    uint32_t response;
    unsigned rx_len;
    uint8_t payload[1024];
    unsigned tx_len;
    uint32_t packets;
    bool awake, enabled, idle, te;
    bool power, reset_n, valid_frame;
    uint16_t brightness;
    uint8_t hbm_mode, hbm_level;
} XRingPanel;

typedef struct XRingUART {
    MemoryRegion io;
    XRingState *soc;
    uint32_t regs[64];
    qemu_irq irq;
    Fifo8 rx;
    uint16_t divisor;
    bool thre;
    bool is_hci;
} XRingUART;

typedef struct XRingSSI XRingSSI;
typedef uint8_t (*XRingTransfer)(XRingSSI *, uint8_t, uint32_t);

struct XRingSSI {
    MemoryRegion io;
    XRingState *soc;
    XRingTransfer transfer;
    hwaddr base;
    uint32_t regs[0x100 / 4];
    unsigned head, queued;
    uint32_t frame;
    uint8_t fifo[64];
};

typedef struct XRingCrown {
    uint8_t regs[128], addr, bits, shift;
    bool clk, writing;
    int16_t motion, pending;
    uint64_t reads, samples, events;
} XRingCrown;

typedef struct XRingRadio XRingRadio;

#define XRING_IMU_SSI 1

typedef struct XRingIMU {
    uint8_t regs[128], command;
    uint8_t bank[65536];
    unsigned init_bytes, tail_pos, partial;
    uint32_t phase;
    uint32_t tail_time;
    uint64_t reads, writes, samples, drained;
    uint8_t fifo[2048];
    unsigned head, used, packet;
    int32_t gravity[3]; /* mg */
    int32_t omega[3];   /* millidegrees per second */
    uint64_t gyro_samples, gyro_data_reads;
    uint64_t config_frames, range_reads;
    uint8_t config_pending, config_changed, skipped;
    bool skip_header;
    uint64_t dropped;
} XRingIMU;

typedef struct XRingSensor {
    ARMv7MState cpu;
    bool enabled;
    XRingTimer tick;
    XRingSSI ssi[3];
    XRingIMU imu;
    struct XRingGNSS *gnss;
    struct XRingMag *mag;
    struct XRingBaro *baro;
    QEMUTimer sample;
    MemoryRegion view, sram, bus, map, aon;
} XRingSensor;

struct XRingState {
    MachineState parent;
    char *profile;
    const XRingBoard *board;
    ARMv7MState cpu;
    XRingSensor sensor;
    XRingBank ddr, aon, dsp, graphics;
    MemoryRegion apb, apb_s, dwt;
    XRingTimer tick, secure_tick;
    struct {
        qemu_irq irq;
        uint32_t enable[2], pending[2];
        uint64_t received, cleared;
    } mailbox[5];
    XRingPanel panel;
    QemuConsole *con;
    uint32_t *gram;
    QEMUTimer te_clock;
    QEMUTimer frame_clock;
    qemu_irq dpu_irq;
    XRingGPIO gpio[XR_NGPIO];
    qemu_irq touch_irq, nfc_irq;
    uint32_t touch_version, nfc_version;
    bool nfc_ready;
    uint64_t nfc_ready_edges;
    XRingPvt pvt;
    uint16_t pmic[0x2000 / 4];
    qemu_irq pmic_irq, key_irq[2];
    bool key_down[2];
    uint64_t key_edges, vbus_edges;
    bool vbus;
    struct {
        uint16_t mv, load_ma;
        int net_ma;
        int64_t tick;
        uint64_t in, out;
    } gauge;
    struct XRingCharger *charger;
    QEMUTimer adc_clock;
    int64_t rtc_epoch;
    uint32_t rtc_latched;
    uint64_t adc_samples;
    XRingSSI crown_ssi;
    XRingCrown crown;
    qemu_irq crown_clk;
    GHashTable *registers;
    CharFrontend serial;
    XRingUART uart[2];
    XRingRadio *radio;
    struct XRingHaptic *haptic;
    struct XRingLight *light;
    struct XRingMerak *merak;
    uint64_t te_hash, te_failed, trng_fills;
    uint64_t commands, events, acl_tx, acl_rx;
    uint64_t last_page_ms, page_interval_ms;
    uint64_t adsp_messages, mixer_requests, adsp_errors;
    uint32_t ap, tee, tee_size;
    uint64_t writes, reads, tx;
    uint32_t last_reg, last_pc, repeats;
    uint64_t last_frame_ms, frames;
    bool visible;
};

void xring_merak_init(XRingState *s);
void xring_merak_reset(XRingState *s);
void xring_merak_cleanup(XRingState *s);
void xring_uart_init(XRingState *s);
void xring_uart_reset(XRingState *s);
void xring_uart_cleanup(XRingState *s);
void xring_uart_receive(XRingUART *u, const uint8_t *data, size_t len);
bool xring_adsp_kick(XRingState *s);
void xring_radio_init(XRingState *s);
void xring_radio_reset(XRingState *s);
void xring_radio_cleanup(XRingState *s);
void xring_radio_tx(XRingState *s, uint8_t byte);
void xring_radio_accept(XRingState *s);
uint32_t xring_pmic_read(XRingState *s, uint32_t reg);
void xring_pmic_write(XRingState *s, uint32_t reg, uint32_t value);
void xring_pmic_init(XRingState *s);
void xring_pvt_init(XRingState *s);
uint32_t xring_pvt_read(XRingState *s, uint32_t offset);
void xring_pvt_write(XRingState *s, uint32_t offset, uint32_t value);
void xring_pvt_reset(XRingState *s);
void xring_pvt_status(XRingState *s, QDict *d);
void xring_ssi_init(XRingState *s, XRingSSI *ssi, hwaddr base,
                    XRingTransfer transfer);
void xring_ssi_reset(XRingSSI *ssi);
void xring_axes(QDict *d, const char *name, const int32_t axes[3]);
void xring_mag_field(XRingState *s, const int32_t nt[3]);
void xring_imu_init(XRingState *s);
void xring_baro_init(XRingState *s, I2CBus *bus);
void xring_baro_status(XRingState *s, QDict *d);
void xring_mag_init(XRingState *s, I2CBus *bus);
void xring_mag_status(XRingState *s, QDict *d);
void xring_imu_reset(XRingState *s);
uint8_t xring_imu_transfer(XRingSSI *bus, uint8_t value, uint32_t frame);
void *xring_flash(const char *name, size_t *length);
void xring_gnss_init(XRingState *s);
void xring_gnss_reset(XRingState *s);
void xring_gnss_cleanup(XRingState *s);
void xring_gnss_status(XRingState *s, QDict *d);
void xring_sensor_init(XRingState *s);
void xring_sensor_control(XRingState *s, uint32_t base, uint32_t value);
void xring_pmic_reset(XRingState *s);
void xring_pmic_vbus(XRingState *s, bool online);
void xring_charger_init(XRingState *s, I2CBus *bus);
void xring_charger_status(XRingState *s, QDict *d);
int xring_charger_ma(XRingState *s);
void xring_gauge_update(XRingState *s);
void xring_gauge_status(XRingState *s, QDict *d);
void xring_crown_init(XRingState *s);
void xring_crown_reset(XRingState *s);
bool xring_gpio_output(XRingState *s, unsigned pin, bool *level);
void xring_gpio_init(XRingState *s);
void xring_gpio_reset(XRingState *s);
void xring_gpio_route(XRingState *s, uint32_t addr, uint32_t value);
void xring_gpio_set(XRingState *s, unsigned pin, bool state);
void xring_gpio_input(void *opaque, int pin, int level);
void xring_gpio_connect(XRingState *s, unsigned pin, qemu_irq line);
void xring_panel_init(XRingState *s);
void xring_panel_reset(XRingState *s);
void xring_i2c_init(XRingState *s);
void xring_sensor_i2c_init(XRingState *s);
void xring_light_init(XRingState *s, I2CBus *bus);
void xring_light_status(XRingState *s, QDict *d);
void xring_haptic_init(XRingState *s, I2CBus *bus);
void xring_haptic_status(XRingState *s, QDict *d);
uint32_t xring_dpu_read(XRingState *s, uint32_t reg);
void xring_dpu_write(XRingState *s, uint32_t reg, uint32_t value);
uint32_t xring_dsi_read(XRingState *s, uint32_t reg);
void xring_dsi_write(XRingState *s, uint32_t reg, uint32_t value);
void xring_timer_init(XRingState *s);
void xring_timer_reset(XRingState *s);
void xring_peripherals_init(XRingState *s);
void xring_peripherals_reset(XRingState *s);
#endif
