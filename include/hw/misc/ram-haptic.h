/*
 * Waveform RAM and playback accounting for I2C haptic controllers.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RAM_HAPTIC_H
#define HW_MISC_RAM_HAPTIC_H

#include "hw/i2c/i2c.h"
#include "qemu/timer.h"

#define TYPE_AW86225 "aw86225"
#define TYPE_SIH6889 "sih6889"
#define TYPE_RAM_HAPTIC "ram-haptic"
OBJECT_DECLARE_TYPE(RamHapticState, RamHapticClass, RAM_HAPTIC)

struct RamHapticState {
    I2CSlave parent_obj;
    QEMUTimer timer;
    uint32_t supply_mv;
    bool pointer, active;
    uint8_t addr, reg[256], ram[8192];
    uint8_t wave, gain, rejected_wave;
    const char *last_error;
    int64_t error_us;
    uint64_t written, readback, effects, completed, errors, stopped;
    int64_t duration, start_us, elapsed_us;
};

struct RamHapticClass {
    I2CSlaveClass parent_class;
    uint16_t ram_mask; /* RAM size minus one, at most 0x1fff */
    uint8_t base, sequence, loop, gain;
    uint8_t ram_addr, ram_data, rtp;
    void (*defaults)(RamHapticState *s);
    void (*done)(RamHapticState *s);
    uint8_t (*read)(RamHapticState *s, uint8_t addr);
    void (*write)(RamHapticState *s, uint8_t addr, uint8_t value);
};

void ram_haptic_status(Object *obj, QDict *d);
void ram_haptic_reset(RamHapticState *s);
void ram_haptic_stop(RamHapticState *s);
void ram_haptic_reject(RamHapticState *s, const char *reason, uint8_t wave);
bool ram_haptic_play(RamHapticState *s, unsigned rate, unsigned loops,
                     unsigned wait_ns);

#endif
