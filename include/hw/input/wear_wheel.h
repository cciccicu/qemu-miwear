/*
 * One absolute pointer handler receives both touch and wheel buttons.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_INPUT_WEAR_WHEEL_H
#define HW_INPUT_WEAR_WHEEL_H

#include "hw/core/irq.h"
#include "ui/input.h"

static inline void wear_wheel_button(qemu_irq wheel[2], const InputBtnEvent *b)
{
    if (b->down && b->button == INPUT_BUTTON_WHEEL_UP) {
        qemu_irq_pulse(wheel[0]);
    } else if (b->down && b->button == INPUT_BUTTON_WHEEL_DOWN) {
        qemu_irq_pulse(wheel[1]);
    }
}

#endif
