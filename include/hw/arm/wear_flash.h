/*
 * Read-only companion flash for wearable peripherals.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_WEAR_FLASH_H
#define HW_ARM_WEAR_FLASH_H

void *wear_flash(const char *name, size_t *length);

#endif
