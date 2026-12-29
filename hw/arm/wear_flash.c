/*
 * Read-only companion flash for wearable peripherals.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "system/block-backend.h"
#include "hw/arm/wear_flash.h"

/* Read an external peripheral's private flash, never the live eMMC. */
void *wear_flash(const char *name, size_t *length)
{
    BlockBackend *blk = blk_by_name(name);
    int64_t size;
    void *rom;

    if (!blk || blk_is_writable(blk)) {
        error_report("need a read-only %s drive", name);
        exit(1);
    }
    size = blk_getlength(blk);
    if (size < 512 || size > 4 * MiB) {
        error_report("invalid %s flash size", name);
        exit(1);
    }
    rom = g_malloc(size);
    if (blk_pread(blk, 0, size, rom, 0) < 0) {
        error_report("could not read %s", name);
        exit(1);
    }
    *length = size;
    return rom;
}
