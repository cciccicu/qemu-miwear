/*
 * BES best1700 BTH core boot ROM stand-in
 *
 * This code is licensed under the GPL version 2 or later.
 */

#ifndef HW_MISC_BEST1700_BTHROM_H
#define HW_MISC_BEST1700_BTHROM_H

#include "hw/core/sysbus.h"
#include "system/memory.h"

#define TYPE_BEST1700_BTHROM "best1700.bthrom"
OBJECT_DECLARE_SIMPLE_TYPE(Best1700BthRomState, BEST1700_BTHROM)

/*
 * The q63 TEE and hal_cmu_boot_setup_sp_ram use a startup stack at
 * 0x23020000..0x23040000. gen_bth_shr_ram_mask covers 13 128-KiB
 * blocks from 0x230c0000. Round up the window to 4 MiB to cover
 * 0x23260000. The hardware upper bound has not been verified.
 */
#define BEST1700_BTH_RAM_BASE    0x23000000
#define BEST1700_BTH_RAM_SIZE    0x00400000

/* Table identifiers, not silicon metal IDs. */
#define BEST1700_ROM_P62_4  4
#define BEST1700_ROM_P62_3  5
#define BEST1700_ROM_P62_3_EARLY  6

struct Best1700BthRomState {
    SysBusDevice parent_obj;
    MemoryRegion rom;           /* mmio 0: the ROM, at rom-base */
    MemoryRegion hc;            /* mmio 1: hypercall window, at hc-base */

    MemoryRegion *memory;       /* the BTH core's view, for arguments */
    AddressSpace as;
    uint32_t rom_base;
    uint32_t hc_base;
    uint32_t flash_size;
    uint32_t rom_rev;
    uint32_t unmapped_veneers;

    uint32_t args;              /* set by the dispatcher's STRD */
    GString *line;              /* trace output not yet ended by '\n' */
};

bool best1700_bthrom_has_entry(uint32_t rom_rev, uint32_t addr);

#endif
