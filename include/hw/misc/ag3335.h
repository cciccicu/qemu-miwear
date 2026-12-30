/*
 * Airoha AG3335 navigation receiver, shared by wearable boards.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_AG3335_H
#define HW_MISC_AG3335_H

#include "qom/object.h"

typedef struct Ag3335 Ag3335;

/* The receiver copies the link configuration. ready() signals FIFO data. */
typedef struct Ag3335Bus {
    time_t (*utc)(void *opaque);
    void (*ready)(void *opaque);
    bool power_status;
    enum { AG_NMEA, AG_GROUP_GST, AG_EXTENDED } stream;
} Ag3335Bus;

Ag3335 *ag3335_new(Object *machine, const Ag3335Bus *bus, void *opaque);
bool ag3335_identify(Ag3335 *g, const char *rom, size_t size);
void ag3335_enable(Ag3335 *g, bool enable);
void ag3335_reset_n(Ag3335 *g, bool level);
void ag3335_reset(Ag3335 *g);
void ag3335_free(Ag3335 *g);
void ag3335_status(Ag3335 *g, QDict *d);

/* Byte index restarts at zero on each chip select. Wire order is MSB first. */
uint8_t ag3335_spi(Ag3335 *g, uint8_t in, uint32_t index);

/* UART bytes are framed by CRLF, independently of DMA boundaries. */
bool ag3335_pending(Ag3335 *g);
size_t ag3335_read(Ag3335 *g, uint8_t *dst, size_t len);
void ag3335_write(Ag3335 *g, const uint8_t *src, size_t len);

#endif
