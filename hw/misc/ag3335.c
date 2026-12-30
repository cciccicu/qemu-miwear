/*
 * AG3335M host link inferred from factory sensor processor drivers.
 * No RF, A-GNSS, receiver CPU or firmware programming.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "hw/misc/ag3335.h"

#define AG_START_MS    700

/* Bit order on the wire is reversed relative to the other SPI devices. */
#define AG_RELEASE     0x02
#define AG_ACQUIRE     0x04
#define AG_STATUS      0x06
#define AG_SET_READ    0x0a
#define AG_SET_WRITE   0x0c
#define AG_WRITE       0x0e
#define AG_READ        0x81

#define AG_OWNED       0x01
#define AG_READY       0x05
#define AG_ERROR       0x08
#define AG_DONE        0x21

#define AG_SPACE       0x0004
#define AG_AVAILABLE   0x0008
#define AG_TX          0x1000
#define AG_RX          0x2000

struct Ag3335 {
    Ag3335Bus bus;
    void *opaque;
    QEMUTimer clock;
    bool enable, reset_n, starting;
    char version[64];
    uint8_t status, command;
    uint32_t addr, len, pending, count;
    uint8_t tx[1024];
    uint8_t rx[4096];

    bool fix;
    int32_t lat, lon, alt_dm, speed_cms, course;
    uint64_t starts, queries, periods, rx_bytes, errors, unsupported;
};

/*
 * Use the identification string in the receiver executable. This does
 * not read or replace the SP's independent expected value in gps.conf.
 */
bool ag3335_identify(Ag3335 *g, const char *rom, size_t size)
{
    static const char prefix[] = "AG3335M_V";
    size_t n;

    for (size_t i = 0; i + sizeof(prefix) < size; i++) {
        const char *id = rom + i;

        if (memcmp(id, prefix, sizeof(prefix) - 1)) {
            continue;
        }
        n = strnlen(id, MIN(size - i, sizeof(g->version)));
        if (n >= sizeof(g->version) || i + n >= size ||
            n < sizeof(prefix) + 4 || id[n - 4] != ',' ||
            (id[n - 3] != 'D' && id[n - 3] != 'S') ||
            id[n - 2] != ',' || id[n - 1] != 'N') {
            continue;
        }
        for (size_t j = sizeof(prefix) - 1; j < n - 4; j++) {
            if (!g_ascii_isalnum(id[j]) && id[j] != '.' && id[j] != '_') {
                return false;
            }
        }
        if (g->version[0]) {
            return false;
        }
        memcpy(g->version, id, n + 1);
    }
    return g->version[0] != 0;
}

static bool G_GNUC_PRINTF(3, 4)
ag_append(Ag3335 *g, bool end_record, const char *fmt, ...)
{
    char body[96];
    va_list ap;
    uint8_t sum = 0;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    if (n < 0 || n >= sizeof(body) || g->pending + n + 6 >= sizeof(g->rx)) {
        g->errors++;
        return false;
    }
    for (int j = 0; j < n; j++) {
        sum ^= body[j];
    }
    g->pending += snprintf((char *)g->rx + g->pending,
                           sizeof(g->rx) - g->pending, "$%s*%02X%s",
                           body, sum, end_record ? "\r\n" : "\n");
    return true;
}

#define ag_sentence(g, ...) ag_append(g, true, __VA_ARGS__)

/* One microdegree equals six hundred-thousandths of a minute. */
static void ag_coord(char *dst, size_t size, int32_t value, bool lat)
{
    uint32_t v = abs(value);
    uint32_t min = v % 1000000 * 6;
    char dir = lat ? (value < 0 ? 'S' : 'N') : (value < 0 ? 'W' : 'E');

    snprintf(dst, size, "%0*u%02u.%05u,%c", lat ? 2 : 3, v / 1000000,
             min / 100000, min % 100000, dir);
}

/*
 * S3 SENS 0x6437c0 checks the payload length plus nine and the XOR of
 * type, length and payload. Its SPI driver uses 04 24 and aa 44 framing.
 */
static void ag_binary(Ag3335 *g, uint16_t type, const uint8_t *data, size_t n)
{
    uint8_t *p = g->rx + g->pending;
    uint8_t sum = 0;

    if (n + 9 > sizeof(g->rx) - g->pending) {
        g->errors++;
        return;
    }
    p[0] = 4;
    p[1] = 0x24;
    stw_le_p(p + 2, type);
    stw_le_p(p + 4, n);
    memcpy(p + 6, data, n);
    for (size_t i = 2; i < 6 + n; i++) {
        sum ^= p[i];
    }
    p[6 + n] = sum;
    p[7 + n] = 0xaa;
    p[8 + n] = 0x44;
    g->pending += n + 9;
}

/*
 * At 0x6371c0 the N62 parser waits for GGA/RMC AND the four navigation
 * records (0x63031c, 0x643ac0). The time tag advances in device time.
 * Supply fixed uncertainties in centimetres and DOPs in hundredths for
 * the same synthetic sky as GSA/GST. Leave unmodelled fields zero,
 * including raw receiver and filter data. No extra records without a fix.
 */
static void ag_extended(Ag3335 *g)
{
    uint8_t acc[8] = { 0 };
    uint8_t pos[48] = { 0 };
    uint8_t vel[36] = { 0 };
    uint8_t tag[4] = { 0 };

    stl_le_p(acc, 240);
    stl_le_p(acc + 4, 350);
    stw_le_p(pos + 24, 130);
    stw_le_p(pos + 26, 90);
    stw_le_p(pos + 28, 100);
    stl_le_p(tag, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL));
    ag_binary(g, 0x7d4, acc, sizeof(acc));
    ag_binary(g, 0x7d7, pos, sizeof(pos));
    ag_binary(g, 0x7d8, vel, sizeof(vel));
    ag_binary(g, 0x1f40, tag, sizeof(tag));
}

/* Feed a synthetic sky at 1 Hz. The SP selects and parses the sentences. */
static void ag_sample(Ag3335 *g)
{
    char utc[16], date[16], lat[24], lon[24];
    time_t now = g->bus.utc(g->opaque);
    struct tm tm;
    unsigned alt = abs(g->alt_dm);
    unsigned knots = (g->speed_cms * 36000u + 926) / 1852;

    if (!gmtime_r(&now, &tm)) {
        g->errors++;
        return;
    }
    snprintf(utc, sizeof(utc), "%02u%02u%02u", tm.tm_hour, tm.tm_min,
             tm.tm_sec);
    snprintf(date, sizeof(date), "%02u%02u%02u", tm.tm_mday, tm.tm_mon + 1,
             (tm.tm_year + 1900) % 100);
    if (!g->fix) {
        ag_sentence(g, "GNGGA,%s.000,,,,,0,00,99.9,,,,,,", utc);
        ag_sentence(g, "GNRMC,%s.000,V,,,,,,,%s,,,N", utc, date);
        return;
    }
    ag_coord(lat, sizeof(lat), g->lat, true);
    ag_coord(lon, sizeof(lon), g->lon, false);
    ag_sentence(g, "GNGGA,%s.000,%s,%s,1,08,0.9,%s%u.%u,M,0.0,M,,",
                utc, lat, lon, g->alt_dm < 0 ? "-" : "", alt / 10, alt % 10);
    ag_sentence(g, "GNGSA,A,3,02,05,06,08,10,15,17,19,,,,,1.3,0.9,1.0,1");
    ag_sentence(g, "GPGSV,2,1,08,02,67,120,42,05,42,318,47,"
                "06,61,032,46,08,18,155,31,1");
    /*
     * The T1 SPI bridge forwards CRLF records for GGA, GSV and RMC.
     * Keep the accuracy sentence in the final satellite record, before
     * RMC publishes this fix. Each sentence has its own checksum and
     * the upper-half NMEA parser accepts LF between sentences.
     */
    ag_append(g, g->bus.stream != AG_GROUP_GST,
              "GPGSV,2,2,08,10,23,021,41,15,38,140,40,"
              "17,12,281,32,19,43,181,46,1");
    ag_sentence(g, "GNGST,%s.000,2.3,2.0,1.5,45.0,1.8,1.6,3.5", utc);
    ag_sentence(g, "GNRMC,%s.000,A,%s,%s,%u.%03u,%d.%d,%s,,,A",
                utc, lat, lon, knots / 1000, knots % 1000,
                g->course / 10, g->course % 10, date);
    if (g->bus.stream == AG_EXTENDED) {
        ag_extended(g);
    }
    g->periods++;
}

static void ag_tick(void *opaque)
{
    Ag3335 *g = opaque;

    if (g->starting) {
        g->starting = false;
        g->starts++;
        /* Some builds announce the completed power-on (PAIR002) rather
         * than sending PAIR011. Both follow the physical reset delay. */
        ag_sentence(g, g->bus.power_status ? "PAIR001,2,0" : "PAIR011,1");
    } else if (!g->pending) {
        ag_sample(g);
    }
    g->bus.ready(g->opaque);
    timer_mod(&g->clock, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

static void ag_off(Ag3335 *g)
{
    timer_del(&g->clock);
    g->starting = false;
    g->pending = g->command = g->status = g->len = 0;
}

static void ag_power(Ag3335 *g, bool enable, bool reset_n)
{
    bool on = g->enable && g->reset_n;

    g->enable = enable;
    g->reset_n = reset_n;
    if (!g->enable || !g->reset_n) {
        ag_off(g);
    } else if (!on) {
        g->starting = true;
        timer_mod(&g->clock, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  AG_START_MS);
    }
}

void ag3335_enable(Ag3335 *g, bool enable)
{
    ag_power(g, enable, g->reset_n);
}

void ag3335_reset_n(Ag3335 *g, bool level)
{
    ag_power(g, g->enable, level);
}

static void ag_error(Ag3335 *g)
{
    g->errors++;
    g->status = AG_ERROR;
    g->len = 0;
}

/* Two LE32 fields, target FIFO or register, then length minus one. */
static void ag_configure(Ag3335 *g)
{
    uint32_t addr = ldl_le_p(g->tx);
    uint32_t length = ldl_le_p(g->tx + 4) + 1;

    if (!(g->status & AG_OWNED) || !length) {
        ag_error(g);
        return;
    }
    if (g->command == AG_SET_WRITE) {
        if (addr != AG_TX || length > sizeof(g->tx)) {
            ag_error(g);
            return;
        }
    } else if (addr == AG_RX && length <= g->pending) {
        /* The host can split a drain over multiple transfers. */
    } else if ((addr == AG_SPACE || addr == AG_AVAILABLE) && length == 4) {
        g->count = addr == AG_SPACE ? sizeof(g->tx) : g->pending;
    } else {
        ag_error(g);
        return;
    }
    g->addr = addr;
    g->len = length;
    g->status = AG_READY;
}

static void ag_submit(Ag3335 *g)
{
    static const char query20[] = "$PAIR020*38\r\n";
    static const char query21[] = "$PAIR021*39\r\n";
    bool pair20 = g->len == sizeof(query20) - 1 &&
                  !memcmp(g->tx, query20, g->len);
    bool pair21 = g->len == sizeof(query21) - 1 &&
                  !memcmp(g->tx, query21, g->len);

    if (g->version[0] && (pair20 || pair21)) {
        if (ag_sentence(g, "PAIR%03d,%s", pair20 ? 20 : 21, g->version)) {
            g->queries++;
        }
    } else {
        /*
         * The link accepted bytes. Do not report a receiver-level
         * acknowledgement for unimplemented PAIR commands or downloads.
         */
        g->unsupported++;
    }
}

bool ag3335_pending(Ag3335 *g)
{
    return g->pending != 0;
}

size_t ag3335_read(Ag3335 *g, uint8_t *dst, size_t len)
{
    size_t n = MIN(g->pending, len);

    memcpy(dst, g->rx, n);
    g->pending -= n;
    g->rx_bytes += n;
    memmove(g->rx, g->rx + n, g->pending);
    return n;
}

void ag3335_write(Ag3335 *g, const uint8_t *src, size_t len)
{
    if (!g->enable || !g->reset_n || g->starting) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        if (g->len < sizeof(g->tx)) {
            g->tx[g->len++] = src[i];
        }
        if (src[i] == '\n') {
            ag_submit(g);
            g->len = 0;
        }
    }
}

/* SSI callbacks deliver a new command at frame zero of each CS interval. */
uint8_t ag3335_spi(Ag3335 *g, uint8_t in, uint32_t i)
{
    uint8_t v = revbit8(in);
    uint8_t out = 0;

    if (!g->enable || !g->reset_n || g->starting) {
        return 0;
    }
    if (i == 0) {
        g->command = v;
        if (v == AG_ACQUIRE || v == AG_RELEASE) {
            g->status = v == AG_ACQUIRE ? AG_OWNED : 0;
            g->len = 0;
        } else if (v == AG_READ || v == AG_WRITE) {
            if (g->status != AG_READY ||
                (v == AG_WRITE) != (g->addr == AG_TX)) {
                ag_error(g);
            }
        } else if (v != AG_SET_READ && v != AG_SET_WRITE && v != AG_STATUS) {
            ag_error(g);
        }
        return 0;
    }
    switch (g->command) {
    case AG_STATUS:
        if (i == 1) {
            out = g->status;
        }
        break;
    case AG_SET_READ:
    case AG_SET_WRITE:
        if (i <= 8) {
            g->tx[i - 1] = v;
            if (i == 8) {
                ag_configure(g);
            }
        }
        break;
    case AG_READ:
        if (i <= g->len) {
            out = g->addr == AG_RX ? g->rx[i - 1] : g->count >> (8 * (i - 1));
            if (i == g->len) {
                if (g->addr == AG_RX) {
                    g->rx_bytes += i;
                    g->pending -= i;
                    memmove(g->rx, g->rx + i, g->pending);
                }
                g->status = AG_DONE;
                g->len = 0;
            }
        }
        break;
    case AG_WRITE:
        if (i <= g->len) {
            g->tx[i - 1] = v;
            if (i == g->len) {
                ag_submit(g);
                g->status = AG_DONE;
                g->len = 0;
            }
        }
        break;
    }
    return revbit8(out);
}

/* An empty list means loss of signal. No samples come from the host OS. */
static void ag_set(Object *obj, Visitor *v, const char *name,
                   void *opaque, Error **errp)
{
    Ag3335 *g = opaque;
    g_autoptr(int32List) list = NULL;
    int32List *p;
    int32_t sample[5];

    if (!visit_type_int32List(v, name, &list, errp)) {
        return;
    }
    if (!list) {
        g->fix = false;
        return;
    }
    p = list;
    for (unsigned i = 0; i < ARRAY_SIZE(sample); i++) {
        if (!p) {
            error_setg(errp, "expected five GNSS values or []");
            return;
        }
        sample[i] = p->value;
        p = p->next;
    }
    if (p || sample[0] < -90000000 || sample[0] > 90000000 ||
        sample[1] < -180000000 || sample[1] > 180000000 ||
        sample[2] < -10000 || sample[2] > 100000 ||
        sample[3] < 0 || sample[3] > 10000 ||
        sample[4] < 0 || sample[4] >= 3600) {
        error_setg(errp, "invalid GNSS sample (microdegrees, microdegrees, "
                   "decimeters, cm/s, tenths of a degree)");
        return;
    }
    g->lat = sample[0];
    g->lon = sample[1];
    g->alt_dm = sample[2];
    g->speed_cms = sample[3];
    g->course = sample[4];
    g->fix = true;
}

Ag3335 *ag3335_new(Object *machine, const Ag3335Bus *bus, void *opaque)
{
    Ag3335 *g = g_new0(Ag3335, 1);

    g->bus = *bus;
    g->opaque = opaque;
    timer_init_ms(&g->clock, QEMU_CLOCK_VIRTUAL, ag_tick, g);
    object_property_add(machine, "gnss-fix", "int32List", NULL, ag_set, NULL, g);
    return g;
}

void ag3335_reset(Ag3335 *g)
{
    ag_off(g);
    g->enable = g->reset_n = false;
    g->starts = g->queries = g->periods = g->rx_bytes = 0;
    g->errors = g->unsupported = 0;
}

void ag3335_free(Ag3335 *g)
{
    timer_deinit(&g->clock);
    g_free(g);
}

void ag3335_status(Ag3335 *g, QDict *d)
{
    qdict_put_bool(d, "gnss_powered", g && g->enable && g->reset_n);
    qdict_put_bool(d, "gnss_signal", g && g->fix);
    qdict_put_int(d, "gnss_starts", g ? g->starts : 0);
    qdict_put_int(d, "gnss_queries", g ? g->queries : 0);
    qdict_put_int(d, "gnss_samples", g ? g->periods : 0);
    qdict_put_int(d, "gnss_rx_bytes", g ? g->rx_bytes : 0);
    qdict_put_int(d, "gnss_errors", g ? g->errors : 0);
    qdict_put_int(d, "gnss_unsupported", g ? g->unsupported : 0);
}
