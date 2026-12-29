/*
 * XRING AG3335M, SPI3 on the sensor processor.
 * Host interface and pin timings inferred from both factory SP drivers.
 * No RF, A-GNSS, receiver CPU or firmware programming.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/host-utils.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-visit.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "t1.h"

#define AG_RESET       14
#define AG_IRQ         18
#define AG_ENABLE      21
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

typedef struct XRingGNSS {
    XRingState *soc;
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
} XRingGNSS;

/*
 * Use the identification string in the receiver executable. This does
 * not read or replace the SP's independent expected value in gps.conf.
 */
static bool ag_version(XRingGNSS *g)
{
    static const char prefix[] = "AG3335M_V";
    size_t n, size;
    g_autofree char *rom = xring_flash("xring-gnss", &size);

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
ag_append(XRingGNSS *g, bool end_record, const char *fmt, ...)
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

/* Feed a synthetic sky at 1 Hz. The SP selects and parses the sentences. */
static void ag_sample(XRingGNSS *g)
{
    char utc[16], date[16], lat[24], lon[24];
    time_t now = g->soc->rtc_epoch +
                 qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 1000;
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
    ag_append(g, false, "GPGSV,2,2,08,10,23,021,41,15,38,140,40,"
              "17,12,281,32,19,43,181,46,1");
    ag_sentence(g, "GNGST,%s.000,2.3,2.0,1.5,45.0,1.8,1.6,3.5", utc);
    ag_sentence(g, "GNRMC,%s.000,A,%s,%s,%u.%03u,%d.%d,%s,,,A",
                utc, lat, lon, knots / 1000, knots % 1000,
                g->course / 10, g->course % 10, date);
    g->periods++;
}

static void ag_tick(void *opaque)
{
    XRingGNSS *g = opaque;

    if (g->starting) {
        g->starting = false;
        g->starts++;
        ag_sentence(g, "PAIR011,1");
    } else if (!g->pending) {
        ag_sample(g);
    }
    xring_gpio_input(g->soc, AG_IRQ, 1);
    xring_gpio_input(g->soc, AG_IRQ, 0);
    timer_mod(&g->clock, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

static void ag_off(XRingGNSS *g)
{
    timer_del(&g->clock);
    g->starting = false;
    g->pending = g->command = g->status = g->len = 0;
    xring_gpio_input(g->soc, AG_IRQ, 0);
}

static void ag_pin(void *opaque, int pin, int level)
{
    XRingGNSS *g = opaque;
    bool on = g->enable && g->reset_n;

    if (pin == AG_ENABLE) {
        g->enable = level;
    } else {
        g->reset_n = level;
    }
    if (!g->enable || !g->reset_n) {
        ag_off(g);
    } else if (!on) {
        g->starting = true;
        timer_mod(&g->clock, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  AG_START_MS);
    }
}

static void ag_error(XRingGNSS *g)
{
    g->errors++;
    g->status = AG_ERROR;
    g->len = 0;
}

/* Two LE32 fields, target FIFO or register, then length minus one. */
static void ag_configure(XRingGNSS *g)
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

static void ag_submit(XRingGNSS *g)
{
    static const char query[] = "$PAIR021*39\r\n";

    if (g->len == sizeof(query) - 1 && !memcmp(g->tx, query, g->len)) {
        if (ag_sentence(g, "PAIR021,%s", g->version)) {
            g->queries++;
        }
    } else {
        /*
         * The SPI FIFO accepted bytes. Do not report a receiver-level
         * acknowledgement for unimplemented PAIR commands or downloads.
         */
        g->unsupported++;
    }
}

/* SSI callbacks deliver a new command at frame zero of each CS interval. */
static uint8_t ag_transfer(XRingSSI *bus, uint8_t in, uint32_t i)
{
    XRingGNSS *g = bus->soc->sensor.gnss;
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
    XRingGNSS *g = XRING_MACHINE(obj)->sensor.gnss;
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

void xring_gnss_init(XRingState *s)
{
    XRingGNSS *g = g_new0(XRingGNSS, 1);

    if (!ag_version(g)) {
        error_report("xring: need a read-only xring-gnss receiver image "
                     "with one AG3335M version");
        exit(1);
    }
    g->soc = s;
    s->sensor.gnss = g;
    s->sensor.ssi[2].transfer = ag_transfer;
    timer_init_ms(&g->clock, QEMU_CLOCK_VIRTUAL, ag_tick, g);
    xring_gpio_connect(s, AG_RESET, qemu_allocate_irq(ag_pin, g, AG_RESET));
    xring_gpio_connect(s, AG_ENABLE, qemu_allocate_irq(ag_pin, g, AG_ENABLE));
    object_property_add(OBJECT(s), "gnss-fix", "int32List", NULL, ag_set,
                        NULL, NULL);
}

void xring_gnss_reset(XRingState *s)
{
    XRingGNSS *g = s->sensor.gnss;

    ag_off(g);
    g->enable = g->reset_n = false;
    g->starts = g->queries = g->periods = g->rx_bytes = 0;
    g->errors = g->unsupported = 0;
}

void xring_gnss_cleanup(XRingState *s)
{
    qemu_free_irq(s->gpio[0].output[AG_RESET]);
    qemu_free_irq(s->gpio[0].output[AG_ENABLE]);
    timer_deinit(&s->sensor.gnss->clock);
    g_clear_pointer(&s->sensor.gnss, g_free);
}

void xring_gnss_status(XRingState *s, QDict *d)
{
    XRingGNSS *g = s->sensor.gnss;

    qdict_put_bool(d, "gnss_powered", g && g->enable && g->reset_n);
    qdict_put_bool(d, "gnss_signal", g && g->fix);
    qdict_put_int(d, "gnss_starts", g ? g->starts : 0);
    qdict_put_int(d, "gnss_queries", g ? g->queries : 0);
    qdict_put_int(d, "gnss_samples", g ? g->periods : 0);
    qdict_put_int(d, "gnss_rx_bytes", g ? g->rx_bytes : 0);
    qdict_put_int(d, "gnss_errors", g ? g->errors : 0);
    qdict_put_int(d, "gnss_unsupported", g ? g->unsupported : 0);
}
