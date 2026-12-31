/*
 * Headless PCM at the digital FIFO boundary. No host device or files.
 * All calls, including QOM, are serialized by the BQL.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/misc/wear_pcm.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "qemu/units.h"
#include "qobject/qdict.h"

#define PCM_CAPACITY (256 * KiB)

typedef struct PcmStream {
    WearPcmFormat format;
    bool active;
    uint64_t starts;
    uint64_t stops;
    uint64_t samples;
    uint64_t frames;
    uint64_t stream_frames;
    uint8_t frame[WEAR_PCM_CHANNELS * 4];
    unsigned pos;
} PcmStream;

struct WearPcm {
    PcmStream rx, tx;
    Fifo8 input, output;
    WearPcmFormat queued, captured;
    bool injected;          /* current RX frame came from input */
    bool capture;           /* opt in explicitly, never auto-start */
    bool save_frame;        /* capture was on at channel zero */
    uint64_t submitted;
    uint64_t consumed;
    uint64_t discarded;
    uint64_t epoch;
    uint64_t next;
};

static unsigned frame_bytes(WearPcmFormat f)
{
    return f.channels * wear_pcm_width(f);
}

static unsigned buffered(Fifo8 *fifo, WearPcmFormat f)
{
    return f.channels ? fifo8_num_used(fifo) / frame_bytes(f) : 0;
}

WearPcm *wear_pcm_new(void)
{
    WearPcm *p = g_new0(WearPcm, 1);

    fifo8_create(&p->input, PCM_CAPACITY);
    fifo8_create(&p->output, PCM_CAPACITY);
    return p;
}

void wear_pcm_free(WearPcm *p)
{
    fifo8_destroy(&p->input);
    fifo8_destroy(&p->output);
    g_free(p);
}

void wear_pcm_reset(WearPcm *p)
{
    fifo8_reset(&p->input);
    fifo8_reset(&p->output);
    *p = (WearPcm) { .input = p->input, .output = p->output };
}

void wear_pcm_flush(WearPcm *p, bool playback)
{
    if (playback) {
        p->tx.pos = 0;
        p->save_frame = false;
    } else {
        if (p->rx.pos && p->injected) {
            p->discarded++;
        }
        p->rx.pos = 0;
        p->injected = false;
    }
}

static void new_window(WearPcm *p, WearPcmFormat fmt)
{
    p->epoch++;
    p->next = 0;
    p->captured = fmt;
    p->save_frame = false;
    fifo8_reset(&p->output);
}

void wear_pcm_configure(WearPcm *p, bool playback, WearPcmFormat fmt)
{
    PcmStream *s = playback ? &p->tx : &p->rx;

    if (s->active && wear_pcm_same(s->format, fmt)) {
        return;
    }
    if (s->active) {
        wear_pcm_flush(p, playback);
        s->active = false;
        s->stops++;
    }
    if (!fmt.channels) {
        return;
    }
    assert(fmt.channels <= WEAR_PCM_CHANNELS);
    s->format = fmt;
    s->active = true;
    s->starts++;
    s->stream_frames = 0;
}

/*
 * Never reinterpret a queue if the guest starts with a different format.
 * Supply silence until the formats match or the caller clears the queue.
 */
uint32_t wear_pcm_read(WearPcm *p)
{
    PcmStream *s = &p->rx;
    unsigned width = wear_pcm_width(s->format);
    unsigned size = frame_bytes(s->format);
    uint32_t value;

    if (!s->active) {
        return 0;
    }
    if (!s->pos) {
        p->injected = !fifo8_is_empty(&p->input) &&
                      wear_pcm_same(s->format, p->queued);
        if (p->injected) {
            fifo8_pop_buf(&p->input, s->frame, size);
        } else {
            memset(s->frame, 0, size);
        }
    }
    value = width == 2 ? lduw_le_p(s->frame + s->pos) :
                         ldl_le_p(s->frame + s->pos);
    s->samples++;
    s->pos += width;
    if (s->pos == size) {
        s->pos = 0;
        s->frames++;
        s->stream_frames++;
        p->consumed += p->injected;
        p->injected = false;
    }
    return value;
}

void wear_pcm_write(WearPcm *p, uint32_t value)
{
    PcmStream *s = &p->tx;
    unsigned width = wear_pcm_width(s->format);
    unsigned size = frame_bytes(s->format);

    if (!s->active) {
        return;
    }
    if (!s->pos) {
        p->save_frame = p->capture;
    }
    if (width == 2) {
        stw_le_p(s->frame + s->pos, value);
    } else {
        stl_le_p(s->frame + s->pos, value);
    }
    s->samples++;
    s->pos += width;
    if (s->pos != size) {
        return;
    }
    s->pos = 0;
    s->frames++;
    s->stream_frames++;
    if (p->save_frame && p->capture) {
        if (!wear_pcm_same(s->format, p->captured)) {
            if (p->next) {
                new_window(p, s->format);
            } else {
                p->captured = s->format;
            }
        }
        if (fifo8_num_free(&p->output) < size) {
            fifo8_drop(&p->output, size);
        }
        fifo8_push_all(&p->output, s->frame, size);
        p->next++;
    }
}

static void describe_format(QDict *d, WearPcmFormat f)
{
    if (f.channels) {
        qdict_put_int(d, "rate", f.rate);
        qdict_put_int(d, "channels", f.channels);
        qdict_put_int(d, "bits", f.bits);
        qdict_put_int(d, "frame_bytes", frame_bytes(f));
    }
}

static QDict *describe_stream(PcmStream *s)
{
    QDict *d = qdict_new();

    describe_format(d, s->format);
    qdict_put_bool(d, "active", s->active);
    qdict_put_int(d, "starts", s->starts);
    qdict_put_int(d, "stops", s->stops);
    qdict_put_int(d, "samples", s->samples);
    qdict_put_int(d, "frames", s->frames);
    qdict_put_int(d, "stream_frames", s->stream_frames);
    return d;
}

static void describe_window(WearPcm *p, QDict *d)
{
    qdict_put_bool(d, "capture", p->capture);
    qdict_put_int(d, "epoch", p->epoch);
    qdict_put_int(d, "first", p->next - buffered(&p->output, p->captured));
    qdict_put_int(d, "next", p->next);
}

static void pcm_status(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    WearPcm *p = opaque;
    QDict *d = qdict_new();
    QDict *rx = describe_stream(&p->rx);
    QDict *tx = describe_stream(&p->tx);
    QDict *queue = qdict_new();
    QObject *result = QOBJECT(d);

    if (!fifo8_is_empty(&p->input)) {
        describe_format(queue, p->queued);
    }
    qdict_put_int(queue, "frames", buffered(&p->input, p->queued));
    qdict_put_int(queue, "free_bytes", fifo8_num_free(&p->input));
    qdict_put_bool(queue, "mismatch", p->rx.active &&
                   !fifo8_is_empty(&p->input) &&
                   !wear_pcm_same(p->queued, p->rx.format));
    qdict_put_int(rx, "submitted", p->submitted);
    qdict_put_int(rx, "consumed", p->consumed);
    qdict_put_int(rx, "discarded", p->discarded);
    qdict_put_int(rx, "silence", p->rx.frames - p->consumed);
    qdict_put_bool(rx, "in_flight", p->injected);
    qdict_put(rx, "queue", queue);
    describe_window(p, tx);
    qdict_put(d, "microphone", rx);
    qdict_put(d, "playback", tx);
    visit_type_any(v, name, &result, errp);
    qobject_unref(result);
}

static void pcm_output(Object *obj, Visitor *v, const char *name,
                       void *opaque, Error **errp)
{
    WearPcm *p = opaque;
    QDict *d = qdict_new();
    QObject *result = QOBJECT(d);
    unsigned len = fifo8_num_used(&p->output);
    g_autofree uint8_t *data = g_malloc(MAX(len, 1));
    g_autofree char *text = NULL;

    if (len) {
        fifo8_peek_buf(&p->output, data, len);
    }
    text = g_base64_encode(data, len);
    describe_window(p, d);
    describe_format(d, p->captured);
    qdict_put_str(d, "pcm", text);
    visit_type_any(v, name, &result, errp);
    qobject_unref(result);
}

/* GLib skips non-alphabet bytes and accepts nonzero padding bits. Check
 * the input in place instead of encoding another copy of the PCM buffer. */
static bool pcm_base64_valid(const char *text, size_t len)
{
    static const char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t digits = strspn(text, alphabet);
    size_t pad = len - digits;
    unsigned last;

    if (!digits || len % 4 || pad > 2 || strspn(text + digits, "=") != pad) {
        return false;
    }
    /* Each '=' leaves two unused low bits in the final six-bit digit. */
    last = strchr(alphabet, text[digits - 1]) - alphabet;
    return !(last & ((1u << (2 * pad)) - 1));
}

static void enqueue(WearPcm *p, QDict *d, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    int64_t rate, channels, bits;
    WearPcmFormat fmt;
    const char *text;
    size_t encoded, length;

    if (d && qdict_size(d) == 1 && qdict_get_try_bool(d, "clear", false)) {
        /* Finish any frame already partly transferred to the guest. */
        p->discarded += buffered(&p->input, p->queued);
        fifo8_reset(&p->input);
        return;
    }
    text = d ? qdict_get_try_str(d, "pcm") : NULL;
    if (!text || qdict_size(d) != 4) {
        error_setg(errp, "Expected rate, channels, bits and base64 pcm");
        return;
    }
    rate = qdict_get_try_int(d, "rate", -1);
    channels = qdict_get_try_int(d, "channels", -1);
    bits = qdict_get_try_int(d, "bits", -1);
    if (rate < 8000 || rate > 384000 ||
        channels < 1 || channels > WEAR_PCM_CHANNELS ||
        (bits != 16 && bits != 24 && bits != 32)) {
        error_setg(errp, "Invalid microphone PCM format");
        return;
    }
    fmt = (WearPcmFormat) { rate, channels, bits };
    if ((p->rx.active && !wear_pcm_same(fmt, p->rx.format)) ||
        (!fifo8_is_empty(&p->input) && !wear_pcm_same(fmt, p->queued))) {
        error_setg(errp, "PCM format differs from the active or queued input");
        return;
    }
    encoded = strlen(text);
    if (!encoded || encoded > 4 * DIV_ROUND_UP(PCM_CAPACITY, 3)) {
        error_setg(errp, "Microphone PCM input is empty or too large");
        return;
    }
    if (!pcm_base64_valid(text, encoded)) {
        error_setg(errp, "Invalid base64 microphone PCM");
        return;
    }
    data = g_base64_decode(text, &length);
    if (length % frame_bytes(fmt)) {
        error_setg(errp, "Expected complete PCM frames");
        return;
    }
    if (length > fifo8_num_free(&p->input)) {
        error_setg(errp, "Microphone queue has only %u bytes available",
                   fifo8_num_free(&p->input));
        return;
    }
    fifo8_push_all(&p->input, data, length);
    p->queued = fmt;
    p->submitted += length / frame_bytes(fmt);
}

static void pcm_input(Object *obj, Visitor *v, const char *name,
                      void *opaque, Error **errp)
{
    QObject *value = NULL;

    if (visit_type_any(v, name, &value, errp)) {
        enqueue(opaque, qobject_to(QDict, value), errp);
        qobject_unref(value);
    }
}

static void pcm_capture_get(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    WearPcm *p = opaque;

    visit_type_bool(v, name, &p->capture, errp);
}

static void pcm_capture_set(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    WearPcm *p = opaque;
    bool enable;

    if (!visit_type_bool(v, name, &enable, errp)) {
        return;
    }
    /* Each enable starts a distinct recording, even without an intervening
     * disable. Disabling leaves the last recording available for export. */
    if (enable) {
        new_window(p, p->tx.active ? p->tx.format : (WearPcmFormat) { 0 });
    }
    p->capture = enable;
}

void wear_pcm_attach(WearPcm *p, Object *machine)
{
    object_property_add(machine, "pcm-status", "any",
                        pcm_status, NULL, NULL, p);
    object_property_add(machine, "pcm-input", "any",
                        NULL, pcm_input, NULL, p);
    object_property_add(machine, "pcm-capture", "bool",
                        pcm_capture_get, pcm_capture_set, NULL, p);
    object_property_add(machine, "pcm-output", "any",
                        pcm_output, NULL, NULL, p);
}

static void speaker_status(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    WearPcm *p = opaque;
    QDict *tx = describe_stream(&p->tx);
    QObject *result = QOBJECT(tx);

    describe_window(p, tx);
    visit_type_any(v, name, &result, errp);
    qobject_unref(result);
}

/*
 * The external amplifier can run concurrently with the internal DAC.
 * Separate opt-in capture and window counters preserve both signals.
 */
void wear_pcm_attach_speaker(WearPcm *p, Object *machine)
{
    object_property_add(machine, "speaker-status", "any",
                        speaker_status, NULL, NULL, p);
    object_property_add(machine, "speaker-capture", "bool",
                        pcm_capture_get, pcm_capture_set, NULL, p);
    object_property_add(machine, "speaker-output", "any",
                        pcm_output, NULL, NULL, p);
}
