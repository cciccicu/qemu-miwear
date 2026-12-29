/*
 * QTests for the BEST15xx CODEC. No vendor firmware or host audio needed.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"
#include "libqtest.h"

#define CODEC 0x40300000
#define FIFO  (CODEC + 0x1c)
#define DMA   0x40120000
#define CH0   (DMA + 0x100)
#define CH1   (DMA + 0x120)
#define RAM   0x20010000

/* Only boot metadata is used by the machine. No instructions execute. */
static QTestState *init_codec(bool wide, char **nand)
{
    g_autofree char *dir = g_dir_make_tmp("best15xx-XXXXXX", NULL);
    g_autofree char *image = NULL;
    uint8_t header[4096] = { 0 };
    QTestState *qts;
    int fd = g_file_open_tmp("best15xx-nand-XXXXXX", nand, NULL);

    g_assert_cmpint(fd, >=, 0);
    /* Unused sparse backing. Never open the default emu/nand.img. */
    g_assert_cmpint(ftruncate(fd, (2048 + 64) * 64 * 4096), ==, 0);
    close(fd);
    g_assert_nonnull(dir);
    image = g_build_filename(dir, "test.bin", NULL);
    stl_le_p(header, 0xffffffff);
    stl_le_p(header + 4, 0x50000);
    stl_le_p(header + 12, 0x28100100);
    stl_le_p(header + 0x10, 0x47004814);
    stl_le_p(header + 0x64, 0x0c100015);
    stl_le_p(header + 0x68, 0x2015fe80);
    stl_le_p(header + 0x6c, 0x20000000);
    snprintf((char *)header + 0x100, 256,
             "CHIP=%s\nFLASH_BASE=0x2C000000\nFLASH_NC_BASE=0x28000000\n"
             "OTA_CODE_OFFSET=0x100000\nFLASH_SIZE=0x800000\n",
             wide ? "best1502x" : "best1503");
    stl_le_p(header + sizeof(header) - 4, 0x28100000);
    g_assert_true(g_file_set_contents(image, (char *)header, sizeof(header),
                                      NULL));
    qts = qtest_initf("-M miwear,profile=%s,nand-image='%s' -kernel '%s'",
                      wide ? "o65" : "n66", *nand, image);
    unlink(image);
    rmdir(dir);
    return qts;
}

static QDict *get_pcm(QTestState *s, const char *property)
{
    QDict *reply = qtest_qmp(s,
        "{'execute':'qom-get','arguments':{'path':'/machine','property':%s}}",
        property);
    QDict *d = qdict_get_qdict(reply, "return");

    qobject_ref(d);
    qobject_unref(reply);
    return d;
}

static void feed(QTestState *s, int channels, const char *pcm, bool success)
{
    QDict *reply = qtest_qmp(s, "{'execute':'qom-set', 'arguments':"
        "{'path':'/machine','property':'pcm-input','value':"
        "{'rate':16000,'bits':16,'channels':%d,'pcm':%s}}}", channels, pcm);

    g_assert_true(qdict_haskey(reply, success ? "return" : "error"));
    qobject_unref(reply);
}

static void test_pcm_dma(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_codec(false, &nand);
    QDict *status, *rx, *tx, *out;

    /* Short microphone input, followed by zero samples. */
    feed(s, 1, "AQD+/w==", true);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    qtest_writel(s, CODEC + 0x40, 1); /* PCM16 */
    qtest_writel(s, CODEC + 0x44, 4); /* mono PCM16 */
    qtest_writel(s, CODEC + 0xb0, 1 << 14); /* 48000 / 3 */
    qtest_writel(s, CODEC, 0x347); /* IF, ADC0, DAC, RX/TX DMA */
    qtest_writel(s, RAM, 0x76543210);
    qtest_writel(s, RAM + 4, 0xffffffff);
    qtest_writel(s, RAM + 8, 0xffffffff);
    qtest_writel(s, DMA + 0x30, 1);
    qtest_writel(s, CH0, FIFO);
    qtest_writel(s, CH0 + 4, RAM + 4);
    qtest_writel(s, CH0 + 12, 0x08249004);
    qtest_writel(s, CH0 + 16, 0x1001);
    qtest_writel(s, CH1, RAM);
    qtest_writel(s, CH1 + 4, FIFO);
    qtest_writel(s, CH1 + 12, 0x04249002);
    qtest_writel(s, CH1 + 16, 0x841);
    g_assert_cmphex(qtest_readl(s, RAM + 4), ==, 0xffffffff);
    qtest_clock_step(s, 5000000);
    g_assert_cmphex(qtest_readl(s, RAM + 4), ==, 0xfffe0001);
    g_assert_cmphex(qtest_readl(s, RAM + 8), ==, 0);
    qtest_clock_step(s, 10000000);
    qtest_writel(s, CODEC, 0);
    status = get_pcm(s, "pcm-status");
    rx = qdict_get_qdict(status, "microphone");
    tx = qdict_get_qdict(status, "playback");
    g_assert_cmpint(qdict_get_int(rx, "consumed"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "silence"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "starts"), ==, 1);
    g_assert_cmpint(qdict_get_int(rx, "stops"), ==, 1);
    g_assert_cmpint(qdict_get_int(tx, "frames"), ==, 2);
    g_assert_false(qdict_get_bool(tx, "active"));
    qobject_unref(status);
    out = get_pcm(s, "pcm-output");
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "EDJUdg==");
    g_assert_cmpint(qdict_get_int(out, "rate"), ==, 16000);
    qobject_unref(out);
    qtest_quit(s);
    unlink(nand);
}

static void test_pcm_queue(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_codec(true, &nand);
    QDict *status, *rx, *reply;
    g_autofree uint8_t *zeroes = g_malloc0(256 * 1024);
    g_autofree char *full = g_base64_encode(zeroes, 256 * 1024);

    feed(s, 0, "AQI=", false);
    feed(s, 1, "AQ==", false); /* partial frame */
    feed(s, 1, "AQJ=", false); /* nonzero padding bits */
    feed(s, 1, "====", false);
    feed(s, 1, "AA$", false);
    feed(s, 2, "AQD+/wIAAwA=", true);
    feed(s, 1, "AAA=", false);
    qtest_writel(s, CODEC + 0x40, 1);
    qtest_writel(s, CODEC, 7); /* mono */
    qtest_clock_step(s, 5000000);
    g_assert_cmphex(qtest_readw(s, FIFO), ==, 0);
    status = get_pcm(s, "pcm-status");
    rx = qdict_get_qdict(status, "microphone");
    g_assert_cmpint(qdict_get_int(rx, "submitted"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "consumed"), ==, 0);
    g_assert_true(qdict_get_bool(qdict_get_qdict(rx, "queue"), "mismatch"));
    qobject_unref(status);
    qtest_writel(s, CODEC, 15); /* stereo */
    qtest_clock_step(s, 5000000);
    g_assert_cmphex(qtest_readw(s, FIFO), ==, 1);
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
        "{'path':'/machine','property':'pcm-input','value':{'clear':true}}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);
    /* The right channel of an in-flight frame survives queue clearing. */
    g_assert_cmphex(qtest_readw(s, FIFO), ==, 0xfffe);
    g_assert_cmphex(qtest_readl(s, FIFO), ==, 0);
    status = get_pcm(s, "pcm-status");
    rx = qdict_get_qdict(status, "microphone");
    g_assert_cmpint(qdict_get_int(rx, "discarded"), ==, 1);
    g_assert_cmpint(qdict_get_int(rx, "consumed"), ==, 1);
    g_assert_cmpint(qdict_get_int(rx, "silence"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "samples"), ==, 5);
    qobject_unref(status);
    feed(s, 2, full, true);
    feed(s, 2, "AAAAAA==", false);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    qtest_system_reset(s);
    status = get_pcm(s, "pcm-status");
    rx = qdict_get_qdict(status, "microphone");
    g_assert_cmpint(qdict_get_int(rx, "submitted"), ==, 0);
    g_assert_cmpint(qdict_get_int(qdict_get_qdict(rx, "queue"),
                                 "free_bytes"), ==, 256 * 1024);
    g_assert_false(qtest_qom_get_bool(s, "/machine", "pcm-capture"));
    qobject_unref(status);
    qtest_quit(s);
    unlink(nand);
}

static void test_pcm_capture(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_codec(true, &nand);
    QDict *out;

    /*
     * BEST1502X: 44.1 kHz, stereo S16. Enabling mid-frame cannot retain
     * the right channel as the left channel of the next frame.
     */
    qtest_writel(s, CODEC + 0x44, 5);
    qtest_writel(s, CODEC + 0xb0, 4 << 15);
    qtest_writel(s, CODEC + 0xec, 0x3c361140);
    qtest_writel(s, CODEC + 0xe4, 1);
    qtest_writel(s, CODEC, 0x201);
    qtest_writew(s, FIFO, 0x7ffe);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    qtest_writew(s, FIFO, 0x8000);
    qtest_writel(s, FIFO, 0x76543210);
    for (int i = 0; i < 2; i++) {
        out = get_pcm(s, "pcm-output");
        g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 1);
        g_assert_cmpint(qdict_get_int(out, "rate"), ==, 44100);
        g_assert_cmpint(qdict_get_int(out, "channels"), ==, 2);
        g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "EDJUdg==");
        qobject_unref(out);
        qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    }
    /*
     * One sample per word in the 24-bit mode. A format change starts
     * another capture window. Disabling freezes that window.
     */
    qtest_writel(s, CODEC + 0x44, 0);
    qtest_writel(s, FIFO, 0xff800001);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", false);
    qtest_writel(s, FIFO, 0x234567);
    out = get_pcm(s, "pcm-output");
    g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 2);
    g_assert_cmpint(qdict_get_int(out, "bits"), ==, 24);
    g_assert_cmpint(qdict_get_int(out, "frame_bytes"), ==, 4);
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "AQCA/w==");
    qobject_unref(out);
    qtest_quit(s);
    unlink(nand);
}

static void test_pcm_window(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_codec(false, &nand);
    QDict *out;
    g_autofree uint8_t *bytes = NULL;
    size_t len;

    /*
     * Feed a circular word-wide descriptor for exactly three seconds.
     * A 44.1 kHz mono period is fractional and can end mid-word.
     */
    qtest_writel(s, CODEC + 0x44, 4);
    qtest_writel(s, CODEC + 0xb0, 4 << 14);
    qtest_writel(s, CODEC + 0xec, 0x3c361140);
    qtest_writel(s, CODEC + 0xe4, 1);
    qtest_writel(s, CODEC, 0x241);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    qtest_writel(s, RAM, 0xfedcba98);
    qtest_writel(s, DMA + 0x30, 1);
    for (int i = 0; i < 2; i++) {
        uint32_t addr = i ? CH0 : RAM + 16;

        qtest_writel(s, addr, RAM);
        qtest_writel(s, addr + 4, FIFO);
        qtest_writel(s, addr + 8, RAM + 16);
        qtest_writel(s, addr + 12, 0x00480040);
    }
    qtest_writel(s, CH0 + 16, 0x841);
    for (int i = 0; i < 600; i++) {
        qtest_clock_step(s, 5000000);
    }
    out = get_pcm(s, "pcm-output");
    g_assert_cmpint(qdict_get_int(out, "next"), ==, 132300);
    g_assert_cmpint(qdict_get_int(out, "first"), ==, 132300 - 131072);
    bytes = g_base64_decode(qdict_get_str(out, "pcm"), &len);
    g_assert_cmpuint(len, ==, 256 * 1024);
    for (size_t i = 0; i < len; i += 4) {
        g_assert_cmphex((uint32_t)ldl_le_p(bytes + i), ==, 0xfedcba98);
    }
    qobject_unref(out);
    qtest_quit(s);
    unlink(nand);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("miwear")) {
        qtest_add_func("/best15xx/pcm/dma", test_pcm_dma);
        qtest_add_func("/best15xx/pcm/queue", test_pcm_queue);
        qtest_add_func("/best15xx/pcm/capture", test_pcm_capture);
        qtest_add_func("/best15xx/pcm/window", test_pcm_window);
    }
    return g_test_run();
}
