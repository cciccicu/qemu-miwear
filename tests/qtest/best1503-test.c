/*
 * QTests for BEST15xx peripherals. No vendor firmware or host audio needed.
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
static QTestState *init_board_options(const char *profile, const char *chip,
                                      char **nand, const char *options)
{
    g_autofree char *dir = g_dir_make_tmp("best15xx-XXXXXX", NULL);
    g_autofree char *image = NULL;
    g_autofree char *hub = NULL;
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
             chip);
    stl_le_p(header + sizeof(header) - 4, 0x28100000);
    g_assert_true(g_file_set_contents(image, (char *)header, sizeof(header),
                                      NULL));
    if (g_str_has_prefix(chip, "best1502")) {
        hub = g_build_filename(dir, "vela_sensor.bin", NULL);
        g_assert_true(g_file_set_contents(hub, "SENS", 4, NULL));
    }
    qts = qtest_initf("-M miwear,profile=%s,nand-image=\"%s\" -kernel \"%s\" %s",
                      profile, *nand, image, options);
    if (hub) {
        unlink(hub);
    }
    unlink(image);
    rmdir(dir);
    return qts;
}

static QTestState *init_board(const char *profile, const char *chip, char **nand)
{
    return init_board_options(profile, chip, nand, "");
}

static QDict *object_dict(QTestState *s, const char *path, const char *property)
{
    QDict *reply = qtest_qmp(s,
        "{'execute':'qom-get','arguments':{'path':%s,'property':%s}}",
        path, property);
    QDict *d = qdict_get_qdict(reply, "return");

    qobject_ref(d);
    qobject_unref(reply);
    return d;
}

static QDict *machine_dict(QTestState *s, const char *property)
{
    return object_dict(s, "/machine", property);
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
    QTestState *s = init_board("n66", "best1503", &nand);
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
    status = machine_dict(s, "pcm-status");
    rx = qdict_get_qdict(status, "microphone");
    tx = qdict_get_qdict(status, "playback");
    g_assert_cmpint(qdict_get_int(rx, "consumed"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "silence"), ==, 2);
    g_assert_cmpint(qdict_get_int(rx, "starts"), ==, 1);
    g_assert_cmpint(qdict_get_int(rx, "stops"), ==, 1);
    g_assert_cmpint(qdict_get_int(tx, "frames"), ==, 2);
    g_assert_false(qdict_get_bool(tx, "active"));
    qobject_unref(status);
    out = machine_dict(s, "pcm-output");
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "EDJUdg==");
    g_assert_cmpint(qdict_get_int(out, "rate"), ==, 16000);
    qobject_unref(out);
    qtest_quit(s);
    unlink(nand);
}

static void test_pcm_queue(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("o65", "best1502x", &nand);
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
    status = machine_dict(s, "pcm-status");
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
    status = machine_dict(s, "pcm-status");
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
    status = machine_dict(s, "pcm-status");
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
    QTestState *s = init_board("o65", "best1502x", &nand);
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
    out = machine_dict(s, "pcm-output");
    g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "rate"), ==, 44100);
    g_assert_cmpint(qdict_get_int(out, "channels"), ==, 2);
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "EDJUdg==");
    qobject_unref(out);
    /* A new recording must not return audio from the previous one. */
    qtest_qom_set_bool(s, "/machine", "pcm-capture", true);
    out = machine_dict(s, "pcm-output");
    g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 2);
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "");
    qobject_unref(out);
    qtest_writel(s, FIFO, 0x76543210);
    /*
     * One sample per word in the 24-bit mode. A format change starts
     * another capture window. Disabling freezes that window.
     */
    qtest_writel(s, CODEC + 0x44, 0);
    qtest_writel(s, FIFO, 0xff800001);
    qtest_qom_set_bool(s, "/machine", "pcm-capture", false);
    qtest_writel(s, FIFO, 0x234567);
    out = machine_dict(s, "pcm-output");
    g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 3);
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
    QTestState *s = init_board("n66", "best1503", &nand);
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
    out = machine_dict(s, "pcm-output");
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

/* DesignWare DATA_CMD: bit 8 read, bit 9 stop, bit 10 repeated start. */
static void i2c_write_reg(QTestState *s, uint32_t base, uint8_t reg, uint8_t data)
{
    qtest_writel(s, base + 0x10, reg);
    qtest_writel(s, base + 0x10, 0x200 | data);
}

static uint32_t i2c_read_be(QTestState *s, uint32_t base, uint8_t reg,
                            unsigned len)
{
    uint32_t result = 0;

    qtest_writel(s, base + 0x10, reg);
    for (unsigned i = 0; i < len; i++) {
        qtest_writel(s, base + 0x10, 0x100 | (i == 0 ? 0x400 : 0) |
                     (i + 1 == len ? 0x200 : 0));
        result = result << 8 | (qtest_readl(s, base + 0x10) & 0xff);
    }
    return result;
}

static void test_sih6889(void)
{
    /* One 12-sample effect, followed by enough bytes to resemble a header. */
    const uint8_t table[] = { 1, 8, 5, 8, 16, 8, 17, 8, 23 };
    g_autofree char *nand = NULL;
    QTestState *s = init_board("p67", "best1503", &nand);
    uint32_t bus = 0x40060000;
    QDict *out;

    qtest_writel(s, bus + 4, 0x6b);
    qtest_writel(s, bus + 0x6c, 1);
    g_assert_cmphex(i2c_read_be(s, bus, 0, 1), ==, 0x89);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0e, 1), ==, 1);

    i2c_write_reg(s, bus, 0x20, 8);
    i2c_write_reg(s, bus, 0x04, 0x80);
    qtest_writel(s, bus + 0x10, 0x2a);
    for (size_t i = 0; i < sizeof(table); i++) {
        qtest_writel(s, bus + 0x10,
                     table[i] | (i + 1 == sizeof(table) ? 0x200 : 0));
    }
    i2c_write_reg(s, bus, 0x04, 0);
    i2c_write_reg(s, bus, 0x04, 0x80);
    g_assert_cmphex(i2c_read_be(s, bus, 0x2a, 3), ==, 0x010805);
    i2c_write_reg(s, bus, 0x04, 0);
    i2c_write_reg(s, bus, 0x34, 0x27);
    qtest_clock_step(s, 42000);
    i2c_write_reg(s, bus, 0x10, 2); /* Past the end of the table. */
    i2c_write_reg(s, bus, 0x0f, 0x11);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0e, 1), ==, 1);

    /* 12 kHz, play twice then wait 3 ms. Repeat this sequence once. */
    i2c_write_reg(s, bus, 7, 89);
    i2c_write_reg(s, bus, 0x10, 1);
    i2c_write_reg(s, bus, 0x11, 0x83);
    i2c_write_reg(s, bus, 0x18, 0x10);
    i2c_write_reg(s, bus, 0x1c, 0x21);
    i2c_write_reg(s, bus, 0x0f, 0x11);
    qtest_clock_step(s, 9999999);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0e, 1), ==, 4);
    qtest_clock_step(s, 1);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0e, 1), ==, 1);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0f, 1), ==, 0x10);
    g_assert_cmphex(i2c_read_be(s, bus, 2, 1), ==, 4);
    g_assert_cmphex(i2c_read_be(s, bus, 2, 1), ==, 0);

    i2c_write_reg(s, bus, 0x18, 0xf0);
    i2c_write_reg(s, bus, 0x0f, 0x11);
    qtest_clock_step(s, 36000000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x0e, 1), ==, 4);
    i2c_write_reg(s, bus, 0x0f, 0x10);
    i2c_write_reg(s, bus, 0x0f, 0x10);
    out = machine_dict(s, "haptic-status");
    g_assert_cmpint(qdict_get_int(out, "haptic_effects"), ==, 2);
    g_assert_cmpint(qdict_get_int(out, "haptic_errors"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "haptic_completed"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "haptic_stopped"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "haptic_elapsed_us"), ==, 36000);
    g_assert_cmpstr(qdict_get_str(out, "haptic_last_error"), ==, "missing-wave");
    g_assert_cmpint(qdict_get_int(out, "haptic_rejected_wave"), ==, 2);
    g_assert_cmpint(qdict_get_int(out, "haptic_wave"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "haptic_error_us"), ==, 42);
    g_assert_cmpint(qdict_get_int(out, "haptic_ram_bytes"), ==, sizeof(table));
    g_assert_cmpint(qdict_get_int(out, "haptic_ram_reads"), ==, 3);
    qobject_unref(out);
    qtest_quit(s);
    unlink(nand);
}

static void test_band_haptics(void)
{
    static const struct {
        const char *board;
        uint32_t bus;
    } bands[] = {
        { "n66", 0x40060000 }, { "n66nfc", 0x40060000 },
        { "o66", 0x40060000 }, { "o66nfc", 0x40060000 },
        { "q66", 0x40060000 }, { "q66nfc", 0x40060000 },
        { "n67", 0x40005000 }, { "n67gl", 0x40005000 },
    };
    /* One waveform from sample 5 to 28 inclusive, 24 kHz. */
    static const uint8_t table[] = { 0, 0, 5, 0, 28 };

    for (size_t i = 0; i < G_N_ELEMENTS(bands); i++) {
        g_autofree char *nand = NULL;
        uint32_t bus = bands[i].bus;
        QTestState *s = init_board(bands[i].board, "best1503", &nand);
        QDict *out;

        qtest_writel(s, bus + 4, 0x58);
        qtest_writel(s, bus + 0x6c, 1);
        g_assert_cmphex(i2c_read_be(s, bus, 0x64, 1), ==, 0x80);
        i2c_write_reg(s, bus, 0x0a, 1);
        i2c_write_reg(s, bus, 0x09, 1); /* Empty waveform. */
        for (size_t j = 0; j < G_N_ELEMENTS(table); j++) {
            i2c_write_reg(s, bus, 0x42, table[j]);
        }
        i2c_write_reg(s, bus, 0x07, 89);
        i2c_write_reg(s, bus, 0x09, 1);
        qtest_clock_step(s, 999999);
        g_assert_cmphex(i2c_read_be(s, bus, 0x3f, 1), ==, 7);
        qtest_clock_step(s, 1);
        g_assert_cmphex(i2c_read_be(s, bus, 0x3f, 1), ==, 0);
        g_assert_cmphex(i2c_read_be(s, bus, 2, 1), ==, 1);
        g_assert_cmphex(i2c_read_be(s, bus, 2, 1), ==, 0);

        /* Loop until STOP. A second STOP must not double count. */
        i2c_write_reg(s, bus, 0x12, 0xf0);
        i2c_write_reg(s, bus, 0x09, 1);
        qtest_clock_step(s, 7800000);
        i2c_write_reg(s, bus, 0x09, 2);
        i2c_write_reg(s, bus, 0x09, 2);
        out = machine_dict(s, "haptic-status");
        g_assert_cmpint(qdict_get_int(out, "haptic_gain"), ==, 89);
        g_assert_cmpint(qdict_get_int(out, "haptic_duration_us"), ==, -1);
        g_assert_cmpint(qdict_get_int(out, "haptic_elapsed_us"), ==, 7800);
        g_assert_cmpint(qdict_get_int(out, "haptic_effects"), ==, 2);
        g_assert_cmpint(qdict_get_int(out, "haptic_errors"), ==, 1);
        g_assert_cmpint(qdict_get_int(out, "haptic_completed"), ==, 1);
        g_assert_cmpint(qdict_get_int(out, "haptic_stopped"), ==, 1);
        qobject_unref(out);
        qtest_quit(s);
        unlink(nand);
    }
}

static void amplifier_write(QTestState *s, uint32_t bus, uint8_t reg,
                            uint16_t value)
{
    qtest_writel(s, bus + 0x10, reg);
    qtest_writel(s, bus + 0x10, value >> 8);
    qtest_writel(s, bus + 0x10, 0x200 | (value & 0xff));
}

static void test_i2s_playback(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("p65", "best1502p", &nand);
    const unsigned i2s = 0x4000f000;
    QDict *status, *out;

    g_assert_false(qtest_qom_get_bool(s, "/machine", "speaker-capture"));
    qtest_qom_set_bool(s, "/machine", "speaker-capture", true);
    qtest_writel(s, 0x4000010c, (384 - 2) << 13); /* 16 kHz, 32 BCLK */
    qtest_writel(s, i2s, 1);
    qtest_writel(s, i2s + 0x34, 2);
    qtest_writel(s, i2s + 0x2c, 1);
    qtest_writel(s, i2s + 8, 1);
    qtest_writel(s, i2s + 0x1c8, 2);
    qtest_writel(s, RAM, 0x76543210);
    qtest_writel(s, DMA + 0x30, 1);
    qtest_writel(s, CH0, RAM);
    qtest_writel(s, CH0 + 4, i2s + 0x240);
    qtest_writel(s, CH0 + 12, 0x04249140); /* 160 two-slot frames */
    qtest_writel(s, CH0 + 16, 0x941); /* memory to request 5 */
    qtest_clock_step(s, 5000000);
    g_assert_cmphex(qtest_readl(s, CH0), ==, RAM);
    qtest_writel(s, i2s + 0xc, 1);
    qtest_clock_step(s, 5000000);
    status = machine_dict(s, "speaker-status");
    g_assert_true(qdict_get_bool(status, "active"));
    g_assert_cmpint(qdict_get_int(status, "rate"), ==, 16000);
    g_assert_cmpint(qdict_get_int(status, "channels"), ==, 2);
    g_assert_cmpint(qdict_get_int(status, "frames"), ==, 80);
    qobject_unref(status);
    out = machine_dict(s, "speaker-output");
    g_assert_true(g_str_has_prefix(qdict_get_str(out, "pcm"), "EDJUdg"));
    qobject_unref(out);
    qtest_qom_set_bool(s, "/machine", "speaker-capture", true);
    out = machine_dict(s, "speaker-output");
    g_assert_cmpint(qdict_get_int(out, "epoch"), ==, 2);
    g_assert_cmpstr(qdict_get_str(out, "pcm"), ==, "");
    qobject_unref(out);

    qtest_writel(s, i2s + 8, 0);
    qtest_clock_step(s, 5000000);
    status = machine_dict(s, "speaker-status");
    g_assert_cmpint(qdict_get_int(status, "frames"), ==, 80);
    g_assert_cmpint(qdict_get_int(status, "stops"), ==, 1);
    qobject_unref(status);
    qtest_writel(s, 0x4000010c, (128 - 2) << 13);
    qtest_writel(s, i2s + 8, 1);
    qtest_clock_step(s, 5000000);
    status = machine_dict(s, "speaker-status");
    g_assert_cmpint(qdict_get_int(status, "rate"), ==, 48000);
    g_assert_cmpint(qdict_get_int(status, "frames"), ==, 160);
    g_assert_cmpint(qdict_get_int(status, "stream_frames"), ==, 80);
    qobject_unref(status);
    status = machine_dict(s, "pcm-status");
    g_assert_cmpint(qdict_get_int(qdict_get_qdict(status, "playback"),
                                  "frames"), ==, 0);
    qobject_unref(status);
    qtest_system_reset(s);
    g_assert_false(qtest_qom_get_bool(s, "/machine", "speaker-capture"));
    qtest_quit(s);
    unlink(nand);
}

static void test_amplifier(void)
{
    static const struct {
        const char *board;
        const char *chip;
        uint32_t bus;
    } watches[] = {
        { "o65", "best1502x", 0x40005000 },
        { "p65", "best1502p", 0x40006000 },
        { "p65gl", "best1502p", 0x40006000 },
    };

    for (size_t i = 0; i < G_N_ELEMENTS(watches); i++) {
        g_autofree char *nand = NULL;
        uint32_t bus = watches[i].bus;
        QTestState *s = init_board(watches[i].board, watches[i].chip, &nand);

        qtest_writel(s, bus + 4, 0x34);
        qtest_writel(s, bus + 0x6c, 1);
        g_assert_cmphex(i2c_read_be(s, bus, 3, 2), ==, 0x0600);
        amplifier_write(s, bus, 3, 0);
        g_assert_cmphex(i2c_read_be(s, bus, 3, 2), ==, 0x0600);

        /* Only a complete 16-bit write changes the configuration. */
        amplifier_write(s, bus, 4, 0x8a30);
        i2c_write_reg(s, bus, 4, 0xff);
        g_assert_cmphex(i2c_read_be(s, bus, 4, 2), ==, 0x8a30);
        amplifier_write(s, bus, 9, 2);
        g_assert_cmphex(i2c_read_be(s, bus, 0x90, 2), ==, 3);
        g_assert_cmphex(i2c_read_be(s, bus, 4, 2), ==, 0);
        amplifier_write(s, bus, 0xc0, 0x142e);
        amplifier_write(s, bus, 9, 0);
        g_assert_cmphex(i2c_read_be(s, bus, 0, 2) & 2, ==, 2);
        g_assert_cmphex(i2c_read_be(s, bus, 0xc0, 2), ==, 0x942e);
        amplifier_write(s, bus, 9, 8);
        amplifier_write(s, bus, 0xaf, 0x3008);
        g_assert_cmphex(i2c_read_be(s, bus, 0xaf, 2), ==, 0x3008);
        amplifier_write(s, bus, 0xaf, 0x3000);
        g_assert_cmphex(i2c_read_be(s, bus, 0xaf, 2), ==, 0x7000);
        g_assert_cmphex(i2c_read_be(s, bus, 0xbd, 2) & 2, ==, 2);
        amplifier_write(s, bus, 9, 1);
        g_assert_cmphex(i2c_read_be(s, bus, 0xbd, 2) & 2, ==, 0);
        g_assert_cmphex(i2c_read_be(s, bus, 0xc0, 2), ==, 0x142e);
        qtest_quit(s);
        unlink(nand);
    }
}

static void test_w1150(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("n67", "best1503", &nand);
    const uint32_t bus = 0x40063000;
    QDict *reply, *status;

    qtest_writel(s, bus + 4, 0x48);
    qtest_writel(s, bus + 0x6c, 1);
    i2c_write_reg(s, bus, 0x80, 0x65);
    g_assert_cmphex(i2c_read_be(s, bus, 0x3e, 1), ==, 0xe5);
    reply = qtest_qmp(s, "{'execute':'qom-set', 'arguments':"
        "{'path':'/machine','property':'light-adc','value':[8100,400]}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);

    qtest_clock_step(s, 100000000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x10, 1), ==, 0);
    i2c_write_reg(s, bus, 2, 3);
    i2c_write_reg(s, bus, 0, 2);
    qtest_clock_step(s, 25000000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x10, 1), ==, 0x80);
    g_assert_cmphex(i2c_read_be(s, bus, 0x13, 4), ==, 0x1fa40190);
    g_assert_cmphex(i2c_read_be(s, bus, 0x10, 1), ==, 0);
    status = machine_dict(s, "sensor-status");
    g_assert_cmpint(qdict_get_int(status, "light_samples"), ==, 1);
    qobject_unref(status);

    /* Watch 6 reads short exposures through a 9-bit count and a
     * non-incrementing port. Verify gain tags and FIFO flush. */
    i2c_write_reg(s, bus, 2, 0);
    i2c_write_reg(s, bus, 0x60, 0x20);
    qtest_clock_step(s, 100000000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x64, 2), ==, 256);
    g_assert_cmphex(i2c_read_be(s, bus, 0x66, 4), ==, 0xefd2efd2);
    g_assert_cmphex(i2c_read_be(s, bus, 0x64, 2), ==, 254);
    qtest_clock_step(s, 192000); /* One unread conversion before the flush. */
    i2c_write_reg(s, bus, 0x68, 1);
    g_assert_cmphex(i2c_read_be(s, bus, 0x64, 2), ==, 0);
    i2c_write_reg(s, bus, 0x60, 0x22);
    qtest_clock_step(s, 192000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x66, 4), ==, 0xefd2f190);
    qtest_quit(s);
    unlink(nand);
}

static void test_hub(const char *profile, const char *chip, uint32_t bus)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board(profile, chip, &nand);
    const uint32_t ap = 0x40000128, sens = 0x50000098;
    QDict *reply, *status;

    g_assert_cmphex(qtest_readl(s, 0x40160404) >> 15 & 31, ==, 4);
    /* The sending CPU's data latch is raw pending at the peer.
     * Enabling the mask delivers it, CLR posts DONE to the sender. */
    qtest_writel(s, ap, 1 << 4);
    g_assert_cmphex(qtest_readl(s, sens), ==, 1 << 16);
    qtest_writel(s, sens, 1 << 8);
    g_assert_cmphex(qtest_readl(s, sens) >> 24, ==, 1);
    qtest_writel(s, ap + 4, 1 << 4);
    g_assert_cmphex(qtest_readl(s, sens) >> 16, ==, 0);
    g_assert_cmphex(qtest_readl(s, ap) & 1, ==, 1);
    qtest_writel(s, ap + 4, 1);
    g_assert_cmphex(qtest_readl(s, ap), ==, 0);

    /* Both SENS variants have separate PSC interrupt masks. */
    qtest_writel(s, 0x400850b0, 1 << 27);
    g_assert_cmphex(qtest_readl(s, 0x40085080), ==, 0);
    g_assert_cmphex(qtest_readl(s, 0x400850b0), ==, 1 << 27);

    qtest_writel(s, bus + 4, 0x0e);
    qtest_writel(s, bus + 0x6c, 1);
    g_assert_cmphex(i2c_read_be(s, bus, 0, 2), ==, 0x480e);
    reply = qtest_qmp(s, "{'execute':'qom-set', 'arguments':"
        "{'path':'/machine','property':'motion-sample','value':"
        "[0,0,1000,0,0,0,30000,-15000,45000]}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);
    i2c_write_reg(s, bus, 0x31, 1);
    qtest_clock_step(s, 10000000);
    g_assert_cmphex(i2c_read_be(s, bus, 0x11, 4), ==, 0x00c8ff9c);
    g_assert_cmphex(i2c_read_be(s, bus, 0x15, 2), ==, 300);
    status = machine_dict(s, "sensor-status");
    g_assert_cmpint(qdict_get_int(status, "mag_consumed"), ==, 0);
    qobject_unref(status);
    i2c_read_be(s, bus, 0x18, 1);
    status = machine_dict(s, "sensor-status");
    g_assert_cmpint(qdict_get_int(status, "mag_consumed"), ==, 1);
    qobject_unref(status);
    qtest_quit(s);
    unlink(nand);
}

static void test_hub_x(void)
{
    test_hub("o65", "best1502x", 0x5000f000);
}

static void test_hub_p(void)
{
    test_hub("p65", "best1502p", 0x50006000);
}

#define GNSS_START 700000000
#define GNSS_TICK 1000000000
#define UART1 0x5000b000
#define GPIO0 0x40081000
#define GPIO1 0x40089000

static void set_fix(QTestState *s, bool on)
{
    QDict *reply = qtest_qmp(s, on ?
        "{'execute':'qom-set', 'arguments':{'path':'/machine',"
        "'property':'gnss-fix','value':[-33868820,151209300,-9,680,2816]}}" :
        "{'execute':'qom-set', 'arguments':{'path':'/machine',"
        "'property':'gnss-fix','value':[]}}");

    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);
}

static void read_nmea(QTestState *s, uint32_t uart, char *data, size_t max)
{
    size_t n = 0;

    while (n < max - 1) {
        if (qtest_readl(s, uart + 0x18) & 0x10) {
            qtest_clock_step(s, 10000);
            if (qtest_readl(s, uart + 0x18) & 0x10) {
                break;
            }
        }
        data[n++] = qtest_readl(s, uart) & 0xff;
    }
    data[n] = 0;
    for (const char *p = data; *p; p += 5) {
        uint8_t sum = 0;
        char tail[8];

        g_assert_cmpint(*p++, ==, '$');
        while (*p && *p != '*') {
            sum ^= *p++;
        }
        snprintf(tail, sizeof(tail), "*%02X\r\n", sum);
        g_assert_true(g_str_has_prefix(p, tail));
    }
}

static void test_gnss_uart(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("o65", "best1502x", &nand);
    const unsigned enable = 1u << (59 - 32);
    const unsigned reset = 1u << (42 - 32);
    char data[1024];
    QDict *status;

    qtest_writel(s, UART1 + 0x30, 0x301);
    qtest_writel(s, UART1 + 0x2c, 0x70);
    qtest_writel(s, GPIO1 + 4, enable | reset);
    qtest_writel(s, GPIO1, enable);
    set_fix(s, true);
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, UART1, data, sizeof(data));
    g_assert_cmpstr(data, ==, "");
    qtest_writel(s, GPIO1, reset);
    qtest_clock_step(s, GNSS_START);
    read_nmea(s, UART1, data, sizeof(data));
    g_assert_true(g_str_has_prefix(data, "$PAIR011,1*"));
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, UART1, data, sizeof(data));
    g_assert_nonnull(strstr(data, "$GNGGA,"));
    g_assert_nonnull(strstr(data, ",3352.12920,S,15112.55800,E,1,08,0.9,-0.9,M"));
    g_assert_nonnull(strstr(data, "$GNRMC,"));
    g_assert_nonnull(strstr(data, ",281.6,"));

    set_fix(s, false);
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, UART1, data, sizeof(data));
    g_assert_nonnull(strstr(data, ",V,,,,,,,"));
    g_assert_null(strstr(data, "3352."));
    qtest_writel(s, GPIO1 + 0xc, enable);
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, UART1, data, sizeof(data));
    g_assert_cmpstr(data, ==, "");
    status = machine_dict(s, "sensor-status");
    g_assert_false(qdict_get_bool(status, "gnss_powered"));
    g_assert_false(qdict_get_bool(status, "gnss_signal"));
    g_assert_cmpint(qdict_get_int(status, "gnss_samples"), ==, 1);
    g_assert_cmpint(qdict_get_int(status, "gnss_starts"), ==, 1);
    qobject_unref(status);
    qtest_quit(s);
    unlink(nand);
}

#define GPIO2 0x4008a000
#define AP_UART1 0x4000c000

static void test_gnss_ap_uart(void)
{
    const char program[512] = "AG3335M_Vtest.15,S,N";
    const char *query = "$PAIR020*38\r\n";
    g_autofree char *nand = NULL;
    g_autofree char *file = NULL;
    g_autofree char *options = NULL;
    char data[1024];
    QTestState *s;
    QDict *status;
    int fd = g_file_open_tmp("best15xx-gnss-XXXXXX", &file, NULL);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    g_assert_true(g_file_set_contents(file, program, sizeof(program), NULL));
    options = g_strdup_printf(
        "-drive if=none,id=bes-gnss,format=raw,readonly=on,file=\"%s\"", file);
    s = init_board_options("p67", "best1503", &nand, options);
    qtest_writel(s, AP_UART1 + 0x30, 0x301);
    qtest_writel(s, AP_UART1 + 0x2c, 0x70);
    qtest_writel(s, GPIO1 + 4, 1u << (58 - 32));
    qtest_writel(s, GPIO2 + 4, 1u << (65 - 64));
    qtest_writel(s, GPIO1, 1u << (58 - 32));
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, AP_UART1, data, sizeof(data));
    g_assert_cmpstr(data, ==, "");
    qtest_writel(s, GPIO2, 1u << (65 - 64));
    qtest_clock_step(s, GNSS_START);
    read_nmea(s, AP_UART1, data, sizeof(data));
    g_assert_cmpstr(data, ==, "$PAIR001,2,0*39\r\n");
    for (const char *p = query; *p; p++) {
        qtest_writel(s, AP_UART1, *p);
    }
    read_nmea(s, AP_UART1, data, sizeof(data));
    g_assert_true(g_str_has_prefix(data, "$PAIR020,AG3335M_Vtest.15,S,N*"));
    set_fix(s, true);
    qtest_clock_step(s, GNSS_TICK);
    read_nmea(s, AP_UART1, data, sizeof(data));
    g_assert_nonnull(strstr(data, ",3352.12920,S,15112.55800,E,"));
    qtest_writel(s, GPIO2 + 0xc, 1u << (65 - 64));
    status = machine_dict(s, "sensor-status");
    g_assert_false(qdict_get_bool(status, "gnss_powered"));
    g_assert_cmpint(qdict_get_int(status, "gnss_queries"), ==, 1);
    g_assert_cmpint(qdict_get_int(status, "gnss_samples"), ==, 1);
    qobject_unref(status);
    qtest_quit(s);
    unlink(file);
    unlink(nand);
}

#define LCDC  0x40200000
#define DSI   0x40230000

static void dsi_write(QTestState *s, uint32_t header)
{
    qtest_writel(s, DSI + 0x18, header);
    qtest_writel(s, DSI + 0x14, 0x40005);
}

static void test_panel_reset(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("p65", "best1502p", &nand);
    QDict *d;

    qtest_writel(s, GPIO2 + 4, 1);
    qtest_writel(s, GPIO2, 1);
    dsi_write(s, 0x1105); /* sleep out */
    dsi_write(s, 0x2905); /* display on */
    dsi_write(s, 0x3905); /* idle */
    dsi_write(s, 0x3505);
    dsi_write(s, 0x205315);
    dsi_write(s, 0x525115);
    qtest_clock_step(s, 40000000);
    d = object_dict(s, "/machine/lcdc", "display-status");
    g_assert_true(qdict_get_bool(d, "idle"));
    g_assert_cmpint(qdict_get_int(d, "brightness"), ==, 0x52);
    g_assert_cmpint(qdict_get_int(d, "control_display"), ==, 0x20);
    g_assert_cmpint(qdict_get_int(d, "te_pulses"), >, 0);
    qobject_unref(d);
    g_assert_true(qtest_qom_get_bool(s, "/machine/lcdc", "panel-visible"));
    qtest_writel(s, LCDC + 0x224, 1);
    qtest_writel(s, GPIO2 + 0xc, 1);
    d = object_dict(s, "/machine/lcdc", "display-status");
    g_assert_true(qdict_get_bool(d, "frame_busy"));
    g_assert_true(qdict_get_bool(d, "reset_low"));
    g_assert_false(qdict_get_bool(d, "idle"));
    g_assert_false(qdict_haskey(d, "brightness"));
    g_assert_false(qdict_haskey(d, "control_display"));
    qobject_unref(d);
    g_assert_false(qtest_qom_get_bool(s, "/machine/lcdc", "panel-visible"));
    dsi_write(s, 0x1105);
    dsi_write(s, 0x2905);
    qtest_writel(s, GPIO2, 1);
    g_assert_false(qtest_qom_get_bool(s, "/machine/lcdc", "panel-visible"));
    g_assert_cmphex(qtest_readl(s, LCDC + 0x224) & 1, ==, 1);
    qtest_clock_step(s, 10000000);
    g_assert_cmphex(qtest_readl(s, LCDC + 0x224) & 1, ==, 0);
    dsi_write(s, 0x2905);
    g_assert_false(qtest_qom_get_bool(s, "/machine/lcdc", "panel-visible"));
    dsi_write(s, 0x1105);
    g_assert_true(qtest_qom_get_bool(s, "/machine/lcdc", "panel-visible"));
    qtest_quit(s);
    unlink(nand);
}

static void test_qspi_display(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("n66", "best1503", &nand);
    QDict *d;

    qtest_writel(s, LCDC + 0x284, 0x02005100);
    qtest_writel(s, LCDC + 0x288, 0x0f83bbaa);
    qtest_writel(s, LCDC + 0x280, 1);
    qtest_writel(s, LCDC + 0x224, 1);
    qtest_clock_step(s, 8000000);
    d = object_dict(s, "/machine/lcdc", "display-status");
    g_assert_false(qdict_haskey(d, "brightness"));
    g_assert_cmpint(qdict_get_int(d, "done"), ==, 1);
    g_assert_cmpint(qdict_get_int(d, "composed"), ==, 0);
    g_assert_false(qdict_haskey(d, "last_compose_us"));
    qobject_unref(d);

    qtest_writel(s, LCDC + 0x280, 0xf3);
    qtest_writel(s, LCDC + 0x284, 0x02001100);
    qtest_writel(s, LCDC + 0x280, 1);
    qtest_writel(s, LCDC + 0x284, 0x02002900);
    qtest_writel(s, LCDC + 0x280, 1);
    qtest_writel(s, LCDC + 0x118, 0x20003);
    qtest_writel(s, LCDC + 0x224, 1);
    qtest_writel(s, LCDC + 0x224, 1);
    qtest_clock_step(s, 10000000);
    d = object_dict(s, "/machine/lcdc", "display-status");
    g_assert_cmpint(qdict_get_int(d, "brightness_bits"), ==, 16);
    g_assert_cmpint(qdict_get_int(d, "brightness"), ==, 0xf83);
    g_assert_cmpint(qdict_get_int(d, "starts"), ==, 2);
    g_assert_cmpint(qdict_get_int(d, "done"), ==, 2);
    g_assert_cmpint(qdict_get_int(d, "busy_rejections"), ==, 1);
    g_assert_cmpint(qdict_get_int(d, "composed"), ==, 1);
    g_assert_cmpint(qdict_get_int(d, "pixels"), ==, 6);
    g_assert_cmpint(qdict_get_int(d, "width"), ==, 3);
    g_assert_cmpint(qdict_get_int(d, "height"), ==, 2);
    g_assert_cmpint(qdict_get_int(d, "last_compose_us"), ==,
                    qdict_get_int(d, "last_start_us"));
    g_assert_cmpint(qdict_get_int(d, "last_done_us"), >,
                    qdict_get_int(d, "last_start_us"));
    qobject_unref(d);
    qtest_quit(s);
    unlink(nand);
}

#define AP_SPI0 0x40007000
#define CROWN_CS (1u << (53 - 32))

static uint8_t crown_packet(QTestState *s, uint8_t cmd, uint8_t data)
{
    qtest_writel(s, GPIO1 + 0xc, CROWN_CS);
    qtest_writel(s, AP_SPI0 + 8, cmd);
    qtest_readl(s, AP_SPI0 + 8);
    qtest_writel(s, AP_SPI0 + 8, data);
    qtest_writel(s, GPIO1, CROWN_CS);
    return qtest_readl(s, AP_SPI0 + 8);
}

static void turn_wheel(QTestState *s, const char *direction)
{
    qtest_qmp_assert_success(s,
        "{'execute':'input-send-event','arguments':{'events':["
        "{'type':'btn','data':{'button':%s,'down':true}},"
        "{'type':'btn','data':{'button':%s,'down':false}}]}}",
        direction, direction);
}

static void test_spi_crown(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("p65", "best1502p", &nand);
    const uint32_t irq = 1u << (72 - 64);

    qtest_writel(s, GPIO1 + 4, CROWN_CS);
    qtest_writel(s, GPIO1, CROWN_CS);
    qtest_writel(s, AP_SPI0, 0x70100);
    qtest_writel(s, AP_SPI0 + 4, 2);
    g_assert_cmphex(crown_packet(s, 0, 0xff), ==, 0x35);
    g_assert_cmphex(crown_packet(s, 1, 0xff), ==, 2);
    crown_packet(s, 0x83, 0x1d);
    g_assert_cmphex(qtest_readl(s, GPIO2 + 0x50) & irq, ==, irq);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(qtest_readl(s, GPIO2 + 0x50) & irq, ==, 0);
    g_assert_cmphex(crown_packet(s, 2, 0xff), ==, 0x80);
    g_assert_cmphex(qtest_readl(s, GPIO2 + 0x50) & irq, ==, irq);
    g_assert_cmphex(crown_packet(s, 7, 0xff), ==, 0x10);
    g_assert_cmphex(crown_packet(s, 9, 0xff), ==, 0);
    g_assert_cmphex(crown_packet(s, 2, 0xff), ==, 0);
    qtest_quit(s);
    unlink(nand);
}

#define MOT_CLK   (1u << 9)
#define MOT_SDIO  (1u << 8)
#define MOT_IRQ   (1u << 13)

static uint8_t mot_access(QTestState *s, uint8_t command, uint8_t value)
{
    uint8_t result = 0;
    uint16_t word = (command << 8) | value;

    qtest_writel(s, GPIO2 + 4, MOT_SDIO);
    for (int i = 15; i >= 0; i--) {
        if (i == 7 && !(command & 0x80)) {
            qtest_writel(s, GPIO2 + 0x10, MOT_SDIO);
        }
        qtest_writel(s, GPIO2 + 0xc, MOT_CLK);
        if (i >= 8 || (command & 0x80)) {
            qtest_writel(s, GPIO2 + ((word >> i & 1) ? 0 : 0xc), MOT_SDIO);
        } else {
            int bit = !!(qtest_readl(s, GPIO2 + 0x50) & MOT_SDIO);

            result = (result << 1) | bit;
        }
        qtest_writel(s, GPIO2, MOT_CLK);
    }
    return result;
}

static void test_mot5859(void)
{
    g_autofree char *nand = NULL;
    QTestState *s = init_board("o65", "best1502x", &nand);

    /* No chip select. A stray pulse followed by idle resyncs SDIO. */
    qtest_writel(s, GPIO2 + 4, MOT_CLK | MOT_SDIO);
    qtest_writel(s, GPIO2, MOT_CLK);
    qtest_clock_step(s, 3000000);
    g_assert_cmphex(mot_access(s, 0, 0), ==, 0x58);
    g_assert_cmphex(mot_access(s, 1, 0), ==, 0x59);
    mot_access(s, 0x86, 0x91);
    g_assert_cmphex(mot_access(s, 6, 0), ==, 0x91);
    g_assert_cmphex(qtest_readl(s, GPIO1 + 0x50) & MOT_IRQ, ==, MOT_IRQ);
    turn_wheel(s, "wheel-up");
    g_assert_cmphex(qtest_readl(s, GPIO1 + 0x50) & MOT_IRQ, ==, 0);
    g_assert_cmphex(mot_access(s, 2, 0), ==, 0x80);
    g_assert_cmphex(qtest_readl(s, GPIO1 + 0x50) & MOT_IRQ, ==, MOT_IRQ);
    g_assert_cmphex(mot_access(s, 3, 0), ==, 0x10);
    g_assert_cmphex(mot_access(s, 0x12, 0), ==, 0);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(mot_access(s, 2, 0), ==, 0x80);
    g_assert_cmphex(mot_access(s, 3, 0), ==, 0xf0);
    g_assert_cmphex(mot_access(s, 0x12, 0), ==, 0xf0);
    g_assert_cmphex(mot_access(s, 2, 0), ==, 0);
    qtest_quit(s);
    unlink(nand);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("miwear")) {
        qtest_add_func("/best15xx/crown/mot5859", test_mot5859);
        qtest_add_func("/best15xx/crown/spi", test_spi_crown);
        qtest_add_func("/best15xx/display/qspi", test_qspi_display);
        qtest_add_func("/best15xx/display/reset", test_panel_reset);
        qtest_add_func("/best15xx/gnss/uart", test_gnss_uart);
        qtest_add_func("/best15xx/gnss/ap-uart", test_gnss_ap_uart);
        qtest_add_func("/best15xx/light/w1150", test_w1150);
        qtest_add_func("/best15xx/sens/1502x", test_hub_x);
        qtest_add_func("/best15xx/sens/1502p", test_hub_p);
        qtest_add_func("/best15xx/haptic/sih6889", test_sih6889);
        qtest_add_func("/best15xx/haptic/aw86225", test_band_haptics);
        qtest_add_func("/best15xx/pcm/amplifier", test_amplifier);
        qtest_add_func("/best15xx/pcm/speaker", test_i2s_playback);
        qtest_add_func("/best15xx/pcm/dma", test_pcm_dma);
        qtest_add_func("/best15xx/pcm/queue", test_pcm_queue);
        qtest_add_func("/best15xx/pcm/capture", test_pcm_capture);
        qtest_add_func("/best15xx/pcm/window", test_pcm_window);
    }
    return g_test_run();
}
