/*
 * BEST1600 shared SRAM and interprocessor transport tests.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qobject/qdict.h"
#include "qobject/qlist.h"
#include "libqtest.h"

/* Minimal V4 memory layout. No firmware or guest instructions are needed. */
static void make_image(const char *path, uint32_t offset)
{
    uint8_t header[4096] = { 0 };
    uint32_t base = 0x2c000000 + offset;

    stl_le_p(header, 0xffffffff);
    stl_le_p(header + 4, 0x40000);
    stl_le_p(header + 12, base + 0x100);
    stw_le_p(header + 0x10, 0x4814); /* MSP and MSPLIM literals */
    stl_le_p(header + 0x12, 0x8808f380);
    stw_le_p(header + 0x16, 0x4814);
    stl_le_p(header + 0x18, 0x880af380);
    stl_le_p(header + 0x64, 0x20040000);
    stl_le_p(header + 0x68, 0x20000000);
    snprintf((char *)header + 0x100, 256,
             "CHIP=best1600\nFLASH_BASE=0x28000000\n"
             "OTA_CODE_OFFSET=0x%x\nFLASH_SIZE=0x1000000\n", offset);
    stl_le_p(header + sizeof(header) - 4, base);
    g_assert_true(g_file_set_contents(path, (char *)header, sizeof(header),
                                      NULL));
}

static QTestState *init_profile(const char *profile, const char *extra)
{
    g_autofree char *dir = g_dir_make_tmp("best1600-XXXXXX", NULL);
    g_autofree char *ap = NULL, *tee = NULL, *bth = NULL;
    QTestState *s;
    int fd;

    g_assert_nonnull(dir);
    ap = g_build_filename(dir, "vela_ap.bin", NULL);
    tee = g_build_filename(dir, "vela_tee.bin", NULL);
    make_image(ap, 0x100000);
    make_image(tee, 0x20000);
    fd = g_file_open_tmp("best1600-nor-XXXXXX", &bth, NULL);
    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(ftruncate(fd, 4 * 1024 * 1024), ==, 0);
    close(fd);
    s = qtest_initf("-M miwear,profile=%s,sensor-nor=\"%s\" -kernel \"%s\" %s",
                    profile, bth, ap, extra);
    unlink(bth);
    unlink(tee);
    unlink(ap);
    rmdir(dir);
    return s;
}

static QTestState *init_board(const char *extra)
{
    return init_profile("n62", extra);
}

#define TABLE     0x2048b000
#define VDEV      (TABLE + 0x48)
#define RX        (TABLE + 0xd0)
#define TX        (TABLE + 0x1b0)
#define RX_BUF    (TABLE + 0x290)
#define TX_BUF    (TABLE + 0x2290)
#define KICK      0x500000b8
#define AVAIL     0x80
#define USED      0x98
#define NS_LEN    56

static void init_ring(QTestState *s, unsigned index, uint32_t base,
                      uint32_t buf, bool write)
{
    uint32_t config = VDEV + 28 + index * 20;

    qtest_writel(s, config, base);
    qtest_writel(s, config + 4, 8);
    qtest_writel(s, config + 8, 8);
    qtest_writeq(s, base, buf);
    qtest_writel(s, base + 8, 1024);
    qtest_writew(s, base + 12, write ? 2 : 0);
}

static void send_ns(QTestState *s, uint16_t idx, const char *name,
                    uint32_t flags)
{
    uint8_t msg[NS_LEN] = { 0 };

    stl_le_p(msg, 1030);
    stl_le_p(msg + 4, 53);
    stw_le_p(msg + 12, NS_LEN - 16);
    g_strlcpy((char *)msg + 16, name, 32);
    stl_le_p(msg + 48, 1030);
    stl_le_p(msg + 52, flags);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, idx);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, TX + USED + 2), ==, idx);
}

static void init_audio(QTestState *s)
{
    qtest_writel(s, TABLE, 1);
    qtest_writel(s, TABLE + 4, 1);
    qtest_writel(s, TABLE + 16, VDEV - TABLE);
    qtest_writel(s, VDEV, 3);
    qtest_writel(s, VDEV + 4, 7);
    qtest_writeb(s, VDEV + 24, 4);
    qtest_writeb(s, VDEV + 25, 2);
    init_ring(s, 0, RX, RX_BUF, true);
    init_ring(s, 1, TX, TX_BUF, false);
    qtest_writew(s, RX + AVAIL + 2, 1);
}

static void test_audio_fs(void)
{
    QTestState *s = init_board("");
    const char *name = "rpmsgfs-test";
    uint64_t cookie = 0x0102030405060708ULL;
    uint8_t msg[144] = { 0 };

    init_audio(s);
    /* No acknowledgment extension negotiated yet. */
    send_ns(s, 1, name, 0);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 0);
    send_ns(s, 2, name, 1);
    qtest_writel(s, VDEV + 16, 3); /* NS and ACK */
    send_ns(s, 3, name, 0);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 1);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 4), ==, 53);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 48), ==, 1030);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 52), ==, 2);

    stl_le_p(msg, 1030);
    stl_le_p(msg + 4, 1030);
    stw_le_p(msg + 12, 24);
    stl_le_p(msg + 16, 1); /* OPEN */
    stq_le_p(msg + 24, cookie);
    qtest_writew(s, RX + AVAIL + 2, 2);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, 4);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 2);
    g_assert_cmpuint(qtest_readl(s, RX_BUF), ==, 1030);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 4), ==, 1030);
    g_assert_cmpuint(qtest_readw(s, RX_BUF + 12), ==, 16);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 16), ==, 1);
    g_assert_cmpint((int32_t)qtest_readl(s, RX_BUF + 20), ==, -2);
    g_assert_cmphex(qtest_readq(s, RX_BUF + 24), ==, cookie);

    /* No response to a truncated request, or after unbinding. */
    qtest_writew(s, RX + AVAIL + 2, 3);
    qtest_writew(s, TX_BUF + 12, 15);
    qtest_writew(s, TX + AVAIL + 2, 5);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 2);
    /* The mount checks /proc/ by STAT before opening any file. */
    stw_le_p(msg + 12, 115);
    stl_le_p(msg + 16, 20);
    memcpy(msg + 120, "/proc/", 7);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, 6);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 3);
    g_assert_cmpuint(qtest_readw(s, RX_BUF + 12), ==, 108);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 20), ==, 0);
    g_assert_cmphex(qtest_readq(s, RX_BUF + 24), ==, cookie);
    g_assert_cmphex(qtest_readl(s, RX_BUF + 36), ==, 0040555);

    qtest_writew(s, RX + AVAIL + 2, 4);
    memcpy(msg + 120, "/proc/irqs", 11);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, 7);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 4);
    g_assert_cmpint((int32_t)qtest_readl(s, RX_BUF + 20), ==, -2);

    /* The second packed stat layout has a longer metadata area. */
    stw_le_p(msg + 12, 123);
    memcpy(msg + 128, "/proc/", 7);
    qtest_writew(s, RX + AVAIL + 2, 5);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, 8);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 5);
    g_assert_cmpuint(qtest_readw(s, RX_BUF + 12), ==, 116);
    g_assert_cmpuint(qtest_readl(s, RX_BUF + 20), ==, 0);

    send_ns(s, 9, name, 1);
    qtest_writew(s, RX + AVAIL + 2, 6);
    qtest_memwrite(s, TX_BUF, msg, sizeof(msg));
    qtest_writew(s, TX + AVAIL + 2, 10);
    qtest_writel(s, KICK, 1 << 4);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 5);
    qtest_quit(s);
}

static void test_media_client(void)
{
    const char *name = "sk:md:audio:2";
    QTestState *s = init_board("");
    uint8_t reply[NS_LEN];

    init_audio(s);
    send_ns(s, 1, "rpmsg-sensor", 0);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 0);
    send_ns(s, 2, name, 0);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 1);
    g_assert_cmpuint(qtest_readl(s, RX + USED + 4), ==, 0);
    g_assert_cmpuint(qtest_readl(s, RX + USED + 8), ==, NS_LEN);
    qtest_memread(s, RX_BUF, reply, sizeof(reply));
    g_assert_cmpuint(ldl_le_p(reply + 4), ==, 53);
    g_assert_cmpuint(lduw_le_p(reply + 12), ==, NS_LEN - 16);
    g_assert_cmpmem(reply + 16, strlen(name) + 1, name, strlen(name) + 1);
    g_assert_cmpuint(ldl_le_p(reply), ==, ldl_le_p(reply + 48));
    g_assert_cmpuint(ldl_le_p(reply + 52), ==, 1); /* NS_DESTROY */
    qtest_writew(s, RX + AVAIL + 2, 2);
    send_ns(s, 3, name, 1); /* no reply to DESTROY */
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 1);
    /* A read-only descriptor cannot carry a name service response. */
    qtest_writew(s, RX + 12, 0);
    qtest_writel(s, RX_BUF, 0x12345678);
    send_ns(s, 4, name, 0);
    g_assert_cmphex(qtest_readl(s, RX_BUF), ==, 0x12345678);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 1);
    /* Recycle a writable descriptor. A fresh connection is refused too. */
    qtest_writew(s, RX + 12, 2);
    send_ns(s, 5, "s:md:audio:3", 0);
    g_assert_cmpuint(qtest_readw(s, RX + USED + 2), ==, 2);
    qtest_quit(s);
}

static void test_bt_observation(void)
{
    QTestState *s = init_board("");
    QDict *reply = qtest_qmp(s, "{'execute':'qom-get','arguments':"
                            "{'path':'/machine/btss',"
                            "'property':'pending-just-works-peer'}}");

    g_assert_cmpstr(qdict_get_str(reply, "return"), ==, "");
    qobject_unref(reply);
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
                      "{'path':'/machine/btss',"
                      "'property':'pending-just-works-peer','value':''}}");
    g_assert_true(qdict_haskey(reply, "error"));
    qobject_unref(reply);
    qtest_quit(s);
}

/*
 * PMU data bank 2 starts at board GPIO 98. The receiver's reset line
 * follows its supply. Neither signal is routed through the AP GPIO.
 */
static void check_receiver(QTestState *s, bool powered, int starts, int samples)
{
    QDict *reply = qtest_qmp(s, "{'execute':'qom-get','arguments':"
                             "{'path':'/machine','property':'sensor-status'}}");
    QDict *status = qdict_get_qdict(reply, "return");

    g_assert_cmpint(qdict_get_bool(status, "gnss_powered"), ==, powered);
    g_assert_cmpint(qdict_get_int(status, "gnss_starts"), ==, starts);
    g_assert_cmpint(qdict_get_int(status, "gnss_samples"), ==, samples);
    qobject_unref(reply);
}

#define SENS_SSP0 0x58009000
#define AP_GPIO0  0x40081000
#define GNSS_CS   (1u << 13)

static uint8_t gnss_byte(QTestState *s, uint8_t v)
{
    qtest_writel(s, SENS_SSP0 + 8, revbit8(v));
    return revbit8(qtest_readl(s, SENS_SSP0 + 8));
}

/*
 * Acquire, set the RX FIFO address and transfer size, then drain it.
 * Each opcode starts a new transaction on active-low GPIO 13.
 */
static void gnss_read(QTestState *s, uint32_t addr, char *buf, size_t len)
{
    uint8_t setup[8];

    stl_le_p(setup, addr);
    stl_le_p(setup + 4, len - 1);
    qtest_writel(s, AP_GPIO0 + 0xc, GNSS_CS);
    gnss_byte(s, 0x04);
    qtest_writel(s, AP_GPIO0, GNSS_CS);
    qtest_writel(s, AP_GPIO0 + 0xc, GNSS_CS);
    gnss_byte(s, 0x0a);
    for (size_t i = 0; i < sizeof(setup); i++) {
        gnss_byte(s, setup[i]);
    }
    qtest_writel(s, AP_GPIO0, GNSS_CS);
    qtest_writel(s, AP_GPIO0 + 0xc, GNSS_CS);
    gnss_byte(s, 0x81);
    for (size_t i = 0; i < len; i++) {
        buf[i] = gnss_byte(s, 0);
    }
    buf[len] = 0;
    qtest_writel(s, AP_GPIO0, GNSS_CS);
}

static uint32_t gnss_pending(QTestState *s)
{
    char available[5];

    gnss_read(s, 8, available, 4);
    return ldl_le_p(available);
}

static void check_navigation(const char *buf, size_t len)
{
    static const uint16_t ids[] = { 0x07d4, 0x07d7, 0x07d8, 0x1f40 };
    static const size_t sizes[] = { 8, 48, 36, 4 };
    const uint8_t *p = (const uint8_t *)strstr(buf, "$GNRMC,");
    const uint8_t *end = (const uint8_t *)buf + len;

    g_assert_nonnull(p);
    p = memchr(p, '\n', end - p);
    g_assert_nonnull(p);
    p++;
    for (size_t i = 0; i < ARRAY_SIZE(ids); i++) {
        uint8_t sum = 0;

        g_assert_cmpint(end - p, >=, sizes[i] + 9);
        g_assert_cmphex(lduw_le_p(p), ==, 0x2404);
        g_assert_cmphex(lduw_le_p(p + 2), ==, ids[i]);
        g_assert_cmpint(lduw_le_p(p + 4), ==, sizes[i]);
        if (!i) {
            g_assert_cmpint(ldl_le_p(p + 6), ==, 240);
            g_assert_cmpint(ldl_le_p(p + 10), ==, 350);
        }
        for (size_t j = 2; j < sizes[i] + 7; j++) {
            sum ^= p[j];
        }
        g_assert_cmphex(sum, ==, 0);
        p += sizes[i] + 9;
        g_assert_cmphex(lduw_le_p(p - 2), ==, 0x44aa);
    }
    g_assert_true(p == end);
}

static void test_gnss_power(void)
{
    const uint32_t data = 0x5000a008;
    const uint32_t bank = 0x33 << 18;
    static const char image[512] = "AG3335M_Vtest01,D,N";
    g_autofree char *flash = NULL;
    g_autofree char *drive = NULL;
    int fd = g_file_open_tmp("best1600-gnss-XXXXXX", &flash, NULL);
    QTestState *s;
    QDict *reply;
    char buf[640];
    uint32_t len;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(write(fd, image, sizeof(image)), ==, sizeof(image));
    close(fd);
    drive = g_strdup_printf("-drive if=none,id=bes-gnss,format=raw,"
                            "readonly=on,file=\"%s\"", flash);
    s = init_board(drive);

    qtest_writel(s, AP_GPIO0, GNSS_CS);
    qtest_writel(s, AP_GPIO0 + 4, GNSS_CS);
    qtest_writel(s, SENS_SSP0, 7 << 16);
    qtest_writel(s, SENS_SSP0 + 4, 0x82);
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
        "{'path':'/machine','property':'gnss-fix',"
        "'value':[-33868820,151209300,-9,680,2816]}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);

    check_receiver(s, false, 0, 0);
    qtest_writel(s, data - 4, 0);  /* PMU */
    qtest_writel(s, data, 0xa010 << 2); /* page 1 */
    qtest_writel(s, data, bank | (2 << 2)); /* adjacent pin */
    check_receiver(s, false, 0, 0);
    qtest_writel(s, data, bank | (1 << 2));
    check_receiver(s, true, 0, 0);
    qtest_clock_step(s, 700000000);
    check_receiver(s, true, 1, 0);
    gnss_read(s, 0x2000, buf, strlen("$PAIR011,1*00\r\n"));
    g_assert_true(g_str_has_prefix(buf, "$PAIR011,1*"));
    qtest_clock_step(s, 1000000000);
    check_receiver(s, true, 1, 1);
    len = gnss_pending(s);
    g_assert_cmpuint(len, <, sizeof(buf));
    g_assert_cmpuint(len, >, 400);
    gnss_read(s, 0x2000, buf, len);
    check_navigation(buf, len);
    g_assert_cmpuint(gnss_pending(s), ==, 0);
    g_assert_true(g_str_has_prefix(buf, "$GNGGA,"));
    g_assert_nonnull(strstr(buf, ",S,15112."));
    g_assert_nonnull(strstr(buf, ",E,1,08,0.9,-0.9,M"));

    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
        "{'path':'/machine','property':'gnss-fix','value':[]}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);
    qtest_clock_step(s, 1000000000);
    check_receiver(s, true, 1, 1);
    len = gnss_pending(s);
    g_assert_cmpuint(len, <, sizeof(buf));
    gnss_read(s, 0x2000, buf, len);
    g_assert_nonnull(strstr(buf, ",V,"));
    g_assert_true(strlen(buf) == len);
    g_assert_null(memchr(buf, 4, len));

    qtest_writel(s, data, bank);
    qtest_clock_step(s, 1000000000);
    check_receiver(s, false, 1, 1);
    qtest_writel(s, data, bank | (1 << 2));
    qtest_clock_step(s, 700000000);
    check_receiver(s, true, 2, 1);
    qtest_quit(s);
    unlink(flash);
}

#define SENS_SPILCD 0x5800a000
#define OPTICAL_CS (1u << 21)

static uint8_t optical_byte(QTestState *s, uint8_t value)
{
    qtest_writel(s, SENS_SPILCD + 8, value);
    return qtest_readl(s, SENS_SPILCD + 8);
}

static void optical_address(QTestState *s, uint16_t addr)
{
    qtest_writel(s, AP_GPIO0 + 0xc, OPTICAL_CS);
    optical_byte(s, 0xf0);
    optical_byte(s, addr >> 8);
    optical_byte(s, addr);
}

static void optical_write(QTestState *s, uint16_t addr, uint16_t value)
{
    optical_address(s, addr);
    optical_byte(s, 0);
    optical_byte(s, 2);
    optical_byte(s, value >> 8);
    optical_byte(s, value);
    qtest_writel(s, AP_GPIO0, OPTICAL_CS);
}

static uint32_t optical_read(QTestState *s, uint16_t addr, unsigned count)
{
    uint32_t value = 0;

    optical_address(s, addr);
    qtest_writel(s, AP_GPIO0, OPTICAL_CS);
    qtest_writel(s, AP_GPIO0 + 0xc, OPTICAL_CS);
    optical_byte(s, 0xf1);
    for (unsigned i = 0; i < count; i++) {
        value = (value << 8) | optical_byte(s, 0);
    }
    qtest_writel(s, AP_GPIO0, OPTICAL_CS);
    return value;
}

static void optical_enqueue(QTestState *s, unsigned count, int64_t first,
                            bool ok)
{
    QList *values = qlist_new();
    QDict *reply;

    for (unsigned i = 0; i < count; i++) {
        qlist_append_int(values, first + i);
    }
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
                      "{'path':'/machine/optical',"
                      "'property':'raw-samples','value':%p}}", values);
    g_assert_true(qdict_haskey(reply, ok ? "return" : "error"));
    qobject_unref(reply);
}

static void test_optical(void)
{
    QTestState *s = init_board("");
    QDict *reply, *status, *channel;
    QList *channels;

    qtest_writel(s, AP_GPIO0, OPTICAL_CS);
    qtest_writel(s, AP_GPIO0 + 4, OPTICAL_CS);
    qtest_writel(s, SENS_SPILCD, 0x70100);
    qtest_writel(s, SENS_SPILCD + 4, 2);

    g_assert_cmphex(optical_read(s, 0x36, 2), ==, 0xaa55);
    optical_write(s, 0x1ec, 0x55aa);
    g_assert_cmphex(optical_read(s, 0x1ec, 2), ==, 0x55aa);
    optical_write(s, 0x700, 0x30);
    g_assert_cmpint(optical_read(s, 0x718, 2), ==, 1);
    optical_enqueue(s, 1, 0, false);
    /* 32 kHz / 32 / 200, slot 5 RX0 then slot 4 RX1. */
    optical_write(s, 4, 31);
    optical_write(s, 0x100, 0x0405);
    optical_write(s, 0x102, 0x0008);
    optical_write(s, 0x108, 0x30);
    optical_write(s, 0x17a, 0xc748);
    optical_write(s, 0x196, 0xc744);
    optical_write(s, 0x504, 10); /* Interrupt power, not watermark. */
    optical_write(s, 0x00a, 2);
    optical_write(s, 0, 1);
    optical_enqueue(s, 0, 0, false);
    optical_enqueue(s, 2, UINT32_MAX, false);
    optical_enqueue(s, 1, 0x80123456, true);
    g_assert_cmphex(optical_read(s, 0x508, 2), ==, 0);
    optical_enqueue(s, 512, 0, false);
    g_assert_cmpuint(optical_read(s, 0x50a, 2), ==, 1);
    optical_enqueue(s, 1, UINT32_MAX, true);
    g_assert_cmphex(optical_read(s, 0x508, 2), ==, 0x20);
    optical_write(s, 0x508, 0x20);
    g_assert_cmphex(optical_read(s, 0x508, 2), ==, 0);
    g_assert_cmpuint(optical_read(s, 0x50a, 2), ==, 2);

    /* Partial reads do not drop, replay or pad the rest of a word. */
    g_assert_cmphex(optical_read(s, 0xaaaa, 1), ==, 0x80);
    g_assert_cmphex(optical_read(s, 0xaaaa, 3), ==, 0x123456);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, UINT32_MAX);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, 0);
    optical_enqueue(s, 512, 0, true);
    g_assert_cmpuint(optical_read(s, 0x50a, 2), ==, 512);
    optical_enqueue(s, 1, 0, false);
    optical_write(s, 0, 0);
    g_assert_cmpuint(optical_read(s, 0x508, 4), ==, 0);
    optical_enqueue(s, 1, 0, false);
    reply = qtest_qmp(s, "{'execute':'qom-get','arguments':"
                      "{'path':'/machine/optical','property':'status'}}");
    status = qdict_get_qdict(reply, "return");
    g_assert_false(qdict_get_bool(status, "enabled"));
    g_assert_cmpint(qdict_get_int(status, "slots"), ==, 0x30);
    g_assert_cmpint(qdict_get_int(status, "threshold"), ==, 2);
    channels = qdict_get_qlist(status, "channels");
    g_assert_cmpuint(qlist_size(channels), ==, 2);
    channel = qobject_to(QDict, qlist_pop(channels));
    g_assert_cmpint(qdict_get_int(channel, "slot"), ==, 5);
    g_assert_cmpint(qdict_get_int(channel, "rx"), ==, 0);
    g_assert_cmpint(qdict_get_int(channel, "divider"), ==, 6400);
    qobject_unref(channel);
    channel = qobject_to(QDict, qlist_peek(channels));
    g_assert_cmpint(qdict_get_int(channel, "slot"), ==, 4);
    g_assert_cmpint(qdict_get_int(channel, "rx"), ==, 1);
    g_assert_cmpint(qdict_get_int(status, "submitted"), ==, 514);
    g_assert_cmpint(qdict_get_int(status, "read_bytes"), ==, 8);
    g_assert_cmpint(qdict_get_int(status, "discarded_bytes"), ==, 2048);
    qobject_unref(reply);
    qtest_quit(s);
}

static void test_optical_signal(void)
{
    QTestState *s = init_board("");
    QDict *reply, *status;

    qtest_writel(s, AP_GPIO0, OPTICAL_CS);
    qtest_writel(s, AP_GPIO0 + 4, OPTICAL_CS);
    qtest_writel(s, SENS_SPILCD, 0x70100);
    qtest_writel(s, SENS_SPILCD + 4, 2);
    optical_write(s, 4, 31);
    optical_write(s, 0x100, 0x0405);
    optical_write(s, 0x102, 0x0008);
    optical_write(s, 0x108, 0x30);
    optical_write(s, 0x17a, 0x6348); /* 10 Hz */
    optical_write(s, 0x196, 0xc744); /* 5 Hz */
    optical_write(s, 0x00a, 3);
    qtest_qmp_assert_success(s,
        "{'execute':'qom-set','arguments':{'path':'/machine/optical',"
        "'property':'signal','value':{'rate':10,'samples':[1,2,3]}}}");
    qtest_clock_step(s, 300000000);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 0);
    optical_write(s, 0, 1);
    optical_enqueue(s, 1, 1, false);
    qtest_clock_step(s, 99999999);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 0);
    qtest_clock_step(s, 1);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 1);
    g_assert_cmpint(optical_read(s, 0x508, 2), ==, 0);

    /* Malformed replacement leaves the active source and phase intact. */
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
                      "{'path':'/machine/optical','property':'signal',"
                      "'value':{'rate':1,'samples':[1,16777216]}}}");
    g_assert_true(qdict_haskey(reply, "error"));
    qobject_unref(reply);
    qtest_clock_step(s, 100000000);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 3);
    g_assert_cmphex(optical_read(s, 0x508, 2), ==, 0x20);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, 0x88000002);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, 0xa0000003);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, 0x88000003);

    /* Keep converter running, select only the slow channel. */
    optical_write(s, 0x108, 0x20);
    qtest_clock_step(s, 199999999);
    qtest_qmp_assert_success(s,
        "{'execute':'qom-set','arguments':{'path':'/machine/optical',"
        "'property':'signal','value':{'rate':10,'samples':[8,9,10]}}}");
    qtest_clock_step(s, 1);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 1);
    g_assert_cmphex(optical_read(s, 0xaaaa, 4), ==, 0xa0000008);
    optical_write(s, 0, 0);
    qtest_clock_step(s, 500000000);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 0);

    /* Leave only one word free for a simultaneous pair. */
    optical_write(s, 0x108, 0x30);
    optical_write(s, 0x17a, 0xc748);
    optical_write(s, 0, 1);
    qtest_clock_step(s, 200000000);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 2);
    optical_read(s, 0xaaaa, 4);
    for (unsigned i = 0; i < 256; i++) {
        qtest_clock_step(s, 200000000);
    }
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 511);
    reply = qtest_qmp(s, "{'execute':'qom-get','arguments':"
                      "{'path':'/machine/optical','property':'status'}}");
    status = qdict_get_qdict(reply, "return");
    g_assert_cmpint(qdict_get_int(status, "overruns"), ==, 2);
    g_assert_cmpint(qdict_get_int(status, "signal_samples"), ==, 3);
    g_assert_cmpint(qdict_get_int(status, "signal_rate"), ==, 10);
    qobject_unref(reply);
    qtest_qmp_assert_success(s,
        "{'execute':'qom-set','arguments':{'path':'/machine/optical',"
        "'property':'signal','value':{'clear':true}}}");
    optical_enqueue(s, 1, 1, true);
    optical_write(s, 0, 0);
    optical_write(s, 0, 1);
    qtest_clock_step(s, 400000000);
    g_assert_cmpint(optical_read(s, 0x50a, 2), ==, 0);
    qtest_quit(s);
}

/* BEST1600 AP ISPI, PMU CS0, bank 0. */
#define AP_ISPI_DATA 0x5000a008
#define AP_USB 0x50100000

static void pmu_write(QTestState *s, unsigned reg, uint16_t val)
{
    qtest_writel(s, AP_ISPI_DATA, (reg << 18) | (val << 2));
}

static uint16_t charger_status(QTestState *s)
{
    qtest_writel(s, AP_ISPI_DATA, (1u << 26) | (0x5e << 18));
    return qtest_readl(s, AP_ISPI_DATA) >> 2;
}

#define AP_GPIO1  0x50011000
#define OTS_CLK   (1u << 8)
#define OTS_CS    (1u << 9)
#define OTS_DATA  (1u << 10)
#define OTS_IRQ   (1u << 17)

/* HX3507D: clock a command, then turn SDIO around for reads. */
static uint8_t crown_access(QTestState *s, uint8_t command, uint8_t data)
{
    unsigned value = (command << 8) | data;
    uint8_t result = 0;

    qtest_writel(s, AP_GPIO1 + 4, OTS_CLK | OTS_CS | OTS_DATA);
    qtest_writel(s, AP_GPIO1, OTS_CS);
    qtest_writel(s, AP_GPIO1 + 0xc, OTS_CS);
    for (int i = 15; i >= 0; i--) {
        if (i >= 8 || (command & 0x80)) {
            qtest_writel(s, AP_GPIO1 + ((value >> i) & 1 ? 0 : 0xc),
                         OTS_DATA);
        } else if (i == 7) {
            qtest_writel(s, AP_GPIO1 + 0x10, OTS_DATA);
        }
        qtest_writel(s, AP_GPIO1, OTS_CLK);
        result = result << 1 | !!(qtest_readl(s, AP_GPIO1 + 0x50) & OTS_DATA);
        qtest_writel(s, AP_GPIO1 + 0xc, OTS_CLK);
    }
    qtest_writel(s, AP_GPIO1, OTS_CS);
    return result;
}

static void turn_wheel(QTestState *s, const char *direction)
{
    qtest_qmp_assert_success(s,
        "{'execute':'input-send-event','arguments':{'events':["
        "{'type':'btn','data':{'button':%s,'down':true}},"
        "{'type':'btn','data':{'button':%s,'down':false}}]}}",
        direction, direction);
}

static void test_crown(void)
{
    QTestState *s = init_profile("o63", "");

    g_assert_cmphex(crown_access(s, 0, 0), ==, 0x35);
    g_assert_cmphex(crown_access(s, 1, 0), ==, 2);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(crown_access(s, 2, 0), ==, 0);
    crown_access(s, 0x83, 0x1d);
    g_assert_cmphex(qtest_readl(s, AP_GPIO0 + 0x50) & OTS_IRQ, ==, OTS_IRQ);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(qtest_readl(s, AP_GPIO0 + 0x50) & OTS_IRQ, ==, 0);
    g_assert_cmphex(crown_access(s, 2, 0), ==, 0x80);
    g_assert_cmphex(qtest_readl(s, AP_GPIO0 + 0x50) & OTS_IRQ, ==, OTS_IRQ);
    g_assert_cmphex(crown_access(s, 7, 0), ==, 0x10);
    g_assert_cmphex(crown_access(s, 9, 0), ==, 0);
    turn_wheel(s, "wheel-up");
    g_assert_cmphex(crown_access(s, 2, 0), ==, 0x80);
    g_assert_cmphex(crown_access(s, 7, 0), ==, 0xf0);
    g_assert_cmphex(crown_access(s, 9, 0), ==, 0xff);
    g_assert_cmphex(crown_access(s, 2, 0), ==, 0);
    qtest_quit(s);
}

#define SENS_I2C 0x58004000

static uint8_t i2c_read_byte(QTestState *s, uint32_t base, uint8_t reg)
{
    qtest_writel(s, base + 0x10, reg);
    qtest_writel(s, base + 0x10, 0x700); /* restart, read, stop */
    return qtest_readl(s, base + 0x10);
}

static void i2c_write_byte(QTestState *s, uint32_t base, uint8_t reg,
                           uint8_t value)
{
    qtest_writel(s, base + 0x10, reg);
    qtest_writel(s, base + 0x10, value | 0x200);
}

static void test_pat9126(void)
{
    QTestState *s = init_profile("n62s", "");
    const uint32_t bus = SENS_I2C + 0x4000;

    qtest_writel(s, bus + 4, 0x75);
    qtest_writel(s, bus + 0x6c, 1);
    g_assert_cmphex(i2c_read_byte(s, bus, 0), ==, 0x31);
    turn_wheel(s, "wheel-up");
    g_assert_cmphex(i2c_read_byte(s, bus, 2), ==, 0);
    i2c_write_byte(s, bus, 6, 0x17);
    turn_wheel(s, "wheel-up");
    g_assert_cmphex(qtest_readl(s, AP_GPIO0 + 0x50) & 2, ==, 0);
    g_assert_cmphex(i2c_read_byte(s, bus, 2), ==, 0x80);
    g_assert_cmphex(qtest_readl(s, AP_GPIO0 + 0x50) & 2, ==, 2);
    g_assert_cmphex(i2c_read_byte(s, bus, 3), ==, 0x10);
    g_assert_cmphex(i2c_read_byte(s, bus, 4), ==, 0);
    g_assert_cmphex(i2c_read_byte(s, bus, 0x12), ==, 0);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(i2c_read_byte(s, bus, 2), ==, 0x80);
    g_assert_cmphex(i2c_read_byte(s, bus, 3), ==, 0xf0);
    g_assert_cmphex(i2c_read_byte(s, bus, 0x12), ==, 0xf0);
    i2c_write_byte(s, bus, 6, 0x1f);
    turn_wheel(s, "wheel-down");
    g_assert_cmphex(i2c_read_byte(s, bus, 2), ==, 0);
    qtest_quit(s);
}

static void test_da9168(void)
{
    QTestState *s = init_profile("o63", "");

    qtest_writel(s, SENS_I2C + 4, 0x68);
    qtest_writel(s, SENS_I2C + 0x6c, 1);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 0x42), ==, 0xe7);
    i2c_write_byte(s, SENS_I2C, 0x42, 0);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 0x42), ==, 0xe7);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 0), ==, 3);
    i2c_write_byte(s, SENS_I2C, 0x16, 4);
    qtest_qom_set_bool(s, "/machine", "battery-charging", true);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 0), ==, 11);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 3), ==, 0);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 8);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 0);
    qtest_qom_set_bool(s, "/machine", "battery-charging", true);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 0);
    i2c_write_byte(s, SENS_I2C, 0x16, 5);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 3), ==, 4);
    i2c_write_byte(s, SENS_I2C, 0x15, 8);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 3), ==, 0);
    i2c_write_byte(s, SENS_I2C, 0x15, 0);
    i2c_write_byte(s, SENS_I2C, 0x0f, 0x80);
    qtest_qom_set_bool(s, "/machine", "battery-charging", false);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 3), ==, 0);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 8);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 8);
    i2c_write_byte(s, SENS_I2C, 5, 8);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 5), ==, 0);
    i2c_write_byte(s, SENS_I2C, 0x12, 1);
    g_assert_cmphex(i2c_read_byte(s, SENS_I2C, 0x16), ==, 0x0e);
    qtest_quit(s);
}

static void test_charge_only(void)
{
    QTestState *s = init_board("");

    /* No edge on enabling detection while the cable is already present. */
    qtest_qom_set_bool(s, "/machine", "battery-charging", true);
    pmu_write(s, 0x05, 0x0708);
    g_assert_cmphex(charger_status(s), ==, 4);
    qtest_qom_set_bool(s, "/machine", "battery-charging", false);
    g_assert_cmphex(charger_status(s), ==, 2);
    pmu_write(s, 0x05, 0x1f08);
    g_assert_cmphex(charger_status(s), ==, 0x12);

    /* Raw events survive a second edge and clear independently. */
    qtest_qom_set_bool(s, "/machine", "battery-charging", true);
    g_assert_cmphex(charger_status(s), ==, 0x1f);
    pmu_write(s, 0x5e, 2);
    g_assert_cmphex(charger_status(s), ==, 0x0d);
    pmu_write(s, 0x5e, 0x0d);
    qtest_qom_set_bool(s, "/machine", "battery-charging", true);
    g_assert_cmphex(charger_status(s), ==, 4);

    /* A power supply allows local core reset but sends no USB packets. */
    qtest_writel(s, AP_USB + 0x800, 7);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x800), ==, 7);
    qtest_writel(s, AP_USB + 0x10, 1);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x10), ==, 0x80000000);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x800), ==, 0);
    qtest_writel(s, AP_USB + 0x14, UINT32_MAX);
    qtest_writel(s, AP_USB + 0x908, UINT32_MAX);
    qtest_writel(s, AP_USB + 0xb28, UINT32_MAX);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x14), ==, 0);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x908), ==, 0);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0xb28), ==, 0);
    qtest_qom_set_bool(s, "/machine", "battery-charging", false);
    g_assert_cmphex(charger_status(s), ==, 0x12);
    /* In device mode global NAK requests complete without a data host. */
    qtest_writel(s, AP_USB + 0x804, 0x280);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x804), ==, 0x0c);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x14), ==, 0xc0);
    qtest_writel(s, AP_USB + 0x10, 0x30);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x10), ==, 0x80000000);
    qtest_writel(s, AP_USB + 0x804, 0x100);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x14), ==, 0x80);
    qtest_writel(s, AP_USB + 0x804, 0x400);
    g_assert_cmphex(qtest_readl(s, AP_USB + 0x14), ==, 0);
    pmu_write(s, 0x5e, 0x12);
    g_assert_cmphex(charger_status(s), ==, 0);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("miwear")) {
        qtest_add_func("/best1600/power/da9168", test_da9168);
        qtest_add_func("/best1600/power/charger", test_charge_only);
        qtest_add_func("/best1600/sensor/pat9126", test_pat9126);
        qtest_add_func("/best1600/sensor/crown", test_crown);
        qtest_add_func("/best1600/sensor/optical", test_optical);
        qtest_add_func("/best1600/sensor/optical-clock",
                       test_optical_signal);
        qtest_add_func("/best1600/gnss/power", test_gnss_power);
        qtest_add_func("/best1600/audio/filesystem", test_audio_fs);
        qtest_add_func("/best1600/audio/media-client", test_media_client);
        qtest_add_func("/best1600/bt/observation", test_bt_observation);
    }
    return g_test_run();
}
