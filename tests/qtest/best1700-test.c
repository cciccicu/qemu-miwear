/*
 * QTests for BES BEST1700 board profiles and display wiring.
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qobject/qdict.h"
#include "libqtest.h"

#define LCDC_QOM_ID_PATH    "/machine/peripheral/best1700-lcdc"
#define DSI_QOM_ID_PATH     "/machine/peripheral/best1700-dsi"
#define BTHROM_QOM_ID_PATH  "/machine/peripheral/best1700-bthrom"
#define LCDC_QOM_TYPE       "bes.lcdc"
#define DSI_QOM_TYPE        "best1700.dsi"
#define BTHROM_QOM_TYPE     "best1700.bthrom"
#define DSI_BASE            0x401D0000
#define DSI_IRQ             0x10
#define DSI_TX_CTRL         0x14
#define DSI_TX_HDR          0x18
#define DSI_IRQ_RX_DONE     (1u << 19)
#define DSI_IRQ_RX_COUNT    0x1F00u
#define I2C0_BASE           0x40006000
#define I2C3_BASE           0x40076000
#define I2C_TAR             0x04
#define I2C_DATA_CMD        0x10
#define I2C_ENABLE          0x6C
#define I2C_CMD_READ        (1u << 8)
#define I2C_CMD_STOP        (1u << 9)
#define LCDC_BASE           0x401C0000
#define LCDC_SPU_CTRL       0x280
#define LCDC_SPU_CMD        0x284
#define LCDC_FRAME_START    0x224
#define ISPI_BASE           0x4000A000
#define ISPI_CTRL           0x04
#define ISPI_DATA           0x08

static uint32_t qtest_qom_get_uint32(QTestState *qts, const char *path,
                                     const char *property)
{
    QDict *response = qtest_qmp(qts,
        "{ 'execute': 'qom-get', 'arguments': "
        "{ 'path': %s, 'property': %s } }", path, property);

    g_assert_nonnull(response);
    g_assert_true(qdict_haskey(response, "return"));
    uint32_t value = qdict_get_uint(response, "return");

    qobject_unref(response);
    return value;
}

static char *qom_find_child_path(QTestState *qts, const char *child_type)
{
    static const char *const parent_paths[] = {
        "/machine/peripheral",
        "/machine/unattached",
    };
    g_autofree char *expected_type = g_strdup_printf("child<%s>", child_type);
    char *match = NULL;

    for (size_t i = 0; i < G_N_ELEMENTS(parent_paths); i++) {
        QDict *response = qtest_qmp(qts,
            "{ 'execute': 'qom-list', 'arguments': { 'path': %s } }",
            parent_paths[i]);
        QList *properties;
        QListEntry *entry;

        if (!response) {
            continue;
        }
        if (!qdict_haskey(response, "return")) {
            qobject_unref(response);
            continue;
        }
        properties = qobject_to(QList, qdict_get(response, "return"));
        QLIST_FOREACH_ENTRY(properties, entry) {
            QDict *property = qobject_to(QDict, qlist_entry_obj(entry));

            if (g_strcmp0(qdict_get_str(property, "type"), expected_type) == 0) {
                g_assert_null(match);
                match = g_strdup_printf("%s/%s", parent_paths[i],
                                        qdict_get_str(property, "name"));
            }
        }
        qobject_unref(response);
    }

    g_assert_nonnull(match);
    return match;
}

static QTestState *start_best1700(const char *profile)
{
    g_autofree char *id = g_ascii_strup(profile, -1);
    g_autofree char *name = g_strconcat(id, "_TEST_KERNEL", NULL);
    const char *kernel = g_getenv(name);

    if (!kernel || !kernel[0]) {
        g_test_skip_printf("%s is not set", name);
        return NULL;
    }
    if (!strcmp(profile, "p62lte")) {
        const char *nor = g_getenv("P62LTE_TEST_MODEM_NOR");

        if (!nor || !nor[0]) {
            g_test_skip("P62LTE_TEST_MODEM_NOR is not set");
            return NULL;
        }
        return qtest_initf("-M miwear,profile=%s,modem-nor=\"%s\" -kernel \"%s\"",
                           profile, nor, kernel);
    }
    return qtest_initf("-M miwear,profile=%s -kernel \"%s\"", profile, kernel);
}

static void assert_geometry(QTestState *qts, const char *lcdc_path,
                            uint32_t width, uint32_t height,
                            uint32_t x_offset, uint32_t y_offset)
{
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-width"), ==, width);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-height"), ==, height);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-x-offset"), ==, x_offset);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-y-offset"), ==, y_offset);
}

static void assert_zero_panel_id_does_not_answer(QTestState *qts,
                                                  const char *dsi_path)
{
    uint32_t irq;

    g_assert_cmpuint(qtest_qom_get_uint32(qts, dsi_path, "panel-id"),
                     ==, 0);

    /* Follow the firmware's DCS 0x04 read sequence; an unknown ID stays quiet. */
    qtest_writel(qts, DSI_BASE + DSI_IRQ, DSI_IRQ_RX_DONE);
    qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000337);
    qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, (1u << 16) | 0x0005);
    qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000406);
    qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, (1u << 16) | 0xE106);

    irq = qtest_readl(qts, DSI_BASE + DSI_IRQ);
    g_assert_cmphex(irq & DSI_IRQ_RX_DONE, ==, 0);
    g_assert_cmphex(irq & DSI_IRQ_RX_COUNT, ==, 0);
}

static uint32_t test_ldl_le(const char *p)
{
    const uint8_t *b = (const uint8_t *)p;

    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static uint32_t expected_bth_rom_rev(void)
{
    const char *kernel = g_getenv("Q64GL_TEST_KERNEL");
    g_autofree char *dir = NULL;
    g_autofree char *sensor = NULL;
    g_autofree char *image = NULL;
    gsize len = 0;
    uint32_t target;

    g_assert_nonnull(kernel);
    dir = g_path_get_dirname(kernel);
    sensor = g_build_filename(dir, "vela_sensor.bin", NULL);
    g_assert_true(g_file_get_contents(sensor, &image, &len, NULL));
    g_assert_cmpuint(len, >=, 0x838);
    g_assert_cmphex(test_ldl_le(image + 0x830), ==, 0xF000F85F);
    target = test_ldl_le(image + 0x834) & ~1u;
    switch (target) {
    case 0x03003044:
        return 1;
    case 0x030031d4:
        return 2;
    case 0x03002fe0:
        return 3;
    default:
        g_assert_cmphex(target, ==, 0x03003044);
        return 0;
    }
}

static void assert_bth_rom_matches_firmware(QTestState *qts)
{
    g_autofree char *path = qom_find_child_path(qts, BTHROM_QOM_TYPE);
    uint32_t expected = expected_bth_rom_rev();

    g_assert_cmpstr(path, ==, BTHROM_QOM_ID_PATH);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, path, "rom-rev"), ==, expected);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, path, "unmapped-veneers"),
                     ==, 0);
}

static void test_q64gl_preview_geometry_wxn_panel(void)
{
    QTestState *qts = start_best1700("q64gl");
    char *lcdc_path;
    char *dsi_path;

    if (!qts) {
        return;
    }

    lcdc_path = qom_find_child_path(qts, LCDC_QOM_TYPE);
    dsi_path = qom_find_child_path(qts, DSI_QOM_TYPE);
    g_assert_cmpstr(lcdc_path, ==, LCDC_QOM_ID_PATH);
    g_assert_cmpstr(dsi_path, ==, DSI_QOM_ID_PATH);
    assert_geometry(qts, lcdc_path, 408, 480, 0, 0);
    assert_bth_rom_matches_firmware(qts);
    /* Q64GL panel probe: panel.ic.RM6D031_WXN reads DA/DB/DC = 54/01/10. */
    g_assert_cmphex(qtest_qom_get_uint32(qts, dsi_path, "panel-id"),
                    ==, 0x100154);
    const uint8_t id[] = { 0x54, 0x01, 0x10 };
    for (unsigned i = 0; i < G_N_ELEMENTS(id); ++i) {
        qtest_writel(qts, DSI_BASE + DSI_IRQ, DSI_IRQ_RX_DONE);
        qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000137);
        qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, 0x0005E104);
        qtest_writel(qts, DSI_BASE + DSI_TX_HDR, ((0xDA + i) << 8) | 0x06);
        qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, 0x0005E106);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, 0);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, 0x21);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, id[i]);
    }
    g_free(lcdc_path);
    g_free(dsi_path);
    qtest_quit(qts);
}

static void test_q64gl_keys_start_released(void)
{
    QTestState *qts = start_best1700("q64gl");
    char *keys_path;
    QDict *response;

    if (!qts) {
        return;
    }
    keys_path = qom_find_child_path(qts, "gpio-keys");
    response = qtest_qmp(qts,
        "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
        "'property': 'active-low' } }", keys_path);
    g_assert_true(qdict_haskey(response, "return"));
    /* Q64GL wires only the crown key (PMU GPIO 114, HOME). */
    g_assert_cmpuint(qdict_get_uint(response, "return"), ==, 1);
    qobject_unref(response);
    g_free(keys_path);
    qtest_quit(qts);
}

static void test_q64gl_raydium_firmware_version(void)
{
    QTestState *qts = start_best1700("q64gl");
    uint32_t version = 0;

    if (!qts) {
        return;
    }

    qtest_writel(qts, I2C0_BASE + I2C_ENABLE, 1);
    qtest_writel(qts, I2C0_BASE + I2C_TAR, 0x39);
    qtest_writel(qts, I2C0_BASE + I2C_DATA_CMD, 0x06 | I2C_CMD_STOP);
    for (unsigned i = 0; i < 4; ++i) {
        qtest_writel(qts, I2C0_BASE + I2C_DATA_CMD,
                     I2C_CMD_READ | (i == 3 ? I2C_CMD_STOP : 0));
    }
    for (unsigned i = 0; i < 4; ++i) {
        version |= (qtest_readl(qts, I2C0_BASE + I2C_DATA_CMD) & 0xFF) << (8 * i);
    }
    g_assert_cmphex(version, ==, 0x070E4100);
    qtest_quit(qts);
}

static uint32_t q64gl_ispi_read_pmu(QTestState *qts, uint16_t reg)
{
    uint32_t cmd = ((uint32_t)(reg & 0x3FF) << 18) | 0x10000000u;

    qtest_writel(qts, ISPI_BASE + ISPI_CTRL, 0);
    qtest_writel(qts, ISPI_BASE + ISPI_DATA, cmd);
    return (qtest_readl(qts, ISPI_BASE + ISPI_DATA) >> 2) & 0xFFFF;
}

static void test_q64gl_gpadc_board_wiring(void)
{
    QTestState *qts = start_best1700("q64gl");

    if (!qts) {
        return;
    }

    g_assert_cmphex(q64gl_ispi_read_pmu(qts, 0x50), ==, 0xFF);
    /* q64gl wiring: ch2/ch3/ch5 = 250 mV -> 5303, ch6 = 800 mV -> 15968 */
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x58), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x59), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x5B), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x5C), ==, 15968);
    qtest_quit(qts);
}

static uint32_t qmp_screendump_nonblack(QTestState *qts, const char *path)
{
    QDict *response = qtest_qmp(qts,
        "{ 'execute': 'screendump', 'arguments': { 'filename': %s } }",
        path);
    g_autofree char *data = NULL;
    gsize len = 0;
    char *p;
    uint32_t nonblack = 0;

    g_assert_nonnull(response);
    g_assert_true(qdict_haskey(response, "return"));
    qobject_unref(response);

    g_assert_true(g_file_get_contents(path, &data, &len, NULL));
    p = memchr(data, '\n', len);
    g_assert_nonnull(p);
    p = memchr(p + 1, '\n', (char *)data + len - (p + 1));
    g_assert_nonnull(p);
    p = memchr(p + 1, '\n', (char *)data + len - (p + 1));
    g_assert_nonnull(p);
    p++;
    g_assert_cmpuint((char *)data + len - p, ==, 408 * 480 * 3);
    for (unsigned i = 0; i < 408 * 480; ++i) {
        if (p[i * 3] || p[i * 3 + 1] || p[i * 3 + 2]) {
            nonblack++;
        }
    }
    return nonblack;
}

static void test_best1700_lcdc_black_frame_clears(void)
{
    QTestState *qts = start_best1700("q64gl");
    g_autofree char *tmpdir = NULL;
    g_autofree char *shot1 = NULL;
    g_autofree char *shot2 = NULL;
    const uint64_t fb = 0x20200000;
    const uint32_t w = 408, h = 480;
    const size_t pixels = (size_t)w * h;
    const size_t bytes = pixels * 4;
    g_autofree uint32_t *frame = NULL;

    if (!qts) {
        return;
    }

    tmpdir = g_dir_make_tmp("mirage-lcdc-XXXXXX", NULL);
    g_assert_nonnull(tmpdir);
    shot1 = g_build_filename(tmpdir, "lit.ppm", NULL);
    shot2 = g_build_filename(tmpdir, "black.ppm", NULL);

    /* Wake the panel and turn the display on through the SPU command port. */
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CMD, 0x02001100);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CTRL, 1);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CMD, 0x02002900);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CTRL, 1);

    frame = g_new(uint32_t, pixels);
    for (unsigned i = 0; i < pixels; ++i) {
        frame[i] = 0xFFFF0000;  /* opaque red */
    }
    qtest_memwrite(qts, fb, frame, bytes);

    qtest_writel(qts, LCDC_BASE + 0x118, w | (h << 16));
    qtest_writel(qts, LCDC_BASE + 0x124, 0);
    qtest_writel(qts, LCDC_BASE + 0x264, (4u << 8) | 1u);
    qtest_writel(qts, LCDC_BASE + 0x0F4, fb);
    qtest_writel(qts, LCDC_BASE + 0x0FC, w * 4);
    qtest_writel(qts, LCDC_BASE + 0x100, 0);
    qtest_writel(qts, LCDC_BASE + 0x104, w | (h << 16));
    qtest_writel(qts, LCDC_BASE + LCDC_FRAME_START, 1);
    g_assert_cmpuint(qmp_screendump_nonblack(qts, shot1), >, 0);

    /* A later all-black frame must clear the panel, not retain stale GRAM. */
    qtest_clock_step(qts, 10 * 1000 * 1000);
    qtest_memset(qts, fb, 0, bytes);
    qtest_writel(qts, LCDC_BASE + LCDC_FRAME_START, 1);
    g_assert_cmpuint(qmp_screendump_nonblack(qts, shot2), ==, 0);

    unlink(shot1);
    unlink(shot2);
    rmdir(tmpdir);
    qtest_quit(qts);
}

static void test_q63_geometry_and_zero_panel_id(void)
{
    QTestState *qts = start_best1700("q63");
    char *lcdc_path;
    char *dsi_path;

    if (!qts) {
        return;
    }

    lcdc_path = qom_find_child_path(qts, LCDC_QOM_TYPE);
    dsi_path = qom_find_child_path(qts, DSI_QOM_TYPE);
    g_assert_cmpstr(lcdc_path, ==, LCDC_QOM_ID_PATH);
    g_assert_cmpstr(dsi_path, ==, DSI_QOM_ID_PATH);
    assert_geometry(qts, lcdc_path, 466, 466, 0, 0);
    assert_zero_panel_id_does_not_answer(qts, dsi_path);
    g_free(lcdc_path);
    g_free(dsi_path);
    qtest_quit(qts);
}

static uint8_t q63_cw2215_read_register(QTestState *qts, uint8_t reg)
{
    qtest_writel(qts, I2C3_BASE + I2C_ENABLE, 1);
    qtest_writel(qts, I2C3_BASE + I2C_TAR, 0x64);
    qtest_writel(qts, I2C3_BASE + I2C_DATA_CMD, reg | I2C_CMD_STOP);
    qtest_writel(qts, I2C3_BASE + I2C_DATA_CMD,
                 I2C_CMD_READ | I2C_CMD_STOP);
    return qtest_readl(qts, I2C3_BASE + I2C_DATA_CMD) & 0xFF;
}

static void test_q63_cw2215_default_state(void)
{
    QTestState *qts = start_best1700("q63");

    if (!qts) {
        return;
    }

    /* These values are the existing cw2215.c reset/read semantics. */
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x00), ==, 0xA0);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x08), ==, 0x00);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x0B), ==, 0x80);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0xA7), ==, 0x0C);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0xAB), ==, 0x10);
    qtest_quit(qts);
}

#define BTH_I2C1 0x50007000
#define BTH_I2C3 0x5000a000

static uint8_t i2c_read_reg(QTestState *s, uint32_t bus, uint8_t reg)
{
    qtest_writel(s, bus + I2C_DATA_CMD, reg);
    qtest_writel(s, bus + I2C_DATA_CMD, 0x400 | I2C_CMD_READ | I2C_CMD_STOP);
    return qtest_readl(s, bus + I2C_DATA_CMD);
}

static void test_bth_haptic(const void *data)
{
    QTestState *s = start_best1700(data);
    QDict *reply, *out;

    if (!s) {
        return;
    }
    qtest_writel(s, BTH_I2C1 + I2C_ENABLE, 1);
    qtest_writel(s, BTH_I2C1 + I2C_TAR, 0x58);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C1, 0x64), ==, 0x80);
    /* Starting an empty wave must never count as a vibration. */
    qtest_writel(s, BTH_I2C1 + I2C_DATA_CMD, 0x0a);
    qtest_writel(s, BTH_I2C1 + I2C_DATA_CMD, 1 | I2C_CMD_STOP);
    qtest_writel(s, BTH_I2C1 + I2C_DATA_CMD, 0x09);
    qtest_writel(s, BTH_I2C1 + I2C_DATA_CMD, 1 | I2C_CMD_STOP);
    reply = qtest_qmp(s, "{'execute':'qom-get','arguments':"
                      "{'path':'/machine','property':'haptic-status'}}");
    out = qdict_get_qdict(reply, "return");
    g_assert_cmpint(qdict_get_int(out, "haptic_errors"), ==, 1);
    g_assert_cmpint(qdict_get_int(out, "haptic_effects"), ==, 0);
    qobject_unref(reply);
    qtest_quit(s);
}

static void test_q63_haptic_supply(void)
{
    QTestState *s = start_best1700("q63");
    const uint32_t bus = 0x40007000;

    if (!s) {
        return;
    }
    qtest_writel(s, bus + I2C_ENABLE, 1);
    qtest_writel(s, bus + I2C_TAR, 0x6b);
    g_assert_cmphex(i2c_read_reg(s, bus, 0), ==, 0x89);
    qtest_writel(s, bus + I2C_DATA_CMD, 5);
    qtest_writel(s, bus + I2C_DATA_CMD, 3 | I2C_CMD_STOP);
    g_assert_cmphex(i2c_read_reg(s, bus, 2), ==, 4);
    qtest_qmp_assert_success(s,
        "{'execute':'qom-set','arguments':{'path':'/machine',"
        "'property':'battery-level','value':0}}");
    /* Old sample at 80% (4220 mV) remains until the next measurement. */
    g_assert_cmphex(i2c_read_reg(s, bus, 0x58), ==, 0x50);
    g_assert_cmphex(i2c_read_reg(s, bus, 0x59), ==, 0x46);
    qtest_writel(s, bus + I2C_DATA_CMD, 5);
    qtest_writel(s, bus + I2C_DATA_CMD, 3 | I2C_CMD_STOP);
    g_assert_cmphex(i2c_read_reg(s, bus, 0x58), ==, 0x40);
    g_assert_cmphex(i2c_read_reg(s, bus, 0x59), ==, 0x60);
    qtest_quit(s);
}

static void test_q63_crown(void)
{
    QTestState *s = start_best1700("q63");
    const uint32_t gpio1 = 0x40089000, irq = 1u << (45 - 32);

    if (!s) {
        return;
    }
    qtest_writel(s, BTH_I2C3 + I2C_ENABLE, 1);
    qtest_writel(s, BTH_I2C3 + I2C_TAR, 0x32);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 0), ==, 0x35);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 1), ==, 0x22);
    qtest_writel(s, BTH_I2C3 + I2C_DATA_CMD, 3);
    qtest_writel(s, BTH_I2C3 + I2C_DATA_CMD, 0x1d | I2C_CMD_STOP);
    g_assert_cmphex(qtest_readl(s, gpio1 + 0x50) & irq, ==, irq);
    qtest_qmp_assert_success(s,
        "{'execute':'input-send-event','arguments':{'events':["
        "{'type':'btn','data':{'button':'wheel-down','down':true}},"
        "{'type':'btn','data':{'button':'wheel-down','down':false}}]}}");
    g_assert_cmphex(qtest_readl(s, gpio1 + 0x50) & irq, ==, 0);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 2), ==, 0x80);
    g_assert_cmphex(qtest_readl(s, gpio1 + 0x50) & irq, ==, irq);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 7), ==, 0xf0);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 9), ==, 0xff);
    g_assert_cmphex(i2c_read_reg(s, BTH_I2C3, 2), ==, 0);
    qtest_quit(s);
}

static void test_q63_gnss_dma(void)
{
    QTestState *s = start_best1700("q63");
    const uint32_t port = 0x50071000;
    const uint32_t gpio2 = 0x4008a000;
    const uint32_t reset = 1u << (94 - 64);
    const uint32_t chan = 0x50170100;
    const uint32_t ram = 0x23094000;
    const char startup[] = "$PAIR011,1*27\r\n";
    uint8_t bytes[sizeof(startup) - 1];

    if (!s) {
        return;
    }

    /* UART2 with the same BTH DMAC request (14) as the receiver. */
    qtest_writel(s, port + 0x30, 0x301);
    qtest_writel(s, port + 0x2c, 0x70);
    qtest_writel(s, port + 0x48, 3);
    qtest_writel(s, chan - 0xd0, 9);
    qtest_writel(s, chan, port);
    qtest_writel(s, chan + 4, ram);
    qtest_writel(s, chan + 12, 0x88020000 | sizeof(bytes));
    qtest_writel(s, chan + 16, 0xd01d);

    qtest_writel(s, gpio2 + 4, reset);
    qtest_writel(s, gpio2, reset);
    qtest_writel(s, ISPI_BASE + ISPI_CTRL, 3 << 7);
    qtest_writel(s, ISPI_BASE + ISPI_DATA, (0x26 << 18) | (0x20 << 2));
    qtest_clock_step(s, 1000000000);
    g_assert_cmphex(qtest_readl(s, ram), ==, 0);
    qtest_writel(s, ISPI_BASE + ISPI_DATA, (0x26 << 18) | (0x24 << 2));
    qtest_clock_step(s, 700000000);
    qtest_clock_step(s, 1000000);
    qtest_memread(s, ram, bytes, sizeof(bytes));
    g_assert_cmpmem(bytes, sizeof(bytes), startup, sizeof(startup) - 1);
    g_assert_cmphex(qtest_readl(s, chan + 16) & 1, ==, 0);
    qtest_quit(s);
}

/* Return the last word received during a single BTH chip selection. */
static uint16_t optical_xfer(QTestState *s, uint32_t gpio, uint32_t cs,
                             uint32_t spi, const uint8_t *tx, size_t len)
{
    uint16_t rx = 0;

    qtest_writel(s, gpio + 0xc, cs);
    for (size_t i = 0; i < len; i++) {
        qtest_writel(s, spi + 8, tx[i]);
        rx = rx << 8 | (uint8_t)qtest_readl(s, spi + 8);
    }
    qtest_writel(s, gpio, cs);
    return rx;
}

static void test_bth_optical(const void *data)
{
    const char *profile = data;
    bool small = !strcmp(profile, "q63");
    uint32_t gpio = small ? 0x40089000 : 0x40081000;
    uint32_t cs = 1u << (small ? 25 : 21);
    uint32_t spi = small ? 0x50010000 : 0x50011000;
    uint32_t irq = 1u << (small ? 17 : 24);
    const uint8_t addr[] = { 0xf0, 0, 0x36 };
    const uint8_t read[] = { 0xf1, 0, 0 };
    const uint8_t watermark[] = { 0xf0, 0, 0xa, 0, 2, 0, 1 };
    const uint8_t start[] = { 0xf0, 0, 0, 0, 2, 0, 1 };
    const uint8_t ack[] = { 0xf0, 5, 8, 0, 2, 0, 0x20 };
    QTestState *s = start_best1700(profile);
    QDict *reply;

    if (!s) {
        return;
    }
    qtest_writel(s, gpio, cs);
    qtest_writel(s, gpio + 4, cs);
    qtest_writel(s, spi, 0x70100);
    qtest_writel(s, spi + 4, 2);
    optical_xfer(s, gpio, cs, spi, addr, sizeof(addr));
    g_assert_cmphex(optical_xfer(s, gpio, cs, spi, read, sizeof(read)),
                    ==, 0xaa55);
    optical_xfer(s, gpio, cs, spi, watermark, sizeof(watermark));
    optical_xfer(s, gpio, cs, spi, start, sizeof(start));
    g_assert_cmphex(qtest_readl(s, 0x4008a050) & irq, ==, 0);
    reply = qtest_qmp(s, "{'execute':'qom-set','arguments':"
                      "{'path':'/machine/optical',"
                      "'property':'raw-samples','value':[1]}}");
    g_assert_true(qdict_haskey(reply, "return"));
    qobject_unref(reply);
    g_assert_cmphex(qtest_readl(s, 0x4008a050) & irq, ==, irq);
    optical_xfer(s, gpio, cs, spi, ack, sizeof(ack));
    g_assert_cmphex(qtest_readl(s, 0x4008a050) & irq, ==, 0);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/best1700/q64gl/preview-geometry-wxn-panel",
                   test_q64gl_preview_geometry_wxn_panel);
    qtest_add_func("/best1700/q64gl/keys-start-released",
                   test_q64gl_keys_start_released);
    qtest_add_func("/best1700/q64gl/raydium-firmware-version",
                   test_q64gl_raydium_firmware_version);
    qtest_add_func("/best1700/q64gl/gpadc-board-wiring",
                   test_q64gl_gpadc_board_wiring);
    qtest_add_func("/best1700/lcdc/black-frame-clears",
                   test_best1700_lcdc_black_frame_clears);
    qtest_add_data_func("/best1700/p62/haptic", "p62",
                        test_bth_haptic);
    qtest_add_data_func("/best1700/p62lte/haptic", "p62lte",
                        test_bth_haptic);
    qtest_add_data_func("/best1700/p62/optical", "p62",
                        test_bth_optical);
    qtest_add_data_func("/best1700/p62lte/optical", "p62lte",
                        test_bth_optical);
    qtest_add_data_func("/best1700/q63/optical", "q63",
                        test_bth_optical);
    qtest_add_func("/best1700/q63/haptic-supply", test_q63_haptic_supply);
    qtest_add_func("/best1700/q63/crown", test_q63_crown);
    qtest_add_func("/best1700/q63/gnss-dma", test_q63_gnss_dma);
    qtest_add_func("/best1700/q63/geometry-and-zero-panel-id",
                   test_q63_geometry_and_zero_panel_id);
    qtest_add_func("/best1700/q63/cw2215-default-state",
                   test_q63_cw2215_default_state);
    return g_test_run();
}
