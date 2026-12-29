/*
 * BES PMU calendar, shared by the M33 and M55 ISPI front ends.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bcd.h"
#include "qemu/log.h"
#include "hw/rtc/bes_rtc.h"
#include "system/rtc.h"

/*
 * The watch writes UTC, then applies its own timezone for display. The
 * calendar runs on QEMU's RTC clock, even when the application CPU sleeps.
 */
uint16_t bes_rtc_read(time_t delta, unsigned reg)
{
    struct tm tm;

    qemu_get_timedate(&tm, delta);
    switch (reg) {
    case BES_RTC_MIN_SEC:
        return (to_bcd(tm.tm_min) << 8) | to_bcd(tm.tm_sec);
    case BES_RTC_HOURS:
        return to_bcd(tm.tm_hour);
    case BES_RTC_DATE:
        return ((tm.tm_wday + 1) << 13) |
               (to_bcd(tm.tm_mon + 1) << 8) | to_bcd(tm.tm_mday);
    case BES_RTC_YEARS:
        return to_bcd((tm.tm_year + 1900) % 100);
    default:
        g_assert_not_reached();
    }
}

static bool valid_bcd(uint8_t value)
{
    return (value & 15) < 10 && (value >> 4) < 10;
}

void bes_rtc_load(time_t *delta, const uint16_t *bank)
{
    uint8_t sec = bank[BES_RTC_LOAD_MIN_SEC] & 0x7f;
    uint8_t min = (bank[BES_RTC_LOAD_MIN_SEC] >> 8) & 0x7f;
    uint8_t hour = bank[BES_RTC_LOAD_HOURS] & 0x3f;
    uint8_t day = bank[BES_RTC_LOAD_DATE] & 0x3f;
    uint8_t month = (bank[BES_RTC_LOAD_DATE] >> 8) & 0x1f;
    uint8_t year = bank[BES_RTC_LOAD_YEARS];
    struct tm tm = {
        .tm_year = 100 + from_bcd(year),
        .tm_mon = from_bcd(month) - 1,
        .tm_mday = from_bcd(day),
        .tm_hour = from_bcd(hour),
        .tm_min = from_bcd(min),
        .tm_sec = from_bcd(sec),
    };

    if (!valid_bcd(year) || !valid_bcd(month) || !valid_bcd(day) ||
        !valid_bcd(hour) || !valid_bcd(min) || !valid_bcd(sec) ||
        !g_date_valid_dmy(tm.tm_mday, tm.tm_mon + 1, tm.tm_year + 1900) ||
        tm.tm_hour >= 24 || tm.tm_min >= 60 || tm.tm_sec >= 60) {
        qemu_log_mask(LOG_GUEST_ERROR, "bes.rtc: invalid calendar load\n");
        return;
    }
    *delta = qemu_timedate_diff(&tm);
}
