/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_RTC_BES_RTC_H
#define HW_RTC_BES_RTC_H

/* Offsets within the PMU's calendar register bank. */
enum {
    BES_RTC_LOAD_MIN_SEC,
    BES_RTC_LOAD_HOURS,
    BES_RTC_LOAD_DATE,
    BES_RTC_LOAD_YEARS,
    BES_RTC_MIN_SEC,
    BES_RTC_HOURS,
    BES_RTC_DATE,
    BES_RTC_YEARS,
};

uint16_t bes_rtc_read(time_t delta, unsigned reg);
void bes_rtc_load(time_t *delta, const uint16_t *bank);

#endif
