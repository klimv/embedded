/*
 * [Logic] Звідки беремо час. Основне джерело - DS1307 на модулі Tiny RTC.
 * Якщо він не відповідає або час у ньому втрачено, переходимо на внутрішній
 * годинник ESP32 (і позначаємо такий час зірочкою в лозі). Коли DS1307
 * знову з'являється, повертаємось на нього.
 */
#include "time_source.h"
#include <string.h>
#include <sys/time.h>
#include "config.h"
#include "log_entry.h"
#include "log_format.h"
#include "../periph/ds1307.h"
#include "../periph/i2c_bus.h"

namespace time_source {

namespace {
constexpr int TM_YEAR_BASE = 1900;
constexpr int MONTHS = 12;
bool s_rtc_ok = false;   // DS1307 відповідає. false -> не смітимо retry-логами щотіку

// DS1307 "зник": раз на тік - одна тиха перевірка ACK, без retry.
bool rtc_available() {
    if (s_rtc_ok) return true;
    bool lost = false;
    if (i2c_bus::probe(cfg::I2C_ADDR_DS1307) && ds1307::init(lost) == ESP_OK && !lost) {
        s_rtc_ok = true;
        APP_LOGI("DS1307 знову доступний - повертаємось на апаратний RTC");
    }
    return s_rtc_ok;
}

void set_system_time(const struct tm& t) {
    struct tm copy = t;
    copy.tm_isdst = 0;
    const timeval tv{mktime(&copy), 0};   // TZ=UTC0 -> mktime == timegm
    settimeofday(&tv, nullptr);
}

// Час збірки прошивки (__DATE__ "Dec  3 2026", __TIME__ "21:52:49") - fallback.
struct tm build_time() {
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char mon[4] = {};
    int day = 1, year = cfg::RTC_YEAR_MIN, hh = 0, mm = 0, ss = 0;
    sscanf(__DATE__, "%3s %d %d", mon, &day, &year);
    sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss);
    const char* p = strstr(months, mon);
    struct tm t = {};
    t.tm_year = year - TM_YEAR_BASE;
    t.tm_mon  = p ? static_cast<int>((p - months) / 3) : 0;
    t.tm_mday = day;
    t.tm_hour = hh; t.tm_min = mm; t.tm_sec = ss;
    mktime(&t);   // нормалізувати й обчислити tm_wday
    return t;
}
} // namespace

bool is_valid(const struct tm& t) {
    const int year = t.tm_year + TM_YEAR_BASE;
    return year >= cfg::RTC_YEAR_MIN && year <= cfg::RTC_YEAR_MAX &&
           t.tm_mon >= 0 && t.tm_mon < MONTHS && t.tm_mday >= 1 && t.tm_mday <= 31 &&
           t.tm_hour >= 0 && t.tm_hour <= 23 && t.tm_min >= 0 && t.tm_min <= 59 &&
           t.tm_sec >= 0 && t.tm_sec <= 59;
}

void init() {
    setenv("TZ", "UTC0", 1);   // RTC зберігає локальний час; без перерахунку поясів
    tzset();

    bool lost = false;
    struct tm t = {};
    if (ds1307::init(lost) == ESP_OK) {
        s_rtc_ok = true;
        if (!lost && ds1307::get_time(t) == ESP_OK && is_valid(t)) {
            set_system_time(t);
            APP_LOGI("Time source: DS1307  %04d-%02d-%02d %02d:%02d:%02d",
                     t.tm_year + TM_YEAR_BASE, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
            return;
        }
        t = build_time();
        APP_LOGW("DS1307 time invalid (CH / рік поза %u..%u) -> встановлено час збірки. "
                 "Уточніть командою: time YYYY-MM-DD HH:MM:SS", cfg::RTC_YEAR_MIN, cfg::RTC_YEAR_MAX);
        ds1307::set_time(t);
        set_system_time(t);
        return;
    }
    t = build_time();
    set_system_time(t);
    APP_LOGW("DS1307 недоступний -> fallback на внутрішній RTC ESP32 (час збірки). "
             "У лозі такі мітки позначені '*'");
}

time_t now(uint8_t& flags) {
    struct tm t = {};
    if (rtc_available()) {
        if (ds1307::get_time(t) != ESP_OK) {
            s_rtc_ok = false;
            APP_LOGE("DS1307 read failed -> fallback на внутрішній RTC ESP32");
        }
    }
    if (s_rtc_ok && is_valid(t)) {
        set_system_time(t);                  // тримаємо fallback синхронним
        flags |= LF_TIME_RTC | LF_TIME_OK;
        t.tm_isdst = 0;
        return mktime(&t);
    }
    const time_t ts = time(nullptr);         // fallback: внутрішній годинник
    struct tm st;
    gmtime_r(&ts, &st);
    if (is_valid(st)) flags |= LF_TIME_OK;
    return ts;
}

esp_err_t set(const struct tm& t) {
    if (!is_valid(t)) return ESP_ERR_INVALID_ARG;
    struct tm n = t;
    n.tm_isdst = 0;
    mktime(&n);                              // обчислити день тижня
    set_system_time(n);
    const bool present = s_rtc_ok || i2c_bus::probe(cfg::I2C_ADDR_DS1307);
    const esp_err_t err = present ? ds1307::set_time(n) : ESP_ERR_INVALID_STATE;
    if (err == ESP_OK) s_rtc_ok = true;      // CH скинуто, маркер записано -> RTC знову основне джерело
    if (err != ESP_OK) APP_LOGW("DS1307 недоступний - час встановлено лише у внутрішній RTC");
    return ESP_OK;
}

} // namespace time_source
