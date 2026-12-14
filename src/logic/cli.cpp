/*
 * [Logic] Командний рядок через UART: читаємо символи по одному, збираємо рядок
 * до Enter, а потім розбираємо команду (help, status, time, tset і т.д.).
 *
 * Захист від некоректного вводу:
 *  - рядок довший за CMD_BUF_LEN відкидається повністю (не обрізається!);
 *  - символи, які не друкуються, ігноруються;
 *  - числа читаються через strtol/strtof з перевіркою кінця рядка, NaN/Inf і діапазону;
 *  - на невідому команду виводимо підказку, а логування йде далі.
 */
#include "cli.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "log_format.h"
#include "settings.h"
#include "time_source.h"
#include "app.h"
#include "../periph/light_sensor.h"
#include "../reliability/perf.h"
#include "../reliability/watchdog.h"

namespace cli {

namespace {
constexpr char  ASCII_BS  = 0x08;
constexpr char  ASCII_DEL = 0x7F;
constexpr int   TM_YEAR_BASE = 1900;
constexpr int   DATETIME_FIELDS = 6;

// Стан двоточкового калібрування LDR.
bool  s_cal_have_p1 = false;
float s_cal_lux1 = 0.0f, s_cal_r1 = 0.0f;

bool parse_float(const char* s, float& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    errno = 0;
    const float v = strtof(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !isfinite(v)) return false;
    out = v;
    return true;
}

bool parse_u32(const char* s, uint32_t& out) {
    if (!s || !*s || *s == '-') return false;
    char* end = nullptr;
    errno = 0;
    const unsigned long v = strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v > UINT32_MAX) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

void reply_set(esp_err_t err, const char* what) {
    if (err == ESP_OK) logx::raw("OK: %s saved to NVS", what);
    else               logx::raw("ERR: %s out of range (see 'help')", what);
}

void print_help() {
    logx::raw("--- Commands -------------------------------------------");
    logx::raw("help                      this list");
    logx::raw("status                    state, counters, settings");
    logx::raw("stats                     exec time (us), CPU load, stacks, heap");
    logx::raw("scan                      I2C bus scan");
    logx::raw("time YYYY-MM-DD HH:MM:SS  set DS1307 + system clock");
    logx::raw("interval <%lu..%lu>       sampling period, ms",
              (unsigned long)cfg::SAMPLE_PERIOD_MIN_MS, (unsigned long)cfg::SAMPLE_PERIOD_MAX_MS);
    logx::raw("tset <%.0f..%.0f>             PI setpoint, C", cfg::T_SET_MIN_C, cfg::T_SET_MAX_C);
    logx::raw("kp <0..%.0f> | ki <0..%.0f>     PI gains", cfg::KP_MAX, cfg::KI_MAX);
    logx::raw("ldr                       raw ADC mV / R / lux");
    logx::raw("cal <lux>                 LDR 2-point calibration (run twice)");
    logx::raw("errclr                    reset error counter (= short button press)");
    logx::raw("defaults                  restore default settings");
    logx::raw("wdt                       WDT test: hang task -> reboot (= long press)");
}

void cmd_time(char* args) {
    int y, mo, d, h, mi, s;
    char tail = 0;
    if (!args || sscanf(args, "%d-%d-%d %d:%d:%d%c", &y, &mo, &d, &h, &mi, &s, &tail) != DATETIME_FIELDS) {
        logx::raw("ERR: format is: time 2026-12-15 10:30:00");
        return;
    }
    struct tm t = {};
    t.tm_year = y - TM_YEAR_BASE; t.tm_mon = mo - 1; t.tm_mday = d;
    t.tm_hour = h; t.tm_min = mi; t.tm_sec = s;
    if (time_source::set(t) == ESP_OK) logx::raw("OK: time set");
    else                               logx::raw("ERR: invalid date/time (year %u..%u)",
                                                 cfg::RTC_YEAR_MIN, cfg::RTC_YEAR_MAX);
}

void cmd_ldr() {
    const settings::Settings st = settings::get();
    light_sensor::Reading r{};
    if (light_sensor::read(st.ldr_r10, st.ldr_gamma, r) != ESP_OK) { logx::raw("ERR: ADC"); return; }
    logx::raw("LDR: %lu mV  R=%.0f Ohm  lux=%.1f  (R10=%.0f gamma=%.3f)",
              (unsigned long)r.mv, r.r_ohm, r.lux, st.ldr_r10, st.ldr_gamma);
}

void cmd_cal(const char* arg) {
    float lux = 0.0f;
    if (!parse_float(arg, lux) || lux <= 0.0f || lux > cfg::LUX_MAX) {
        logx::raw("ERR: cal <lux>, lux in (0..%.0f]", cfg::LUX_MAX);
        return;
    }
    const settings::Settings st = settings::get();
    light_sensor::Reading r{};
    if (light_sensor::read(st.ldr_r10, st.ldr_gamma, r) != ESP_OK || !isfinite(r.r_ohm) || r.r_ohm <= 0.0f) {
        logx::raw("ERR: LDR reading invalid (dark/short?)");
        return;
    }
    if (!s_cal_have_p1) {
        s_cal_lux1 = lux; s_cal_r1 = r.r_ohm; s_cal_have_p1 = true;
        logx::raw("CAL point 1: %.1f lux -> R=%.0f Ohm. Змініть освітлення і введіть 'cal <lux2>'", lux, r.r_ohm);
        return;
    }
    s_cal_have_p1 = false;
    float r10 = 0.0f, gamma = 0.0f;
    const esp_err_t err = light_sensor::calibrate_2pt(s_cal_lux1, s_cal_r1, lux, r.r_ohm, r10, gamma);
    if (err != ESP_OK) {
        logx::raw("ERR: calibration failed (%s) - точки мають відрізнятись по освітленості", esp_err_to_name(err));
        return;
    }
    logx::raw("CAL point 2: %.1f lux -> R=%.0f Ohm  => R10=%.0f Ohm gamma=%.3f", lux, r.r_ohm, r10, gamma);
    reply_set(settings::set_ldr(r10, gamma), "LDR calibration");
}
} // namespace

void Parser::feed(char c) {
    if (c == '\r' || c == '\n') {
        if (overflow_) {
            logx::raw("ERR: line too long (max %u chars) - ignored", cfg::CMD_BUF_LEN - 1);
        } else if (len_ > 0) {
            buf_[len_] = '\0';
            execute(buf_);
        }
        len_ = 0;
        overflow_ = false;
        return;
    }
    if (c == ASCII_BS || c == ASCII_DEL) { if (len_ > 0) --len_; return; }
    if (!isprint(static_cast<unsigned char>(c))) return;     // сміття / керуючі символи
    if (len_ >= cfg::CMD_BUF_LEN - 1) { overflow_ = true; return; }
    buf_[len_++] = c;
}

void Parser::execute(char* line) {
    // Розбити на "команда" + "аргументи" (без strtok - він не реентерабельний)
    while (*line == ' ') ++line;
    char* args = strchr(line, ' ');
    if (args) { *args++ = '\0'; while (*args == ' ') ++args; }
    for (char* p = line; *p; ++p) *p = static_cast<char>(tolower(static_cast<unsigned char>(*p)));

    float f = 0.0f;
    uint32_t u = 0;

    if      (!strcmp(line, "help") || !strcmp(line, "?")) print_help();
    else if (!strcmp(line, "status"))   app::print_status();
    else if (!strcmp(line, "stats"))    { perf::print_report(); app::print_tasks(); }
    else if (!strcmp(line, "scan"))     app::request_scan();
    else if (!strcmp(line, "time"))     cmd_time(args);
    else if (!strcmp(line, "ldr"))      cmd_ldr();
    else if (!strcmp(line, "cal"))      cmd_cal(args);
    else if (!strcmp(line, "errclr"))   app::clear_errors();
    else if (!strcmp(line, "defaults")) { settings::restore_defaults();
                                          app::apply_interval(settings::get().interval_ms);
                                          logx::raw("OK: defaults restored"); }
    else if (!strcmp(line, "wdt"))      watchdog::hang_test("CLI command");
    else if (!strcmp(line, "interval")) {
        if (!parse_u32(args, u)) { logx::raw("ERR: interval <ms>"); return; }
        const esp_err_t err = settings::set_interval_ms(u);
        if (err == ESP_OK) app::apply_interval(u);
        reply_set(err, "interval");
    }
    else if (!strcmp(line, "tset")) {
        if (!parse_float(args, f)) { logx::raw("ERR: tset <C>"); return; }
        reply_set(settings::set_t_set(f), "T_set");
    }
    else if (!strcmp(line, "kp")) {
        if (!parse_float(args, f)) { logx::raw("ERR: kp <value>"); return; }
        reply_set(settings::set_kp(f), "Kp");
    }
    else if (!strcmp(line, "ki")) {
        if (!parse_float(args, f)) { logx::raw("ERR: ki <value>"); return; }
        reply_set(settings::set_ki(f), "Ki");
    }
    else logx::raw("ERR: unknown command '%s' - type 'help'", line);
}

} // namespace cli
