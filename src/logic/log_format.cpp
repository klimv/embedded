/*
 * [Logic] Вивід у UART. Усі задачі друкують тільки через ці функції, а вони
 * беруть mutex, тому рядки від різних задач не перемішуються.
 * Тут же перетворюємо LogEntry у рядок виду
 * "[HH:MM:SS] T:23.4 H:48.0% P:1013.2 LUX:450 ERR:0 FAN:35%".
 */
#include "log_format.h"
#include <stdarg.h>
#include <freertos/semphr.h>
#include "config.h"

namespace logx {

namespace {
SemaphoreHandle_t s_mtx = nullptr;

const char* level_tag(Level l) {
    switch (l) {
        case Level::INFO:  return "[INFO] ";
        case Level::WARN:  return "[WARN] ";
        case Level::ERROR: return "[ERROR] ";
    }
    return "";
}

void lock()   { if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY); }
void unlock() { if (s_mtx) xSemaphoreGive(s_mtx); }

// snprintf повертає "скільки хотів записати" - обмежуємо реальним розміром.
size_t clamp_len(int n, size_t cap) {
    if (n < 0) return 0;
    return (static_cast<size_t>(n) >= cap) ? cap - 1 : static_cast<size_t>(n);
}
} // namespace

void init() {
    if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
}

void printf(Level lvl, const char* fmt, ...) {
    char buf[cfg::LOG_LINE_LEN];
    size_t n = clamp_len(snprintf(buf, sizeof(buf), "%s", level_tag(lvl)), sizeof(buf));
    va_list ap;
    va_start(ap, fmt);
    n += clamp_len(vsnprintf(buf + n, sizeof(buf) - n, fmt, ap), sizeof(buf) - n);
    va_end(ap);
    write_line(buf, n);
}

void raw(const char* fmt, ...) {
    char buf[cfg::LOG_LINE_LEN];
    va_list ap;
    va_start(ap, fmt);
    const size_t n = clamp_len(vsnprintf(buf, sizeof(buf), fmt, ap), sizeof(buf));
    va_end(ap);
    write_line(buf, n);
}

void write_line(const char* line, size_t len) {
    lock();
    Serial.write(reinterpret_cast<const uint8_t*>(line), len);
    Serial.write("\r\n");
    unlock();
}

const char* state_name(SystemState s) {
    switch (s) {
        case SystemState::INIT:      return "INIT";
        case SystemState::RUN:       return "RUN";
        case SystemState::I2C_ERROR: return "I2C_ERROR";
        case SystemState::RECOVERY:  return "RECOVERY";
    }
    return "?";
}

size_t format_entry(const LogEntry& e, char* buf, size_t len) {
    struct tm t;
    gmtime_r(&e.ts, &t);   // ts зберігає локальний час RTC як "UTC"

    size_t n = clamp_len(snprintf(buf, len, "[%02d:%02d:%02d]%s",
                                  t.tm_hour, t.tm_min, t.tm_sec,
                                  (e.flags & LF_TIME_RTC) ? "" : "*"), len);

    // Кожне поле: значення або "ERR", якщо не пройшло перевірку діапазону.
    auto field = [&](bool ok, const char* okfmt, float v, const char* name) {
        if (n >= len - 1) return;
        const int w = ok ? snprintf(buf + n, len - n, okfmt, v)
                         : snprintf(buf + n, len - n, " %s:ERR", name);
        n += clamp_len(w, len - n);
    };
    field(e.flags & LF_TEMP_OK,  " T:%.1f",  e.temp,  "T");
    field(e.flags & LF_HUM_OK,   " H:%.1f%%", e.hum,  "H");
    field(e.flags & LF_PRESS_OK, " P:%.1f",  e.press, "P");
    field(e.flags & LF_LUX_OK,   " LUX:%.0f", e.lux,  "LUX");

    if (n < len - 1) {
        n += clamp_len(snprintf(buf + n, len - n, " ERR:%lu FAN:%u%%",
                                static_cast<unsigned long>(e.err_cnt), e.duty_pct), len - n);
    }
    if (e.state != SystemState::RUN && n < len - 1) {
        n += clamp_len(snprintf(buf + n, len - n, " [%s]", state_name(e.state)), len - n);
    }
    return n;
}

} // namespace logx
