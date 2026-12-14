/*
 * [Reliability] Простий профайлер: заміряє, скільки мікросекунд виконуються важливі
 * ділянки коду (min/avg/max), і оцінює завантаження процесора.
 * Результат виводить команда stats.
 */
#include "perf.h"
#include <esp_timer.h>
#include <freertos/task.h>
#include "config.h"
#include "../logic/log_format.h"

namespace perf {

namespace {
struct Stat {
    uint32_t min;
    uint32_t max;
    uint32_t last;
    uint64_t sum;
    uint32_t n;
};

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
Stat     s_stat[SLOT_COUNT] = {};
uint64_t s_busy_us   = 0;
int64_t  s_window_t0 = 0;
constexpr float PCT = 100.0f;
constexpr size_t RUNTIME_STATS_BUF = 1024;

const char* slot_name(uint8_t s) {
    static const char* const names[SLOT_COUNT] = {
        "timer ISR", "timer period", "sample total", "BME280 read", "log format+tx", "PI step"};
    return (s < SLOT_COUNT) ? names[s] : "?";
}
} // namespace

void IRAM_ATTR record_isr(Slot s, uint32_t us) {
    if (s >= SLOT_COUNT) return;
    portENTER_CRITICAL_SAFE(&s_mux);
    Stat& st = s_stat[s];
    if (st.n == 0 || us < st.min) st.min = us;
    if (us > st.max) st.max = us;
    st.last = us;
    st.sum += us;
    if (st.n < UINT32_MAX) ++st.n;   // насичення лічильника
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void add_busy(uint32_t us) {
    portENTER_CRITICAL(&s_mux);
    s_busy_us += us;
    portEXIT_CRITICAL(&s_mux);
}

Scope::Scope(Slot s) : slot_(s), t0_(esp_timer_get_time()) {}
Scope::~Scope() {
    const uint32_t dt = static_cast<uint32_t>(esp_timer_get_time() - t0_);
    record(slot_, dt);
    add_busy(dt);
}

void print_report() {
    Stat snap[SLOT_COUNT];
    uint64_t busy;
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    memcpy(snap, s_stat, sizeof(snap));
    busy = s_busy_us;
    s_busy_us = 0;
    const int64_t window = now - s_window_t0;
    s_window_t0 = now;
    portEXIT_CRITICAL(&s_mux);

    logx::raw("--- Execution time, us ---------------------------------");
    logx::raw("%-14s %8s %8s %8s %8s %8s", "section", "n", "min", "avg", "max", "last");
    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
        const Stat& st = snap[i];
        const uint32_t avg = st.n ? static_cast<uint32_t>(st.sum / st.n) : 0;
        logx::raw("%-14s %8lu %8lu %8lu %8lu %8lu", slot_name(i),
                  (unsigned long)st.n, (unsigned long)st.min, (unsigned long)avg,
                  (unsigned long)st.max, (unsigned long)st.last);
    }
    const float load = (window > 0) ? PCT * static_cast<float>(busy) / static_cast<float>(window) : 0.0f;
    logx::raw("App CPU load (core 1, measured sections): %.3f %% over %.1f s",
              load, static_cast<float>(window) / (cfg::US_PER_MS * cfg::MS_PER_S));

#if (configGENERATE_RUN_TIME_STATS == 1) && (configUSE_STATS_FORMATTING_FUNCTIONS == 1)
    static char rts[RUNTIME_STATS_BUF];
    vTaskGetRunTimeStats(rts);
    logx::raw("--- vTaskGetRunTimeStats (task / abs / %%) ---");
    logx::write_line(rts, strnlen(rts, sizeof(rts)));
#else
    logx::raw("(vTaskGetRunTimeStats недоступний у цій збірці FreeRTOS - "
              "показано навантаження за виміряними ділянками)");
#endif
}

} // namespace perf
