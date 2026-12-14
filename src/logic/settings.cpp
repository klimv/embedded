/*
 * [Logic] Налаштування (інтервал, уставка, Kp/Ki, калібрування LDR).
 * Зберігаються у флеш-пам'яті через Preferences (NVS), тому переживають
 * перезавантаження. Кожне значення перевіряється на діапазон, а при старті,
 * якщо в пам'яті щось дивне, беремо значення за замовчуванням.
 */
#include "settings.h"
#include <Preferences.h>
#include <math.h>
#include <freertos/semphr.h>
#include "config.h"
#include "log_format.h"

namespace settings {

namespace {
SemaphoreHandle_t s_mtx = nullptr;
Settings          s_cur{};

constexpr float LDR_R10_MIN = 100.0f,  LDR_R10_MAX = 1000000.0f;
constexpr float GAMMA_MIN   = 0.1f,    GAMMA_MAX   = 2.0f;

// Ключі NVS (до 15 символів)
constexpr const char* K_INTERVAL = "interval";
constexpr const char* K_TSET     = "t_set";
constexpr const char* K_KP       = "kp";
constexpr const char* K_KI       = "ki";
constexpr const char* K_R10      = "ldr_r10";
constexpr const char* K_GAMMA    = "ldr_gamma";

Settings defaults() {
    return Settings{cfg::SAMPLE_PERIOD_MS, cfg::T_SET_DEFAULT_C, cfg::KP_DEFAULT,
                    cfg::KI_DEFAULT, cfg::LDR_R10_OHM, cfg::LDR_GAMMA};
}

bool in_range(float v, float lo, float hi) { return isfinite(v) && v >= lo && v <= hi; }

bool valid_interval(uint32_t v) { return v >= cfg::SAMPLE_PERIOD_MIN_MS && v <= cfg::SAMPLE_PERIOD_MAX_MS; }
bool valid_t_set(float v)       { return in_range(v, cfg::T_SET_MIN_C, cfg::T_SET_MAX_C); }
bool valid_kp(float v)          { return in_range(v, 0.0f, cfg::KP_MAX); }
bool valid_ki(float v)          { return in_range(v, 0.0f, cfg::KI_MAX); }
bool valid_r10(float v)         { return in_range(v, LDR_R10_MIN, LDR_R10_MAX); }
bool valid_gamma(float v)       { return in_range(v, GAMMA_MIN, GAMMA_MAX); }

void save(const Settings& s) {
    Preferences p;
    if (!p.begin(cfg::NVS_NAMESPACE, false)) { APP_LOGE("NVS open failed"); return; }
    p.putUInt(K_INTERVAL, s.interval_ms);
    p.putFloat(K_TSET, s.t_set);
    p.putFloat(K_KP, s.kp);
    p.putFloat(K_KI, s.ki);
    p.putFloat(K_R10, s.ldr_r10);
    p.putFloat(K_GAMMA, s.ldr_gamma);
    p.end();
}

// Змінити одне поле під mutex і зберегти.
template <typename Fn>
void update(Fn&& fn) {
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    fn(s_cur);
    const Settings copy = s_cur;
    xSemaphoreGive(s_mtx);
    save(copy);   // запис у flash - поза mutex
}
} // namespace

void init() {
    s_mtx = xSemaphoreCreateMutex();
    const Settings d = defaults();
    Settings s = d;

    Preferences p;
    if (p.begin(cfg::NVS_NAMESPACE, true)) {
        s.interval_ms = p.getUInt(K_INTERVAL, d.interval_ms);
        s.t_set       = p.getFloat(K_TSET, d.t_set);
        s.kp          = p.getFloat(K_KP, d.kp);
        s.ki          = p.getFloat(K_KI, d.ki);
        s.ldr_r10     = p.getFloat(K_R10, d.ldr_r10);
        s.ldr_gamma   = p.getFloat(K_GAMMA, d.ldr_gamma);
        p.end();
    }
    // Захист від пошкодженого/старого NVS: кожне поле перевіряється окремо
    if (!valid_interval(s.interval_ms)) s.interval_ms = d.interval_ms;
    if (!valid_t_set(s.t_set))          s.t_set = d.t_set;
    if (!valid_kp(s.kp))                s.kp = d.kp;
    if (!valid_ki(s.ki))                s.ki = d.ki;
    if (!valid_r10(s.ldr_r10) || !valid_gamma(s.ldr_gamma)) {
        s.ldr_r10 = d.ldr_r10;
        s.ldr_gamma = d.ldr_gamma;
    }
    s_cur = s;
    APP_LOGI("Settings: interval=%lu ms, T_set=%.1f C, Kp=%.2f, Ki=%.3f, LDR R10=%.0f Ohm gamma=%.3f",
             (unsigned long)s.interval_ms, s.t_set, s.kp, s.ki, s.ldr_r10, s.ldr_gamma);
}

Settings get() {
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    const Settings copy = s_cur;
    xSemaphoreGive(s_mtx);
    return copy;
}

esp_err_t set_interval_ms(uint32_t v) {
    if (!valid_interval(v)) return ESP_ERR_INVALID_ARG;
    update([&](Settings& s) { s.interval_ms = v; });
    return ESP_OK;
}
esp_err_t set_t_set(float v) {
    if (!valid_t_set(v)) return ESP_ERR_INVALID_ARG;
    update([&](Settings& s) { s.t_set = v; });
    return ESP_OK;
}
esp_err_t set_kp(float v) {
    if (!valid_kp(v)) return ESP_ERR_INVALID_ARG;
    update([&](Settings& s) { s.kp = v; });
    return ESP_OK;
}
esp_err_t set_ki(float v) {
    if (!valid_ki(v)) return ESP_ERR_INVALID_ARG;
    update([&](Settings& s) { s.ki = v; });
    return ESP_OK;
}
esp_err_t set_ldr(float r10, float gamma) {
    if (!valid_r10(r10) || !valid_gamma(gamma)) return ESP_ERR_INVALID_ARG;
    update([&](Settings& s) { s.ldr_r10 = r10; s.ldr_gamma = gamma; });
    return ESP_OK;
}
void restore_defaults() {
    update([](Settings& s) { s = defaults(); });
}

} // namespace settings
