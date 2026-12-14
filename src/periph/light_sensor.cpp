/*
 * [Periph] Фоторезистор GL5516. Він стоїть у дільнику з резистором 10 кОм,
 * АЦП міряє напругу на ньому. З напруги рахуємо опір фоторезистора,
 * а з опору - люкси за формулою lux = 10 * (R10 / R)^(1/gamma),
 * де R10 - опір при 10 люкс (можна відкалібрувати командою cal).
 */
#include "light_sensor.h"
#include <math.h>
#include "config.h"

namespace light_sensor {

namespace {
constexpr float MIN_LOG_RATIO = 0.1f;   // ln(L2/L1) < 0.1 -> точки занадто близькі
constexpr float GAMMA_MIN = 0.1f, GAMMA_MAX = 2.0f;  // Фізично правдоподібна gamma
}

void init() {
    analogReadResolution(12);
    analogSetPinAttenuation(cfg::PIN_LDR_ADC, ADC_11db);
    pinMode(cfg::PIN_LDR_ADC, INPUT);
}

esp_err_t read(float r10_ohm, float gamma, Reading& out) {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < cfg::LDR_OVERSAMPLE; ++i) {
        sum += analogReadMilliVolts(cfg::PIN_LDR_ADC);
    }
    out.mv = sum / cfg::LDR_OVERSAMPLE;

    const float v = static_cast<float>(out.mv);
    if (v < cfg::LDR_MIN_MV) {                       // темрява / обрив дільника
        out.r_ohm = INFINITY;
        out.lux   = 0.0f;
        return ESP_OK;
    }
    if (v >= cfg::LDR_VCC_MV) {                      // насичення (КЗ LDR / пряме світло)
        out.r_ohm = 0.0f;
        out.lux   = cfg::LUX_MAX;
        return ESP_OK;
    }
    // Дільник: Vout = Vcc * Rfix / (Rldr + Rfix)  =>  Rldr = Rfix * (Vcc - Vout) / Vout
    out.r_ohm = cfg::LDR_R_FIXED_OHM * (cfg::LDR_VCC_MV - v) / v;
    if (out.r_ohm <= 0.0f || gamma <= 0.0f) return ESP_ERR_INVALID_STATE;

    const float lux = cfg::LDR_REF_LUX * powf(r10_ohm / out.r_ohm, 1.0f / gamma);
    out.lux = isfinite(lux) ? fminf(fmaxf(lux, 0.0f), cfg::LUX_MAX) : cfg::LUX_MAX;
    return ESP_OK;
}

esp_err_t calibrate_2pt(float lux1, float r1, float lux2, float r2,
                        float& r10_out, float& gamma_out) {
    if (lux1 <= 0.0f || lux2 <= 0.0f || r1 <= 0.0f || r2 <= 0.0f ||
        !isfinite(r1) || !isfinite(r2)) {
        return ESP_ERR_INVALID_ARG;
    }
    const float log_l = logf(lux2 / lux1);
    if (fabsf(log_l) < MIN_LOG_RATIO) return ESP_ERR_INVALID_ARG;

    const float gamma = logf(r1 / r2) / log_l;
    if (!isfinite(gamma) || gamma < GAMMA_MIN || gamma > GAMMA_MAX) return ESP_ERR_INVALID_RESPONSE;

    r10_out   = r1 * powf(lux1 / cfg::LDR_REF_LUX, gamma);
    gamma_out = gamma;
    return ESP_OK;
}

} // namespace light_sensor
