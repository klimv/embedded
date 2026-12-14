/*
 * [Periph] Фоторезистор GL5516 у дільнику напруги -> ADC1 -> люкси.
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>

namespace light_sensor {

struct Reading {
    uint32_t mv;     // Напруга на вузлі дільника (калібрована eFuse-кривою ADC)
    float    r_ohm;  // Обчислений опір LDR
    float    lux;    // Освітленість (з насиченням 0..cfg::LUX_MAX)
};

// Налаштувати ADC (атенюація 11 дБ -> діапазон ~0..3.1 В).
void init();

// Зчитати (з oversampling) і перерахувати в люкси за моделлю
//   lux = LDR_REF_LUX * (r10 / R)^(1/gamma).
esp_err_t read(float r10_ohm, float gamma, Reading& out);

/*
 * Калібрування по двох точках (люксметр у телефоні / еталон):
 *   gamma = ln(R1/R2) / ln(L2/L1),   R10 = R1 * (L1/10)^gamma.
 * Повертає ESP_ERR_INVALID_ARG, якщо точки занадто близькі.
 */
esp_err_t calibrate_2pt(float lux1, float r1, float lux2, float r2,
                        float& r10_out, float& gamma_out);

} // namespace light_sensor
