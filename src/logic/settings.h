/*
 * [Logic] Налаштування, що змінюються з CLI і зберігаються в NVS.
 *        Доступ - лише через копію під mutex (немає гонок між задачами).
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>

namespace settings {

struct Settings {
    uint32_t interval_ms;  // Період опитування
    float    t_set;        // Уставка PI-регулятора, °C
    float    kp;           // Пропорційний коефіцієнт, %/°C
    float    ki;           // Інтегральний коефіцієнт, %/(°C*с)
    float    ldr_r10;      // Калібрування GL5516: опір при 10 лк, Ом
    float    ldr_gamma;    // Калібрування GL5516: показник gamma
};

// Завантажити з NVS (некоректні значення -> замовчування). Викликати в setup().
void init();

// Атомарна копія поточних налаштувань.
Settings get();

// Сетери: перевіряють діапазон, зберігають у NVS. ESP_ERR_INVALID_ARG - поза межами.
esp_err_t set_interval_ms(uint32_t v);
esp_err_t set_t_set(float v);
esp_err_t set_kp(float v);
esp_err_t set_ki(float v);
esp_err_t set_ldr(float r10, float gamma);
void      restore_defaults();

} // namespace settings
