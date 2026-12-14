/*
 * [Periph] Драйвер BME280 (I2C) без сторонніх бібліотек:
 *        chip-id, soft reset, trim-регістри, forced mode, компенсація
 *        за формулами з даташиту Bosch (розд. 4.2.3 / 8.2).
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>

namespace bme280 {

struct Measurement {
    float temp_c;     // °C
    float hum_pct;    // %RH
    float press_hpa;  // гПа
};

// Перевірка chip-id, soft reset, читання калібрування, конфігурація.
esp_err_t init(uint8_t addr);

// Одне вимірювання у forced mode (сенсор між вимірюваннями спить).
esp_err_t read(Measurement& out);

// true, якщо init() пройшов успішно і калібрування завантажене.
bool is_ready();

} // namespace bme280
