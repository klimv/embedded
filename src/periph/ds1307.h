/*
 * [Periph] Драйвер RTC DS1307 (модуль Tiny RTC, I2C 0x68): BCD-регістри часу,
 *        біт CH (годинник зупинено), 24-годинний режим, маркер валідності в NVRAM.
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>
#include <time.h>

namespace ds1307 {

// Перевірка присутності. lost_power=true, якщо CH=1 (осцилятор стоїть)
// або в NVRAM немає маркера (живлення й батарея зникали / перший запуск).
esp_err_t init(bool& lost_power);

// Прочитати поточний час (struct tm, tm_year від 1900).
esp_err_t get_time(struct tm& t);

// Записати час (CH=0 -> годинник запускається) і маркер валідності.
esp_err_t set_time(const struct tm& t);

} // namespace ds1307
