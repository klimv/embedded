/*
 * [Logic] Джерело часу: DS1307 (основне) -> внутрішній RTC ESP32 (fallback).
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>
#include <time.h>

namespace time_source {

// Ініціалізувати DS1307; якщо час втрачено (CH=1 / немає маркера в NVRAM) - виставити час збірки.
// Якщо DS1307 відсутній - fallback на системний час ESP32.
void init();

// Поточний час. flags отримує LF_TIME_RTC / LF_TIME_OK.
time_t now(uint8_t& flags);

// Встановити час (з CLI): у DS1307 (якщо є) і в системний годинник.
esp_err_t set(const struct tm& t);

// Перевірка правдоподібності дати.
bool is_valid(const struct tm& t);

} // namespace time_source
