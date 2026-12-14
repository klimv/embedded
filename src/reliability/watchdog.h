/*
 * [Reliability] Task Watchdog: кожна задача підписується й
 *        "годує" WDT; якщо будь-яка зависне на > WDT_TIMEOUT_S - panic+reboot.
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>

namespace watchdog {

// Налаштувати TWDT (timeout, panic=true). Сумісно з ESP-IDF 4.x та 5.x.
esp_err_t init(uint32_t timeout_s);

// Підписати поточну задачу.
esp_err_t subscribe_current();

// "Погодувати" WDT з поточної задачі.
void feed();

// WDT-тест: нескінченний цикл БЕЗ feed() -> через timeout система перезавантажиться,
// а після старту esp_reset_reason() покаже TASK_WDT.
[[noreturn]] void hang_test(const char* who);

} // namespace watchdog
