/*
 * [Reliability] Причина останнього ресету (esp_reset_reason) та
 *        лічильники перезавантажень, що переживають soft-reset (RTC_NOINIT).
 */
#pragma once
#include <Arduino.h>
#include <esp_system.h>

namespace reset_info {

// Прочитати причину, оновити лічильники, надрукувати в лог.
void log_boot();

esp_reset_reason_t reason();
const char* reason_str(esp_reset_reason_t r);
bool was_watchdog();
uint32_t boot_count();
uint32_t wdt_reset_count();

} // namespace reset_info
