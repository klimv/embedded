/*
 * [Reliability] Після старту дивимось, чому плата перезавантажилась (живлення,
 * кнопка RST, watchdog...). Лічильники перезавантажень лежать у RTC-пам'яті,
 * яка не стирається при програмному ресеті.
 */
#include "reset_info.h"
#include "../logic/log_format.h"

namespace reset_info {

namespace {
// RTC_NOINIT: пам'ять не обнуляється при програмному/WDT ресеті,
// але містить сміття після подачі живлення - тому перевіряємо "магію".
constexpr uint32_t NOINIT_MAGIC = 0xC0FFEE42;
RTC_NOINIT_ATTR uint32_t s_magic;
RTC_NOINIT_ATTR uint32_t s_boots;
RTC_NOINIT_ATTR uint32_t s_wdt_resets;

esp_reset_reason_t s_reason = ESP_RST_UNKNOWN;
} // namespace

const char* reason_str(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT_PIN";
        case ESP_RST_SW:        return "SOFTWARE";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "OTHER_WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

bool was_watchdog() {
    return s_reason == ESP_RST_TASK_WDT || s_reason == ESP_RST_INT_WDT || s_reason == ESP_RST_WDT;
}

void log_boot() {
    s_reason = esp_reset_reason();
    if (s_magic != NOINIT_MAGIC || s_reason == ESP_RST_POWERON) {
        s_magic = NOINIT_MAGIC;
        s_boots = 0;
        s_wdt_resets = 0;
    }
    if (s_boots < UINT32_MAX) ++s_boots;
    if (was_watchdog() && s_wdt_resets < UINT32_MAX) ++s_wdt_resets;

    if (was_watchdog()) {
        APP_LOGW("Reset reason: %s (%d) - система відновилась після зависання. WDT resets: %lu",
                 reason_str(s_reason), static_cast<int>(s_reason), (unsigned long)s_wdt_resets);
    } else {
        APP_LOGI("Reset reason: %s (%d), boot #%lu, WDT resets: %lu",
                 reason_str(s_reason), static_cast<int>(s_reason),
                 (unsigned long)s_boots, (unsigned long)s_wdt_resets);
    }
}

esp_reset_reason_t reason() { return s_reason; }
uint32_t boot_count()       { return s_boots; }
uint32_t wdt_reset_count()  { return s_wdt_resets; }

} // namespace reset_info
