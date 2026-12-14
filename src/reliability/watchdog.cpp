/*
 * [Reliability] Task Watchdog: кожна наша задача підписується на нього і має регулярно
 * викликати feed(). Якщо якась задача зависне на 5 с, плата сама
 * перезавантажиться. hang_test() навмисно "вішає" задачу, щоб це перевірити.
 */
#include "watchdog.h"
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include "config.h"
#include "../logic/log_format.h"

namespace watchdog {

esp_err_t init(uint32_t timeout_s) {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t c = {};
    c.timeout_ms     = timeout_s * cfg::MS_PER_S;
    c.idle_core_mask = 0;          // idle-задачі не контролюємо - лише наші tasks
    c.trigger_panic  = true;       // panic -> reboot
    esp_err_t err = esp_task_wdt_reconfigure(&c);         // Arduino-core 3.x вже ініціалізував TWDT
    if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&c);
#else
    // IDF 4.4: якщо TWDT вже запущено - функція лише оновлює timeout/panic
    const esp_err_t err = esp_task_wdt_init(timeout_s, true);
#endif
    if (err == ESP_OK) APP_LOGI("Task WDT: timeout %lu s, panic+reboot", (unsigned long)timeout_s);
    else               APP_LOGE("Task WDT init failed: %s", esp_err_to_name(err));
    return err;
}

esp_err_t subscribe_current() {
    const esp_err_t err = esp_task_wdt_add(nullptr);
    if (err != ESP_OK) APP_LOGE("WDT subscribe '%s' failed: %s", pcTaskGetName(nullptr), esp_err_to_name(err));
    return err;
}

void feed() { esp_task_wdt_reset(); }

void hang_test(const char* who) {
    APP_LOGW("WDT TEST (%s): task '%s' зависає без esp_task_wdt_reset() - reboot через ~%lu с",
             who, pcTaskGetName(nullptr), (unsigned long)cfg::WDT_TIMEOUT_S);
    for (;;) {
        // Навмисно: ні feed(), ні vTaskDelay() - імітація зависання (deadlock / нескінченний цикл)
    }
}

} // namespace watchdog
