/*
 * [Periph] Апаратний таймер, який задає ритм вимірювань (за замовчуванням раз на 5 с).
 * Переривання таймера нічого не читає само, воно лише будить sensor_task.
 * Код підтримує Arduino-ESP32 і версії 2.x, і 3.x (там різний API таймерів).
 */
#include "sample_timer.h"
#include <esp_arduino_version.h>
#include <esp_timer.h>
#include "config.h"
#include "../reliability/perf.h"

namespace sample_timer {

namespace {
hw_timer_t*       s_timer = nullptr;
TaskHandle_t      s_task  = nullptr;
uint32_t          s_bit   = 0;
volatile int64_t  s_prev_tick_us = 0;
constexpr uint8_t TIMER_NUM = 0;   // Для core 2.x: група 0, таймер 0

uint64_t period_ticks(uint32_t period_ms) {
    return static_cast<uint64_t>(period_ms) * (cfg::TIMER_RES_HZ / cfg::MS_PER_S);
}

void IRAM_ATTR on_timer() {
    const int64_t t0 = esp_timer_get_time();
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(s_task, s_bit, eSetBits, &woken);

    if (s_prev_tick_us != 0) perf::record_isr(perf::TIMER_PERIOD, static_cast<uint32_t>(t0 - s_prev_tick_us));
    s_prev_tick_us = t0;
    perf::record_isr(perf::TIMER_ISR, static_cast<uint32_t>(esp_timer_get_time() - t0));
    portYIELD_FROM_ISR(woken);
}
} // namespace

bool start(uint32_t period_ms, TaskHandle_t task, uint32_t notify_bit) {
    s_task = task;
    s_bit  = notify_bit;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    s_timer = timerBegin(cfg::TIMER_RES_HZ);
    if (!s_timer) return false;
    timerAttachInterrupt(s_timer, &on_timer);
    timerAlarm(s_timer, period_ticks(period_ms), true, 0);
#else
    const uint16_t divider = static_cast<uint16_t>(getApbFrequency() / cfg::TIMER_RES_HZ);  // 80 МГц / 1 МГц
    s_timer = timerBegin(TIMER_NUM, divider, true);
    if (!s_timer) return false;
    timerAttachInterrupt(s_timer, &on_timer, true);
    timerAlarmWrite(s_timer, period_ticks(period_ms), true);
    timerAlarmEnable(s_timer);
#endif
    return true;
}

void set_period(uint32_t period_ms) {
    if (!s_timer) return;
    s_prev_tick_us = 0;   // не рахувати "перехідний" період у статистику
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    timerWrite(s_timer, 0);
    timerAlarm(s_timer, period_ticks(period_ms), true, 0);
#else
    timerWrite(s_timer, 0);
    timerAlarmWrite(s_timer, period_ticks(period_ms), true);
#endif
}

} // namespace sample_timer
