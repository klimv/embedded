/*
 * [Periph] Апаратний таймер (GPTimer) -> ISR -> xTaskNotifyFromISR.
 *        Задає точний ритм опитування без delay().
 */
#pragma once
#include <Arduino.h>

namespace sample_timer {

// Запустити періодичний таймер; на кожен тік задача отримує notify-біт.
bool start(uint32_t period_ms, TaskHandle_t task, uint32_t notify_bit);

// Змінити період "на льоту" (команда CLI interval).
void set_period(uint32_t period_ms);


} // namespace sample_timer
