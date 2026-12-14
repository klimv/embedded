/*
 * [Periph] Дискретні виходи/входи: статусні LED, ШІМ-вихід
 *        регулятора (LEDC) та кнопка з GPIO-перериванням.
 */
#pragma once
#include <Arduino.h>

namespace gpio_io {

// ---------- Статусні LED ----------
void leds_init();
void led_ok(bool on);
void led_err(bool on);
// Блокуюче блимання - лише на етапі старту (до запуску задач).
void blink_err(uint8_t times, uint32_t period_ms);

// ---------- ШІМ (LEDC) ----------
void pwm_init();
// Встановити коефіцієнт заповнення 0..100 % (з насиченням).
void pwm_set_pct(float pct);

// ---------- Кнопка ----------
enum ButtonEvent : uint32_t {
    BTN_SHORT = 1u << 0,   // Коротке натискання -> скинути лічильник помилок
    BTN_LONG  = 1u << 1,   // Довге (не менше BTN_LONG_PRESS_MS) -> WDT-тест
};
// Налаштувати GPIO-переривання. Події надсилаються в task як notify-біти,
// зсунуті на shift (щоб не конфліктувати з іншими бітами задачі).
void button_init(TaskHandle_t notify_task, uint8_t shift);

} // namespace gpio_io
