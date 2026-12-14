/*
 * [Periph] Світлодіоди, ШІМ і кнопка.
 *  - LED_OK / LED_ERR - звичайні цифрові виходи;
 *  - ШІМ на PIN_FAN_PWM через модуль LEDC (яскравість третього LED = "оберти вентилятора");
 *  - кнопка працює на перериванні: ISR запам'ятовує час натискання, а коли
 *    кнопку відпустили, дивиться, скільки її тримали (коротко чи 2+ с),
 *    і будить control_task. Жодного Serial всередині переривання.
 */
#include "gpio_io.h"
#include <esp_arduino_version.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>
#include "config.h"

namespace gpio_io {

// ---------- LED ----------
void leds_init() {
    pinMode(cfg::PIN_LED_OK, OUTPUT);
    pinMode(cfg::PIN_LED_ERR, OUTPUT);
    led_ok(false);
    led_err(false);
}
void led_ok(bool on)  { digitalWrite(cfg::PIN_LED_OK,  on ? HIGH : LOW); }
void led_err(bool on) { digitalWrite(cfg::PIN_LED_ERR, on ? HIGH : LOW); }

void blink_err(uint8_t times, uint32_t period_ms) {
    for (uint8_t i = 0; i < times; ++i) {
        led_err(true);
        vTaskDelay(pdMS_TO_TICKS(period_ms));
        led_err(false);
        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
}

// ---------- PWM ----------
namespace {
constexpr uint32_t PWM_MAX_COUNTS = (1u << cfg::PWM_RES_BITS) - 1;
}

void pwm_init() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(cfg::PIN_FAN_PWM, cfg::PWM_FREQ_HZ, cfg::PWM_RES_BITS);
#else
    ledcSetup(cfg::PWM_CHANNEL, cfg::PWM_FREQ_HZ, cfg::PWM_RES_BITS);
    ledcAttachPin(cfg::PIN_FAN_PWM, cfg::PWM_CHANNEL);
#endif
    pwm_set_pct(cfg::DUTY_MIN_PCT);
}

void pwm_set_pct(float pct) {
    if (!(pct >= cfg::DUTY_MIN_PCT)) pct = cfg::DUTY_MIN_PCT;   // також ловить NaN
    if (pct > cfg::DUTY_MAX_PCT)     pct = cfg::DUTY_MAX_PCT;
    const uint32_t counts = static_cast<uint32_t>(pct / cfg::DUTY_MAX_PCT * PWM_MAX_COUNTS + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(cfg::PIN_FAN_PWM, counts);
#else
    ledcWrite(cfg::PWM_CHANNEL, counts);
#endif
}

// ---------- Кнопка (GPIO ISR + debounce) ----------
namespace {
TaskHandle_t      s_task   = nullptr;
uint8_t           s_shift  = 0;
volatile int64_t  s_last_edge_us = 0;
volatile int64_t  s_press_us     = 0;
volatile bool     s_pressed      = false;
constexpr int64_t DEBOUNCE_US = static_cast<int64_t>(cfg::BTN_DEBOUNCE_MS) * cfg::US_PER_MS;
constexpr int64_t LONG_US     = static_cast<int64_t>(cfg::BTN_LONG_PRESS_MS) * cfg::US_PER_MS;

// ISR: лише фіксує час фронтів і шле нотифікацію. Ніякої логіки, ніякого Serial.
void IRAM_ATTR button_isr() {
    const int64_t now = esp_timer_get_time();
    if (now - s_last_edge_us < DEBOUNCE_US) return;        // брязкіт контактів
    s_last_edge_us = now;

    const bool level_high = gpio_ll_get_level(&GPIO, static_cast<gpio_num_t>(cfg::PIN_BUTTON)) != 0;
    const bool active = (level_high == cfg::BTN_ACTIVE_HIGH);   // натиснуто?
    if (active && !s_pressed) {                             // натиснули
        s_pressed  = true;
        s_press_us = now;
    } else if (!active && s_pressed) {                      // відпустили
        s_pressed = false;
        const uint32_t ev = (now - s_press_us >= LONG_US) ? BTN_LONG : BTN_SHORT;
        BaseType_t woken = pdFALSE;
        if (s_task) xTaskNotifyFromISR(s_task, ev << s_shift, eSetBits, &woken);
        portYIELD_FROM_ISR(woken);
    }
}
} // namespace

void button_init(TaskHandle_t notify_task, uint8_t shift) {
    s_task  = notify_task;
    s_shift = shift;
    // Внутрішня підтяжка в бік "відпущено" - на випадок, якщо на модулі немає свого резистора.
    pinMode(cfg::PIN_BUTTON, cfg::BTN_ACTIVE_HIGH ? INPUT_PULLDOWN : INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg::PIN_BUTTON), button_isr, CHANGE);
}

} // namespace gpio_io
