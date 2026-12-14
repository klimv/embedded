/*
 * Єдине місце для всіх констант проєкту: GPIO-мапа, адреси I2C,
 *        таймінги, калібрування. У коді немає "магічних чисел" - тільки
 *        іменовані константи звідси.
 */
#pragma once
#include <stdint.h>
#include <freertos/FreeRTOS.h>

namespace cfg {

// ---------- GPIO-мапа ESP32-S3 ----------
constexpr uint8_t PIN_I2C_SDA   = 8;   // I2C SDA  (4.7k->5В на Tiny RTC + 6.67k->GND => "1" ~ 2.9 В)
constexpr uint8_t PIN_I2C_SCL   = 9;   // I2C SCL  (так само, "1" ~ 2.9 В)
constexpr uint8_t PIN_UART_TX   = 43;  // UART0 TX (лог у термінал)
constexpr uint8_t PIN_UART_RX   = 44;  // UART0 RX (команди з терміналу)
constexpr uint8_t PIN_LED_OK    = 4;   // Зелений LED через 220 Ом -> GND
constexpr uint8_t PIN_LED_ERR   = 5;   // Червоний LED через 220 Ом -> GND
constexpr uint8_t PIN_BUTTON    = 6;   // OUT модуля кнопки (GND / OUT / VCC=3.3 В)
constexpr uint8_t PIN_LDR_ADC   = 1;   // GL5516 дільник -> ADC1_CH0 (GPIO1)
constexpr uint8_t PIN_FAN_PWM   = 7;   // ШІМ-вихід регулятора (LED/MOSFET вентилятора)

// ---------- UART ----------
constexpr uint32_t UART_BAUD = 115200;

// ---------- I2C шина ----------
constexpr uint32_t I2C_FREQ_HZ        = 100000; // Standard-mode 100 кГц (DS1307 не підтримує 400 кГц)
constexpr uint16_t I2C_TIMEOUT_MS     = 50;     // Таймаут однієї транзакції
constexpr uint8_t  I2C_MAX_RETRIES    = 3;      // скільки разів пробуємо, перш ніж скидати шину
constexpr uint16_t I2C_RETRY_PAUSE_MS = 10;     // Пауза між спробами
constexpr uint8_t  I2C_RECOVERY_CLOCKS = 9;     // Імпульсів SCL для звільнення SDA
constexpr uint16_t I2C_RECOVERY_HALF_PERIOD_US = 5; // ~100 кГц під час recovery

constexpr uint8_t I2C_ADDR_BME280 = 0x76; // SDO=GND. Якщо SDO=VCC -> 0x77!
constexpr uint8_t I2C_ADDR_BME280_ALT = 0x77; // Альтернативна адреса (SDO=VCC)
constexpr uint8_t I2C_ADDR_DS1307 = 0x68; // RTC DS1307 (модуль Tiny RTC)
constexpr uint8_t I2C_ADDR_AT24C32 = 0x50; // EEPROM на платі Tiny RTC (A0..A2 = GND)
constexpr uint8_t I2C_ADDR_FIRST  = 0x08; // Діапазон сканера (без зарезерв.)
constexpr uint8_t I2C_ADDR_LAST   = 0x77;

// ---------- Таймінги ----------
constexpr uint32_t SAMPLE_PERIOD_MS     = 5000;   // Інтервал опитування за замовчуванням
constexpr uint32_t SAMPLE_PERIOD_MIN_MS = 1000;   // Межі для CLI "interval"
constexpr uint32_t SAMPLE_PERIOD_MAX_MS = 60000;
constexpr uint32_t TIMER_RES_HZ         = 1000000; // Тік апаратного таймера = 1 мкс
constexpr uint32_t US_PER_MS            = 1000;
constexpr uint32_t MS_PER_S             = 1000;
constexpr uint32_t BME_MEAS_TIMEOUT_MS  = 50;     // Макс. очікування forced-вимірювання

// ---------- Watchdog ----------
constexpr uint32_t WDT_TIMEOUT_S        = 5;      // Task WDT: 5 с без reset() -> panic -> reboot
constexpr uint32_t WDT_FEED_PERIOD_MS   = 1000;   // Як часто кожна задача "годує" WDT

// ---------- FreeRTOS ----------
// Пріоритети: сенсор найвищий (жорсткий 5-с ритм), CLI найнижчий.
constexpr UBaseType_t PRIO_SENSOR  = 4;
constexpr UBaseType_t PRIO_CONTROL = 3;
constexpr UBaseType_t PRIO_LOGGER  = 2;
constexpr UBaseType_t PRIO_CLI     = 1;
constexpr uint32_t STACK_SENSOR  = 4096;  // байт
constexpr uint32_t STACK_CONTROL = 3072;
constexpr uint32_t STACK_LOGGER  = 4096;
constexpr uint32_t STACK_CLI     = 4096;
constexpr BaseType_t APP_CORE    = 1;     // Core 1 (core 0 - системні задачі)
constexpr UBaseType_t LOG_QUEUE_LEN = 8;  // Глибина черги LogEntry sensor->logger

// ---------- Кнопка ----------
// Модуль кнопки з 3 пінами: зазвичай OUT підтягнутий 10 кОм до GND, натискання
// з'єднує OUT з VCC -> активний HIGH. Якщо мультиметр показує на OUT 3.3 В у
// відпущеному стані і 0 В при натисканні - постав false (активний LOW).
constexpr bool     BTN_ACTIVE_HIGH   = true;
constexpr uint32_t BTN_DEBOUNCE_MS   = 50;   // Антидребезг
constexpr uint32_t BTN_LONG_PRESS_MS = 2000; // Довге натискання = WDT-тест

// ---------- LED ----------
constexpr uint32_t LED_BLINK_MS          = 60;  // Короткий "пульс" на кожен запис
constexpr uint8_t  LED_BOOT_WDT_BLINKS   = 3;   // Сигнал "був WDT reset"
constexpr uint32_t LED_BOOT_BLINK_MS     = 150;

// ---------- GL5516 (фоторезистор) ----------
// Схема: 3.3В -- GL5516 --+-- 10 кОм -- GND,   вузол + -> GPIO1 (ADC).
// Більше світла -> менший опір LDR -> вища напруга на ADC.
constexpr float   LDR_VCC_MV         = 3300.0f;  // Напруга живлення дільника
constexpr float   LDR_R_FIXED_OHM    = 10000.0f; // Нижній резистор дільника
// Модель LDR: R = R10 * (lux/10)^(-gamma)  =>  lux = 10 * (R10/R)^(1/gamma)
// Значення з даташиту GL5516 (R10 = 5..10 кОм, gamma ~ 0.5); уточнюються
// калібруванням по двох точках (команда "CAL" у терміналі, див. README).
constexpr float   LDR_R10_OHM        = 7500.0f;
constexpr float   LDR_GAMMA          = 0.5f;
constexpr float   LDR_REF_LUX        = 10.0f;    // Опорна освітленість для R10
constexpr uint8_t LDR_OVERSAMPLE     = 16;       // Усереднення ADC
constexpr float   LDR_MIN_MV         = 5.0f;     // Нижче - вважаємо "темрява"

// ---------- PWM (LEDC) ----------
constexpr uint32_t PWM_FREQ_HZ   = 5000;
constexpr uint8_t  PWM_RES_BITS  = 10;     // 0..1023
constexpr uint8_t  PWM_CHANNEL   = 0;      // Для Arduino-core 2.x
constexpr float    DUTY_MAX_PCT  = 100.0f;
constexpr float    DUTY_MIN_PCT  = 0.0f;

// ---------- PI-регулятор температури ----------
// Охолодження: T > T_set -> збільшуємо оберти "вентилятора" (ШІМ 0..100 %).
constexpr float T_SET_DEFAULT_C   = 28.0f;  // Уставка
constexpr float T_SET_MIN_C       = 10.0f;
constexpr float T_SET_MAX_C       = 60.0f;
constexpr float KP_DEFAULT        = 20.0f;  // % ШІМ на 1 °C похибки
constexpr float KP_MAX            = 200.0f;
constexpr float KI_DEFAULT        = 0.5f;   // % ШІМ на 1 °C*с
constexpr float KI_MAX            = 50.0f;
constexpr float FAILSAFE_DUTY_PCT = 100.0f; // Немає даних T -> вентилятор на максимум

// ---------- Перевірка даних (діапазони BME280) ----------
constexpr float TEMP_MIN_C    = -40.0f, TEMP_MAX_C    = 85.0f;
constexpr float HUM_MIN_PCT   = 0.0f,   HUM_MAX_PCT   = 100.0f;
constexpr float PRESS_MIN_HPA = 300.0f, PRESS_MAX_HPA = 1100.0f;
constexpr float LUX_MAX       = 100000.0f;  // Сонячне світло - стеля, далі насичення
constexpr uint16_t RTC_YEAR_MIN = 2024;     // Рік < 2024 -> час RTC некоректний
constexpr uint16_t RTC_YEAR_MAX = 2099;

// ---------- Інше ----------
constexpr uint16_t BASE_YEAR = 2000; // DS1307 зберігає рік як 00..99
constexpr uint8_t  CMD_BUF_LEN  = 64;   // Буфер команди з UART (довші рядки відкидаються)
constexpr uint16_t LOG_LINE_LEN = 160;  // Буфер одного рядка логу (snprintf)
constexpr uint32_t ERR_CNT_MAX  = 999999; // Насичення лічильника помилок
constexpr const char* NVS_NAMESPACE = "envlog";

} // namespace cfg
