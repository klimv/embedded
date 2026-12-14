/*
 * [Reliability] Вимірювання часу виконання критичних ділянок
 *        (esp_timer_get_time, мкс) та оцінка завантаження CPU.
 */
#pragma once
#include <Arduino.h>

namespace perf {

enum Slot : uint8_t {
    TIMER_ISR,     // Тривалість ISR апаратного таймера
    TIMER_PERIOD,  // Фактичний інтервал між тіками (джитер)
    SAMPLE_TOTAL,  // Повний цикл опитування (RTC + BME280 + ADC)
    BME_READ,      // Лише BME280 (forced + burst read)
    LOG_FORMAT,    // snprintf + UART write одного запису
    CONTROL_STEP,  // Один крок PI-регулятора
    SLOT_COUNT
};

// Записати вимір (можна з задачі та з ISR).
void record_isr(Slot s, uint32_t us);   // визначення в perf.cpp має IRAM_ATTR
inline void record(Slot s, uint32_t us) { record_isr(s, us); }

// Додати "зайнятий" час задачі (для оцінки CPU load).
void add_busy(uint32_t us);

// Надрукувати таблицю min/avg/max і CPU load за вікно від останнього виклику.
void print_report();

// RAII-таймер: міряє час життя об'єкта і пише в slot + busy.
class Scope {
public:
    explicit Scope(Slot s);
    ~Scope();
private:
    Slot    slot_;
    int64_t t0_;
};

} // namespace perf
