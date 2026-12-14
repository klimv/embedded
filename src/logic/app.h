/*
 * [Logic] FreeRTOS-задачі та потоки даних між ними.
 *
 *   HW timer ISR --notify--> sensor_task --Queue<LogEntry>--> logger_task --> UART
 *                               |  (I2C mutex: BME280 + DS1307)
 *                               +--mailbox(1) + notify--> control_task --> PWM (PI)
 *   Button ISR --notify---------------------------------->    ^
 *   UART RX --> cli_task --> settings (mutex + NVS) ----------+
 */
#pragma once
#include <Arduino.h>

namespace app {

// Створити черги, задачі, запустити таймер і кнопку.
bool start();

// Скинути лічильник помилок у лозі (кнопка / CLI "errclr").
void clear_errors();

// Застосувати новий інтервал до апаратного таймера.
void apply_interval(uint32_t ms);

// Друк діагностики для CLI.
void print_status();
void print_tasks();

// Попросити sensor_task виконати I2C-сканування (з її контексту).
void request_scan();

} // namespace app
