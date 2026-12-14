/*
 * [Logic] Потокобезпечний вивід у UART: службові повідомлення
 *        (APP_LOGI/WARN/ERR) та форматування LogEntry.
 *
 * Усі задачі пишуть у Serial лише через ці функції: вони захищені
 * mutex-ом, тож рядки з різних задач не перемішуються.
 */
#pragma once
#include <Arduino.h>
#include "log_entry.h"

namespace logx {

enum class Level : uint8_t { INFO, WARN, ERROR };

// Створити mutex виводу. Викликати першим у setup().
void init();

// printf-подібний вивід з префіксом рівня. Обрізає задовгі рядки.
void printf(Level lvl, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

// Вивід "як є" (для CLI-відповідей), під тим самим mutex.
void raw(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

// Форматує запис у buf: "[HH:MM:SS] T:23.4 H:48.0% P:1013.2 LUX:450 ERR:0 FAN:35%".
// Повертає довжину (без '\0'), ніколи не виходить за межі buf.
size_t format_entry(const LogEntry& e, char* buf, size_t len);

// Записати готовий рядок у UART (під mutex).
void write_line(const char* line, size_t len);

const char* state_name(SystemState s);

} // namespace logx

#define APP_LOGI(...) ::logx::printf(::logx::Level::INFO,  __VA_ARGS__)
#define APP_LOGW(...) ::logx::printf(::logx::Level::WARN,  __VA_ARGS__)
#define APP_LOGE(...)  ::logx::printf(::logx::Level::ERROR, __VA_ARGS__)
