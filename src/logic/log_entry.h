/*
 * [Logic] Один запис телеметрії - одиниця даних, що проходить
 *        sensor_task -> Queue -> logger_task. Передається по значенню рівно
 *        один раз (копіюється у чергу), далі - лише по вказівнику.
 */
#pragma once
#include <stdint.h>
#include <time.h>

// Біти валідності/джерела полів запису.
enum LogFlags : uint8_t {
    LF_TEMP_OK   = 1u << 0,  // temp у допустимому діапазоні
    LF_HUM_OK    = 1u << 1,
    LF_PRESS_OK  = 1u << 2,
    LF_LUX_OK    = 1u << 3,
    LF_TIME_RTC  = 1u << 4,  // Час від DS1307 (інакше - внутрішній RTC ESP32)
    LF_TIME_OK   = 1u << 5,  // Час правдоподібний (рік у межах)
};

// Стан системи (state machine, див. reliability/fsm.h).
enum class SystemState : uint8_t { INIT, RUN, I2C_ERROR, RECOVERY };

struct LogEntry {
    time_t      ts;        // Unix-час (UTC-представлення локального часу RTC)
    float       temp;      // °C
    float       hum;       // %RH
    float       press;     // гПа
    float       lux;       // лк
    uint32_t    err_cnt;   // Накопичені помилки I2C (з насиченням)
    uint32_t    seq;       // Порядковий номер запису (контроль пропусків)
    uint8_t     flags;     // LogFlags
    uint8_t     duty_pct;  // Поточний вихід регулятора, %
    SystemState state;     // Стан FSM у момент вимірювання
};
