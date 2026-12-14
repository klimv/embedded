/*
 * [Logic] Тут живуть усі задачі FreeRTOS проєкту:
 *  - sensor_task  - по сигналу таймера читає BME280, фоторезистор і час,
 *                   складає з цього запис LogEntry і кладе його в чергу;
 *  - logger_task  - забирає записи з черги і друкує їх у UART;
 *  - control_task - бере останній запис і рахує PI-регулятор (ШІМ "вентилятора"),
 *                   а ще обробляє натискання кнопки;
 *  - cli_task     - читає команди, які ми вводимо в терміналі.
 * Кожна задача регулярно "годує" watchdog, щоб плата знала, що вона не зависла.
 */
#include "app.h"
#include <atomic>
#include <math.h>
#include <freertos/queue.h>
#include "config.h"
#include "log_entry.h"
#include "log_format.h"
#include "settings.h"
#include "time_source.h"
#include "controller.h"
#include "cli.h"
#include "../periph/i2c_bus.h"
#include "../periph/bme280.h"
#include "../periph/light_sensor.h"
#include "../periph/gpio_io.h"
#include "../periph/sample_timer.h"
#include "../reliability/watchdog.h"
#include "../reliability/fsm.h"
#include "../reliability/perf.h"
#include "../reliability/reset_info.h"

namespace app {

namespace {

// ---------- Біти нотифікацій ----------
constexpr uint32_t NB_TICK       = 1u << 0;   // sensor: тік таймера
constexpr uint32_t NB_SCAN       = 1u << 1;   // sensor: I2C-скан з CLI
constexpr uint32_t NB_SAMPLE     = 1u << 0;   // control: новий запис у mailbox
constexpr uint8_t  NB_BTN_SHIFT  = 4;         // control: біти кнопки (зсунуті)
constexpr uint32_t NB_ALL        = 0xFFFFFFFF;
constexpr UBaseType_t MAILBOX_LEN = 1;       // "Поштова скринька": лише останнє значення

QueueHandle_t s_log_q   = nullptr;   // sensor -> logger (FIFO)
QueueHandle_t s_mailbox = nullptr;   // sensor -> control (останнє значення, len=1)

TaskHandle_t s_sensor  = nullptr;
TaskHandle_t s_logger  = nullptr;
TaskHandle_t s_control = nullptr;
TaskHandle_t s_cli     = nullptr;

std::atomic<uint32_t> s_err_base{0};      // Для "errclr": показуємо помилки від цієї точки
std::atomic<uint8_t>  s_duty{0};          // Поточний вихід регулятора, %
std::atomic<uint32_t> s_dropped{0};       // Записи, що не влізли в чергу
std::atomic<uint32_t> s_seq{0};

uint32_t err_since_clear() {
    const uint32_t total = i2c_bus::error_count();
    const uint32_t base  = s_err_base.load();
    return total >= base ? total - base : 0;
}

void set_flag_if(bool cond, uint8_t& flags, uint8_t bit) { if (cond) flags |= bit; }

// ---------- sensor_task ----------
// Ініціалізація сенсорів (стан INIT або RECOVERY).
bool init_sensors() {
    return bme280::init(cfg::I2C_ADDR_BME280) == ESP_OK;
}

// Один цикл опитування: час + BME280 + ADC -> LogEntry.
void sample_once(const settings::Settings& st) {
    perf::Scope total(perf::SAMPLE_TOTAL);
    LogEntry e = {};
    e.seq = s_seq.fetch_add(1);
    e.ts  = time_source::now(e.flags);

    // ---- BME280 ----
    bme280::Measurement m{NAN, NAN, NAN};
    esp_err_t err;
    {
        perf::Scope t(perf::BME_READ);
        err = bme280::read(m);
    }
    if (err == ESP_OK) {
        e.temp = m.temp_c; e.hum = m.hum_pct; e.press = m.press_hpa;
        // Перевірка некоректних даних: лише фізично можливі значення потрапляють у лог
        set_flag_if(isfinite(e.temp)  && e.temp  >= cfg::TEMP_MIN_C    && e.temp  <= cfg::TEMP_MAX_C,    e.flags, LF_TEMP_OK);
        set_flag_if(isfinite(e.hum)   && e.hum   >= cfg::HUM_MIN_PCT   && e.hum   <= cfg::HUM_MAX_PCT,   e.flags, LF_HUM_OK);
        set_flag_if(isfinite(e.press) && e.press >= cfg::PRESS_MIN_HPA && e.press <= cfg::PRESS_MAX_HPA, e.flags, LF_PRESS_OK);
        if (!(e.flags & LF_TEMP_OK) || !(e.flags & LF_PRESS_OK)) {
            APP_LOGW("BME280 value out of range: T=%.2f H=%.2f P=%.2f - позначено ERR", e.temp, e.hum, e.press);
        }
        if (fsm::state() != SystemState::RUN) fsm::transition(SystemState::RUN, "sensor OK");
    } else {
        e.temp = e.hum = e.press = NAN;
        fsm::transition(SystemState::I2C_ERROR, esp_err_to_name(err));
    }

    // ---- GL5516 ----
    light_sensor::Reading lr{};
    if (light_sensor::read(st.ldr_r10, st.ldr_gamma, lr) == ESP_OK) {
        e.lux = lr.lux;
        e.flags |= LF_LUX_OK;
    } else {
        e.lux = NAN;
    }

    e.err_cnt  = err_since_clear();
    e.duty_pct = s_duty.load();
    e.state    = fsm::state();

    // Асинхронна передача: sensor не чекає на UART
    if (xQueueSend(s_log_q, &e, 0) != pdTRUE) {
        const uint32_t d = s_dropped.load();
        if (d < cfg::ERR_CNT_MAX) s_dropped.store(d + 1);
        APP_LOGW("Log queue full - запис #%lu відкинуто", (unsigned long)e.seq);
    }
    xQueueOverwrite(s_mailbox, &e);
    xTaskNotify(s_control, NB_SAMPLE, eSetBits);
}

// RECOVERY: bus reset (9 SCL + STOP + reinit драйвера) -> повторна ініціалізація BME280.
void try_recover() {
    fsm::transition(SystemState::RECOVERY, "bus reset + reinit");
    const esp_err_t bus = i2c_bus::recover();
    if (bus == ESP_OK && init_sensors()) {
        fsm::transition(SystemState::RUN, "recovered");
    } else {
        fsm::transition(SystemState::I2C_ERROR, "recovery failed, retry on next tick");
    }
}

void sensor_task(void*) {
    watchdog::subscribe_current();

    fsm::transition(SystemState::INIT, "boot");
    i2c_bus::scan();
    time_source::init();
    if (init_sensors()) fsm::transition(SystemState::RUN, "init OK");
    else                fsm::transition(SystemState::I2C_ERROR, "BME280 init failed");

    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, NB_ALL, &bits, pdMS_TO_TICKS(cfg::WDT_FEED_PERIOD_MS));
        watchdog::feed();

        if (bits & NB_SCAN) i2c_bus::scan();
        if (bits & NB_TICK) {
            // Якщо в попередньому циклі була помилка - спершу відновлення
            if (fsm::state() == SystemState::I2C_ERROR) try_recover();
            sample_once(settings::get());
        }
        watchdog::feed();
    }
}

// ---------- logger_task ----------
void logger_task(void*) {
    watchdog::subscribe_current();
    static char line[cfg::LOG_LINE_LEN];   // статичний буфер - без heap і String
    LogEntry e;
    for (;;) {
        if (xQueueReceive(s_log_q, &e, pdMS_TO_TICKS(cfg::WDT_FEED_PERIOD_MS)) == pdTRUE) {
            perf::Scope t(perf::LOG_FORMAT);
            const size_t n = logx::format_entry(e, line, sizeof(line));
            logx::write_line(line, n);
        }
        watchdog::feed();
    }
}

// ---------- control_task ----------
void control_task(void*) {
    watchdog::subscribe_current();
    PiController pi;
    gpio_io::pwm_set_pct(cfg::DUTY_MIN_PCT);

    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, NB_ALL, &bits, pdMS_TO_TICKS(cfg::WDT_FEED_PERIOD_MS));
        watchdog::feed();

        const uint32_t btn = bits >> NB_BTN_SHIFT;
        if (btn & gpio_io::BTN_LONG)  watchdog::hang_test("button long press");
        if (btn & gpio_io::BTN_SHORT) clear_errors();

        LogEntry e;
        if ((bits & NB_SAMPLE) && xQueueReceive(s_mailbox, &e, 0) == pdTRUE) {
            perf::Scope t(perf::CONTROL_STEP);
            const settings::Settings st = settings::get();
            const float dt_s = static_cast<float>(st.interval_ms) / cfg::MS_PER_S;
            const float duty = pi.step(e.flags & LF_TEMP_OK, e.temp, st.t_set, st.kp, st.ki, dt_s);
            gpio_io::pwm_set_pct(duty);
            s_duty.store(static_cast<uint8_t>(lroundf(duty)));
        }
    }
}

// ---------- cli_task ----------
void cli_task(void*) {
    watchdog::subscribe_current();
    cli::Parser parser;
    constexpr uint32_t CLI_POLL_MS = 20;
    for (;;) {
        while (Serial.available() > 0) parser.feed(static_cast<char>(Serial.read()));
        watchdog::feed();
        vTaskDelay(pdMS_TO_TICKS(CLI_POLL_MS));
    }
}

bool create(TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio, TaskHandle_t* h) {
    const BaseType_t ok = xTaskCreatePinnedToCore(fn, name, stack, nullptr, prio, h, cfg::APP_CORE);
    if (ok != pdPASS) APP_LOGE("xTaskCreate(%s) failed", name);
    return ok == pdPASS;
}

} // namespace

bool start() {
    s_log_q   = xQueueCreate(cfg::LOG_QUEUE_LEN, sizeof(LogEntry));
    s_mailbox = xQueueCreate(MAILBOX_LEN, sizeof(LogEntry));
    if (!s_log_q || !s_mailbox) { APP_LOGE("Queue alloc failed"); return false; }

    bool ok = true;
    ok &= create(logger_task,  "logger",  cfg::STACK_LOGGER,  cfg::PRIO_LOGGER,  &s_logger);
    ok &= create(control_task, "control", cfg::STACK_CONTROL, cfg::PRIO_CONTROL, &s_control);
    ok &= create(sensor_task,  "sensor",  cfg::STACK_SENSOR,  cfg::PRIO_SENSOR,  &s_sensor);
    ok &= create(cli_task,     "cli",     cfg::STACK_CLI,     cfg::PRIO_CLI,     &s_cli);
    if (!ok) return false;

    gpio_io::button_init(s_control, NB_BTN_SHIFT);
    if (!sample_timer::start(settings::get().interval_ms, s_sensor, NB_TICK)) {
        APP_LOGE("HW timer start failed");
        return false;
    }
    APP_LOGI("Tasks started: sensor(p%u) control(p%u) logger(p%u) cli(p%u) on core %d",
             (unsigned)cfg::PRIO_SENSOR, (unsigned)cfg::PRIO_CONTROL,
             (unsigned)cfg::PRIO_LOGGER, (unsigned)cfg::PRIO_CLI, (int)cfg::APP_CORE);
    APP_LOGI("Type 'help' for commands");
    return true;
}

void clear_errors() {
    s_err_base.store(i2c_bus::error_count());
    APP_LOGI("Error counter cleared");
}

void apply_interval(uint32_t ms) { sample_timer::set_period(ms); }

void request_scan() { if (s_sensor) xTaskNotify(s_sensor, NB_SCAN, eSetBits); }

void print_status() {
    const settings::Settings st = settings::get();
    const uint32_t up_s = static_cast<uint32_t>(millis() / cfg::MS_PER_S);
    logx::raw("--- Status ---------------------------------------------");
    logx::raw("state=%s  uptime=%lus  reset=%s  boot#%lu  wdt_resets=%lu",
              logx::state_name(fsm::state()), (unsigned long)up_s,
              reset_info::reason_str(reset_info::reason()),
              (unsigned long)reset_info::boot_count(), (unsigned long)reset_info::wdt_reset_count());
    logx::raw("i2c_errors=%lu (since clear %lu)  bus_recoveries=%lu  fsm_err=%lu  recovered=%lu",
              (unsigned long)i2c_bus::error_count(), (unsigned long)err_since_clear(),
              (unsigned long)i2c_bus::recovery_count(), (unsigned long)fsm::error_entries(),
              (unsigned long)fsm::recoveries_ok());
    logx::raw("records=%lu  dropped=%lu  queue=%u/%u  fan=%u%%",
              (unsigned long)s_seq.load(), (unsigned long)s_dropped.load(),
              (unsigned)uxQueueMessagesWaiting(s_log_q), (unsigned)cfg::LOG_QUEUE_LEN, s_duty.load());
    logx::raw("interval=%lums  T_set=%.1fC  Kp=%.2f  Ki=%.3f  LDR R10=%.0f gamma=%.3f",
              (unsigned long)st.interval_ms, st.t_set, st.kp, st.ki, st.ldr_r10, st.ldr_gamma);
}

void print_tasks() {
    const TaskHandle_t hs[] = {s_sensor, s_control, s_logger, s_cli};
    logx::raw("--- Tasks (stack high-water mark = мінімум вільного) ----");
    for (TaskHandle_t h : hs) {
        if (!h) continue;
        logx::raw("%-8s prio=%u  stack_free_min=%u B", pcTaskGetName(h),
                  (unsigned)uxTaskPriorityGet(h), (unsigned)uxTaskGetStackHighWaterMark(h));
    }
    logx::raw("heap free=%u B  min=%u B", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
}

} // namespace app
