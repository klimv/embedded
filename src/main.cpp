/*
 * Environment Logger - ESP32-S3 N16R8 + BME280 + DS1307 + GL5516.
 *
 * Фінальний проєкт курсу Embedded. Архітектура з трьох шарів:
 *   Periph      (src/periph)      - драйвери: I2C-шина, BME280, DS1307, ADC, GPIO/PWM, HW timer
 *   Logic       (src/logic)       - задачі FreeRTOS, LogEntry, форматування, PI, CLI, NVS
 *   Reliability (src/reliability) - Task WDT, state machine, reset reason, профайлінг
 *
 * setup() лише ініціалізує периферію і запускає задачі; далі все працює
 * у FreeRTOS-задачах, а loop() видаляє свою задачу (Superloop не використовується).
 */
#include <Arduino.h>
#include "config.h"
#include "logic/log_format.h"
#include "logic/settings.h"
#include "logic/app.h"
#include "periph/i2c_bus.h"
#include "periph/light_sensor.h"
#include "periph/gpio_io.h"
#include "reliability/reset_info.h"
#include "reliability/watchdog.h"

namespace {
constexpr const char* FW_NAME    = "EnvLogger";
constexpr const char* FW_VERSION = "1.0.0";
}

void setup() {
    Serial.begin(cfg::UART_BAUD);
    logx::init();
    logx::raw("\r\n==== %s v%s  (build %s %s) ====", FW_NAME, FW_VERSION, __DATE__, __TIME__);

    gpio_io::leds_init();
    reset_info::log_boot();
    if (reset_info::was_watchdog()) {
        gpio_io::blink_err(cfg::LED_BOOT_WDT_BLINKS, cfg::LED_BOOT_BLINK_MS);   // видимий сигнал "був WDT"
    }

    watchdog::init(cfg::WDT_TIMEOUT_S);
    settings::init();
    gpio_io::pwm_init();
    light_sensor::init();

    if (i2c_bus::init() != ESP_OK) {
        gpio_io::led_err(true);   // задачі все одно стартують: FSM спробує відновити шину
    }

    if (!app::start()) {
        APP_LOGE("App start failed - reboot");
        gpio_io::led_err(true);
        ESP.restart();
    }
}

void loop() {
    vTaskDelete(nullptr);   // вся робота - у задачах FreeRTOS
}
