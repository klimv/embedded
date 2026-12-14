/*
 * [Periph] Шина I2C (Wire) з перевіркою кожного обміну.
 * Якщо пристрій не відповів, пробуємо ще раз (до I2C_MAX_RETRIES).
 * Якщо не допомогло - скидаємо шину: вручну даємо 9 тактів SCL, щоб
 * "завислий" пристрій відпустив SDA, і заново запускаємо драйвер.
 * Ще тут є сканер шини (команда scan).
 */
#include "i2c_bus.h"
#include <Wire.h>
#include <freertos/semphr.h>
#include "config.h"
#include "../logic/log_format.h"

namespace i2c_bus {

namespace {

SemaphoreHandle_t s_mtx = nullptr;   // Рекурсивний mutex шини
volatile uint32_t s_err_cnt      = 0;
volatile uint32_t s_recovery_cnt = 0;

esp_err_t driver_begin() {
    if (!Wire.begin(cfg::PIN_I2C_SDA, cfg::PIN_I2C_SCL, cfg::I2C_FREQ_HZ)) {
        APP_LOGE("I2C init failed (SDA=%u SCL=%u)", cfg::PIN_I2C_SDA, cfg::PIN_I2C_SCL);
        return ESP_FAIL;
    }
    Wire.setTimeOut(cfg::I2C_TIMEOUT_MS);
    return ESP_OK;
}

// Коди повернення Wire.endTransmission() (Arduino-ESP32)
constexpr uint8_t WIRE_OK          = 0;
constexpr uint8_t WIRE_TOO_LONG    = 1;
constexpr uint8_t WIRE_NACK_ADDR   = 2;
constexpr uint8_t WIRE_NACK_DATA   = 3;
constexpr uint8_t WIRE_OTHER       = 4;
constexpr uint8_t WIRE_TIMEOUT     = 5;

const char* wire_err_str(uint8_t code) {
    switch (code) {
        case WIRE_TOO_LONG:  return "DATA TOO LONG";
        case WIRE_NACK_ADDR: return "NACK ADDR";
        case WIRE_NACK_DATA: return "NACK DATA";
        case WIRE_OTHER:     return "BUS ERROR";
        case WIRE_TIMEOUT:   return "TIMEOUT";
        default:             return "UNKNOWN";
    }
}

esp_err_t wire_to_esp(uint8_t code) {
    switch (code) {
        case WIRE_OK:        return ESP_OK;
        case WIRE_NACK_ADDR:
        case WIRE_NACK_DATA: return ESP_ERR_NOT_FOUND;   // NACK
        case WIRE_TIMEOUT:   return ESP_ERR_TIMEOUT;
        case WIRE_TOO_LONG:  return ESP_ERR_INVALID_SIZE;
        default:             return ESP_FAIL;
    }
}

// Одна спроба читання: [START][ADDR+W][REG][rSTART][ADDR+R][DATA...][NACK][STOP]
esp_err_t read_once(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, uint8_t& code) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    code = Wire.endTransmission(false);          // repeated START, без STOP
    if (code != WIRE_OK) return wire_to_esp(code);

    const size_t got = Wire.requestFrom(addr, len, true);   // (uint8_t, size_t, bool) - без неоднозначності перевантажень
    if (got != len) {
        code = WIRE_NACK_DATA;
        while (Wire.available()) Wire.read();    // очистити залишки
        return ESP_ERR_INVALID_RESPONSE;
    }
    for (size_t i = 0; i < len; ++i) buf[i] = static_cast<uint8_t>(Wire.read());
    return ESP_OK;
}

esp_err_t write_once(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len, uint8_t& code) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(buf, len);
    code = Wire.endTransmission(true);
    return wire_to_esp(code);
}

// Загальна обгортка retryxN для будь-якої транзакції.
template <typename Fn>
esp_err_t with_retry(const char* op, uint8_t addr, uint8_t reg, Fn&& fn) {
    Guard g;
    esp_err_t err = ESP_FAIL;
    uint8_t code  = WIRE_OK;
    for (uint8_t attempt = 1; attempt <= cfg::I2C_MAX_RETRIES; ++attempt) {
        err = fn(code);
        if (err == ESP_OK) return ESP_OK;
        if (s_err_cnt < cfg::ERR_CNT_MAX) s_err_cnt = s_err_cnt + 1;  // насичення
        APP_LOGE("I2C %s addr=0x%02X reg=0x%02X: %s (%s) retry %u/%u",
                op, addr, reg, wire_err_str(code), esp_err_to_name(err),
                attempt, cfg::I2C_MAX_RETRIES);
        if (attempt < cfg::I2C_MAX_RETRIES) vTaskDelay(pdMS_TO_TICKS(cfg::I2C_RETRY_PAUSE_MS));
    }
    return err;
}

} // namespace

Guard::Guard()  { if (s_mtx) xSemaphoreTakeRecursive(s_mtx, portMAX_DELAY); }
Guard::~Guard() { if (s_mtx) xSemaphoreGiveRecursive(s_mtx); }

esp_err_t init() {
    if (!s_mtx) s_mtx = xSemaphoreCreateRecursiveMutex();
    if (!s_mtx) return ESP_ERR_NO_MEM;
    Guard g;
    const esp_err_t err = driver_begin();
    if (err != ESP_OK) return err;
    APP_LOGI("I2C master: SDA=GPIO%u SCL=GPIO%u @ %lu Hz",
             cfg::PIN_I2C_SDA, cfg::PIN_I2C_SCL, (unsigned long)cfg::I2C_FREQ_HZ);
    return ESP_OK;
}

bool probe(uint8_t addr) {
    Guard g;
    Wire.beginTransmission(addr);
    return Wire.endTransmission(true) == WIRE_OK;
}

uint8_t scan() {
    Guard g;
    uint8_t found = 0;
    APP_LOGI("I2C scan 0x%02X..0x%02X:", cfg::I2C_ADDR_FIRST, cfg::I2C_ADDR_LAST);
    for (uint8_t a = cfg::I2C_ADDR_FIRST; a <= cfg::I2C_ADDR_LAST; ++a) {
        if (probe(a)) {
            const char* name = (a == cfg::I2C_ADDR_BME280) ? "BME280"
                             : (a == cfg::I2C_ADDR_DS1307) ? "DS1307"
                             : (a == cfg::I2C_ADDR_BME280_ALT)               ? "BME280 (SDO=1?)"
                             : (a == cfg::I2C_ADDR_AT24C32)               ? "AT24C32 EEPROM (на модулі Tiny RTC)"
                             : "?";
            APP_LOGI("  found 0x%02X  %s", a, name);
            ++found;
        }
    }
    APP_LOGI("I2C scan done: %u device(s)", found);
    return found;
}

esp_err_t read_regs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
    return with_retry("READ", addr, reg,
        [&](uint8_t& code) { return read_once(addr, reg, buf, len, code); });
}

esp_err_t write_regs(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len) {
    return with_retry("WRITE", addr, reg,
        [&](uint8_t& code) { return write_once(addr, reg, buf, len, code); });
}

esp_err_t write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    return write_regs(addr, reg, &value, 1);
}

esp_err_t recover() {
    Guard g;
    s_recovery_cnt = s_recovery_cnt + 1;
    APP_LOGW("I2C bus recovery #%lu: driver deinit + %u SCL clocks + STOP",
             (unsigned long)s_recovery_cnt, cfg::I2C_RECOVERY_CLOCKS);

    Wire.end();  // звільнити апаратний I2C-драйвер (аналог i2c_driver_delete)

    // Ручне "розклинювання": slave міг зависнути, тримаючи SDA=LOW.
    pinMode(cfg::PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(cfg::PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(cfg::PIN_I2C_SCL, HIGH);
    delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);

    for (uint8_t i = 0; i < cfg::I2C_RECOVERY_CLOCKS && digitalRead(cfg::PIN_I2C_SDA) == LOW; ++i) {
        digitalWrite(cfg::PIN_I2C_SCL, LOW);
        delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);
        digitalWrite(cfg::PIN_I2C_SCL, HIGH);
        delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);
    }

    // STOP-умова: SDA LOW->HIGH при SCL=HIGH
    pinMode(cfg::PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(cfg::PIN_I2C_SDA, LOW);
    delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);
    digitalWrite(cfg::PIN_I2C_SCL, HIGH);
    delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);
    digitalWrite(cfg::PIN_I2C_SDA, HIGH);
    delayMicroseconds(cfg::I2C_RECOVERY_HALF_PERIOD_US);

    const bool sda_free = digitalRead(cfg::PIN_I2C_SDA) == HIGH;
    const bool scl_free = digitalRead(cfg::PIN_I2C_SCL) == HIGH;
    if (!sda_free || !scl_free) {
        APP_LOGE("I2C lines stuck LOW (SDA=%d SCL=%d) - перевірте живлення Tiny RTC (5 В), дільники 6.7 кОм і КЗ",
                sda_free, scl_free);
    }

    const esp_err_t err = driver_begin();
    return (err == ESP_OK && sda_free && scl_free) ? ESP_OK : ESP_FAIL;
}

uint32_t error_count()    { return s_err_cnt; }
uint32_t recovery_count() { return s_recovery_cnt; }

} // namespace i2c_bus
