/*
 * [Periph] I2C Master поверх Wire: читання/запис регістрів з
 *        перевіркою кожного виклику, 3 спробами та апаратним bus recovery.
 *
 * Стратегія помилок (Reliability, але реалізована на рівні драйвера шини):
 *   1. Кожна транзакція повертає esp_err_t (жодних "мовчазних" помилок).
 *   2. NACK/таймаут -> до cfg::I2C_MAX_RETRIES спроб з паузою.
 *   3. Після вичерпання спроб -> recover(): Wire.end(), 9 тактів SCL
 *      вручну (звільнити SDA, якщо slave "завис" посеред байта),
 *      STOP-умова, повторний Wire.begin().
 */
#pragma once
#include <Arduino.h>
#include <esp_err.h>

namespace i2c_bus {

// Ініціалізація I2C Master (SDA/SCL/частота з config.h) + mutex шини.
esp_err_t init();

/*
 * RAII-захоплення шини. Кожна функція нижче сама бере mutex (він
 * рекурсивний), але багатокрокові послідовності (BME280: trigger -> poll ->
 * read) треба загортати в Guard, щоб інша задача не "вклинилась" посередині.
 */
class Guard {
public:
    Guard();
    ~Guard();
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
};

// Сканер шини: друкує знайдені адреси, повертає їх кількість.
uint8_t scan();

// Перевірка присутності пристрою (ACK на адресу).
bool probe(uint8_t addr);

// Запис одного регістру (з retry).
esp_err_t write_reg(uint8_t addr, uint8_t reg, uint8_t value);

// Burst-читання len байт, починаючи з reg (з retry).
esp_err_t read_regs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len);

// Burst-запис len байт, починаючи з reg (з retry).
esp_err_t write_regs(uint8_t addr, uint8_t reg, const uint8_t* buf, size_t len);

// Аварійне відновлення шини (9 SCL + STOP + reinit).
esp_err_t recover();

// Лічильник усіх невдалих транзакцій з моменту старту.
uint32_t error_count();

// Лічильник виконаних bus recovery.
uint32_t recovery_count();

} // namespace i2c_bus
