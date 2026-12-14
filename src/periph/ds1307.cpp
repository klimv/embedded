/*
 * [Periph] Реалізація драйвера DS1307.
 *
 * Відмінності від DS3231, які тут враховано:
 *  - немає регістра статусу з OSF: "час втрачено" визначаємо за бітом CH (sec.7)
 *    і за маркером у батарейній NVRAM (0x08..0x3F) - він зникає разом із часом;
 *  - регістр керування 0x07 (OUT/SQWE/RS), а не 0x0E;
 *  - немає датчика температури й біта століття;
 *  - шина I2C - максимум 100 кГц (див. cfg::I2C_FREQ_HZ).
 */
#include "ds1307.h"
#include "i2c_bus.h"
#include "config.h"
#include "../logic/log_format.h"

namespace ds1307 {

namespace {
// Карта регістрів (даташит DS1307, Table 2)
constexpr uint8_t REG_SECONDS = 0x00;   // 0x00..0x06: sec min hour dow date month year
constexpr uint8_t REG_CONTROL = 0x07;
constexpr uint8_t REG_RAM_MAGIC = 0x08; // Перший байт NVRAM (56 байт, живиться від батареї)
constexpr size_t  LEN_TIME    = 7;

constexpr uint8_t SEC_CH       = 1u << 7;   // Clock Halt: 1 = осцилятор зупинено
constexpr uint8_t HOUR_12H     = 1u << 6;   // 1 = 12-годинний режим
constexpr uint8_t HOUR_PM      = 1u << 5;
constexpr uint8_t MASK_SEC     = 0x7F;
constexpr uint8_t MASK_MIN     = 0x7F;
constexpr uint8_t MASK_HOUR24  = 0x3F;
constexpr uint8_t MASK_HOUR12  = 0x1F;
constexpr uint8_t MASK_DOW     = 0x07;
constexpr uint8_t MASK_DATE    = 0x3F;
constexpr uint8_t MASK_MONTH   = 0x1F;
constexpr uint8_t CONTROL_DEFAULT = 0x00;  // SQW/OUT вимкнено (вихід SQ не використовуємо)
constexpr uint8_t RAM_MAGIC    = 0xA5;     // "час встановлено" - пишемо в set_time()
constexpr int     HOURS_HALF_DAY  = 12;
constexpr int     TM_YEAR_BASE    = 1900;
constexpr int     DOW_OFFSET      = 1;     // DS1307 dow 1..7, tm_wday 0..6

inline uint8_t bcd2bin(uint8_t v) { return static_cast<uint8_t>((v >> 4) * 10 + (v & 0x0F)); }
inline uint8_t bin2bcd(uint8_t v) { return static_cast<uint8_t>(((v / 10) << 4) | (v % 10)); }
} // namespace

esp_err_t init(bool& lost_power) {
    i2c_bus::Guard g;
    lost_power = false;
    uint8_t sec = 0;
    esp_err_t err = i2c_bus::read_regs(cfg::I2C_ADDR_DS1307, REG_SECONDS, &sec, 1);
    if (err != ESP_OK) {
        APP_LOGE("DS1307 not responding at 0x%02X (%s)", cfg::I2C_ADDR_DS1307, esp_err_to_name(err));
        return err;
    }
    uint8_t magic = 0;
    err = i2c_bus::read_regs(cfg::I2C_ADDR_DS1307, REG_RAM_MAGIC, &magic, 1);
    if (err != ESP_OK) return err;
    lost_power = (sec & SEC_CH) != 0 || magic != RAM_MAGIC;

    err = i2c_bus::write_reg(cfg::I2C_ADDR_DS1307, REG_CONTROL, CONTROL_DEFAULT);
    if (err != ESP_OK) return err;
    APP_LOGI("DS1307 @0x%02X ready%s", cfg::I2C_ADDR_DS1307,
             lost_power ? " (CH=1 або немає маркера: час втрачено, потрібне встановлення)" : "");
    return ESP_OK;
}

esp_err_t get_time(struct tm& t) {
    uint8_t r[LEN_TIME];
    const esp_err_t err = i2c_bus::read_regs(cfg::I2C_ADDR_DS1307, REG_SECONDS, r, sizeof(r));
    if (err != ESP_OK) return err;
    if (r[0] & SEC_CH) return ESP_ERR_INVALID_STATE;   // годинник стоїть - час недостовірний

    t = {};
    t.tm_sec  = bcd2bin(r[0] & MASK_SEC);
    t.tm_min  = bcd2bin(r[1] & MASK_MIN);
    if (r[2] & HOUR_12H) {
        int h = bcd2bin(r[2] & MASK_HOUR12) % HOURS_HALF_DAY;
        t.tm_hour = (r[2] & HOUR_PM) ? h + HOURS_HALF_DAY : h;
    } else {
        t.tm_hour = bcd2bin(r[2] & MASK_HOUR24);
    }
    t.tm_wday = bcd2bin(r[3] & MASK_DOW) - DOW_OFFSET;
    t.tm_mday = bcd2bin(r[4] & MASK_DATE);
    t.tm_mon  = bcd2bin(r[5] & MASK_MONTH) - 1;
    t.tm_year = cfg::BASE_YEAR + bcd2bin(r[6]) - TM_YEAR_BASE;
    return ESP_OK;
}

esp_err_t set_time(const struct tm& t) {
    i2c_bus::Guard g;
    const int year2 = t.tm_year + TM_YEAR_BASE - cfg::BASE_YEAR;   // 0..99
    const uint8_t r[LEN_TIME] = {
        static_cast<uint8_t>(bin2bcd(static_cast<uint8_t>(t.tm_sec)) & ~SEC_CH),  // CH=0 -> старт
        bin2bcd(static_cast<uint8_t>(t.tm_min)),
        bin2bcd(static_cast<uint8_t>(t.tm_hour)),                  // 24h: біт 6 = 0
        bin2bcd(static_cast<uint8_t>(t.tm_wday + DOW_OFFSET)),
        bin2bcd(static_cast<uint8_t>(t.tm_mday)),
        bin2bcd(static_cast<uint8_t>(t.tm_mon + 1)),
        bin2bcd(static_cast<uint8_t>(year2)),
    };
    esp_err_t err = i2c_bus::write_regs(cfg::I2C_ADDR_DS1307, REG_SECONDS, r, sizeof(r));
    if (err != ESP_OK) return err;
    return i2c_bus::write_reg(cfg::I2C_ADDR_DS1307, REG_RAM_MAGIC, RAM_MAGIC);
}

} // namespace ds1307
