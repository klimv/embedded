/*
 * [Periph] Реалізація драйвера BME280.
 *
 * Чому не можна читати "сирі" дані: АЦП BME280 віддає 20-бітні (T, P) та
 * 16-бітне (H) значення, які без індивідуальних заводських коефіцієнтів
 * (trim-регістри 0x88..0xA1, 0xE1..0xE7) нічого не означають. Компенсація
 * нижче - цілочисельні формули з даташиту.
 */
#include "bme280.h"
#include "i2c_bus.h"
#include "config.h"
#include "../logic/log_format.h"

namespace bme280 {

namespace {

// ---------- Карта регістрів (даташит BME280, табл. 18) ----------
constexpr uint8_t REG_CALIB_TP     = 0x88; // dig_T1..dig_P9 (24 байти) + 0xA0 resv
constexpr uint8_t REG_CALIB_H1     = 0xA1; // dig_H1
constexpr uint8_t REG_CHIP_ID      = 0xD0;
constexpr uint8_t REG_RESET        = 0xE0;
constexpr uint8_t REG_CALIB_H2     = 0xE1; // dig_H2..dig_H6 (7 байт)
constexpr uint8_t REG_CTRL_HUM     = 0xF2;
constexpr uint8_t REG_STATUS       = 0xF3;
constexpr uint8_t REG_CTRL_MEAS    = 0xF4;
constexpr uint8_t REG_CONFIG       = 0xF5;
constexpr uint8_t REG_DATA         = 0xF7; // press[3] temp[3] hum[2]

constexpr uint8_t CHIP_ID_BME280   = 0x60;
constexpr uint8_t CHIP_ID_BMP280   = 0x58; // Частий "фейк" - без вологості
constexpr uint8_t RESET_CMD        = 0xB6;
constexpr uint8_t STATUS_MEASURING = 1u << 3;
constexpr uint8_t STATUS_IM_UPDATE = 1u << 0;

constexpr size_t  LEN_CALIB_TP     = 24;
constexpr size_t  LEN_CALIB_H      = 7;
constexpr size_t  LEN_DATA         = 8;

// Oversampling x1 (код 0b001), filter off, forced mode (0b01)
constexpr uint8_t OSRS_X1          = 0b001;
constexpr uint8_t MODE_FORCED      = 0b01;
constexpr uint8_t SHIFT_OSRS_T     = 5;
constexpr uint8_t SHIFT_OSRS_P     = 2;
constexpr uint8_t CTRL_MEAS_FORCED = (OSRS_X1 << SHIFT_OSRS_T) | (OSRS_X1 << SHIFT_OSRS_P) | MODE_FORCED;
constexpr uint8_t CTRL_HUM_X1      = OSRS_X1;
constexpr uint8_t CONFIG_FILTER_OFF = 0x00;

constexpr uint32_t STARTUP_MS      = 3;    // t_startup після reset (2 мс + запас)
constexpr uint32_t POLL_STEP_MS    = 2;
constexpr float    PA_PER_HPA      = 100.0f;
constexpr float    TEMP_SCALE      = 100.0f;   // T у 0.01 °C
constexpr float    HUM_SCALE       = 1024.0f;  // H у Q22.10
constexpr float    PRESS_Q24_8     = 256.0f;   // P у Q24.8 Па

struct Calib {
    uint16_t T1; int16_t T2, T3;
    uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
    uint8_t  H1; int16_t H2; uint8_t H3; int16_t H4, H5; int8_t H6;
};

uint8_t s_addr  = cfg::I2C_ADDR_BME280;
bool    s_ready = false;
Calib   s_cal{};
int32_t s_t_fine = 0;

inline uint16_t u16le(const uint8_t* b) { return static_cast<uint16_t>(b[0] | (b[1] << 8)); }
inline int16_t  s16le(const uint8_t* b) { return static_cast<int16_t>(u16le(b)); }

esp_err_t load_calibration() {
    uint8_t tp[LEN_CALIB_TP];
    uint8_t h1 = 0;
    uint8_t h[LEN_CALIB_H];

    esp_err_t err = i2c_bus::read_regs(s_addr, REG_CALIB_TP, tp, sizeof(tp));
    if (err != ESP_OK) return err;
    err = i2c_bus::read_regs(s_addr, REG_CALIB_H1, &h1, 1);
    if (err != ESP_OK) return err;
    err = i2c_bus::read_regs(s_addr, REG_CALIB_H2, h, sizeof(h));
    if (err != ESP_OK) return err;

    s_cal.T1 = u16le(&tp[0]);  s_cal.T2 = s16le(&tp[2]);  s_cal.T3 = s16le(&tp[4]);
    s_cal.P1 = u16le(&tp[6]);  s_cal.P2 = s16le(&tp[8]);  s_cal.P3 = s16le(&tp[10]);
    s_cal.P4 = s16le(&tp[12]); s_cal.P5 = s16le(&tp[14]); s_cal.P6 = s16le(&tp[16]);
    s_cal.P7 = s16le(&tp[18]); s_cal.P8 = s16le(&tp[20]); s_cal.P9 = s16le(&tp[22]);

    s_cal.H1 = h1;
    s_cal.H2 = s16le(&h[0]);
    s_cal.H3 = h[2];
    // H4/H5 - 12-бітні знакові, "розмазані" по 0xE4..0xE6
    s_cal.H4 = static_cast<int16_t>((static_cast<int8_t>(h[3]) << 4) | (h[4] & 0x0F));
    s_cal.H5 = static_cast<int16_t>((static_cast<int8_t>(h[5]) << 4) | (h[4] >> 4));
    s_cal.H6 = static_cast<int8_t>(h[6]);

    if (s_cal.T1 == 0 || s_cal.P1 == 0) {   // P1=0 -> ділення на 0 у компенсації
        APP_LOGE("BME280 calibration invalid (T1=%u P1=%u)", s_cal.T1, s_cal.P1);
        return ESP_ERR_INVALID_CRC;
    }
    return ESP_OK;
}

// ---------- Компенсація (Bosch BME280 datasheet, розд. 4.2.3) ----------
int32_t compensate_T(int32_t adc_T) {
    int32_t var1 = ((((adc_T >> 3) - (static_cast<int32_t>(s_cal.T1) << 1))) * s_cal.T2) >> 11;
    int32_t var2 = (((((adc_T >> 4) - static_cast<int32_t>(s_cal.T1)) *
                      ((adc_T >> 4) - static_cast<int32_t>(s_cal.T1))) >> 12) * s_cal.T3) >> 14;
    s_t_fine = var1 + var2;
    return (s_t_fine * 5 + 128) >> 8;                     // 0.01 °C
}

uint32_t compensate_P(int32_t adc_P) {
    int64_t var1 = static_cast<int64_t>(s_t_fine) - 128000;
    int64_t var2 = var1 * var1 * s_cal.P6;
    var2 = var2 + ((var1 * s_cal.P5) << 17);
    var2 = var2 + (static_cast<int64_t>(s_cal.P4) << 35);
    var1 = ((var1 * var1 * s_cal.P3) >> 8) + ((var1 * s_cal.P2) << 12);
    var1 = (((static_cast<int64_t>(1) << 47) + var1) * s_cal.P1) >> 33;
    if (var1 == 0) return 0;
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (static_cast<int64_t>(s_cal.P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (static_cast<int64_t>(s_cal.P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (static_cast<int64_t>(s_cal.P7) << 4);
    return static_cast<uint32_t>(p);                      // Па у Q24.8
}

uint32_t compensate_H(int32_t adc_H) {
    int32_t v = s_t_fine - 76800;
    v = (((((adc_H << 14) - (static_cast<int32_t>(s_cal.H4) << 20) -
            (static_cast<int32_t>(s_cal.H5) * v)) + 16384) >> 15) *
         (((((((v * s_cal.H6) >> 10) * (((v * s_cal.H3) >> 11) + 32768)) >> 10) + 2097152) *
            s_cal.H2 + 8192) >> 14));
    v = v - (((((v >> 15) * (v >> 15)) >> 7) * s_cal.H1) >> 4);
    v = (v < 0) ? 0 : v;
    v = (v > 419430400) ? 419430400 : v;
    return static_cast<uint32_t>(v >> 12);                // %RH у Q22.10
}

} // namespace

esp_err_t init(uint8_t addr) {
    i2c_bus::Guard g;      // уся послідовність ініціалізації - атомарно
    s_addr  = addr;
    s_ready = false;

    uint8_t id = 0;
    esp_err_t err = i2c_bus::read_regs(s_addr, REG_CHIP_ID, &id, 1);
    if (err != ESP_OK) {
        APP_LOGE("BME280 not responding at 0x%02X (%s)", s_addr, esp_err_to_name(err));
        return err;
    }
    if (id == CHIP_ID_BMP280) {
        APP_LOGE("Chip-id 0x%02X = BMP280 (без датчика вологості!), очікувався BME280", id);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (id != CHIP_ID_BME280) {
        APP_LOGE("BME280 wrong chip-id 0x%02X (expected 0x%02X)", id, CHIP_ID_BME280);
        return ESP_ERR_INVALID_VERSION;
    }

    err = i2c_bus::write_reg(s_addr, REG_RESET, RESET_CMD);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(STARTUP_MS));

    // Дочекатися копіювання NVM -> trim-регістри
    uint8_t status = STATUS_IM_UPDATE;
    const uint32_t t0 = millis();
    while (status & STATUS_IM_UPDATE) {
        err = i2c_bus::read_regs(s_addr, REG_STATUS, &status, 1);
        if (err != ESP_OK) return err;
        if (millis() - t0 > cfg::BME_MEAS_TIMEOUT_MS) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(POLL_STEP_MS));
    }

    err = load_calibration();
    if (err != ESP_OK) return err;

    // ctrl_hum має бути записаний ДО ctrl_meas (інакше не застосується)
    err = i2c_bus::write_reg(s_addr, REG_CTRL_HUM, CTRL_HUM_X1);
    if (err != ESP_OK) return err;
    err = i2c_bus::write_reg(s_addr, REG_CONFIG, CONFIG_FILTER_OFF);
    if (err != ESP_OK) return err;

    s_ready = true;
    APP_LOGI("BME280 @0x%02X ready (chip-id 0x%02X, forced mode, osrs x1)", s_addr, id);
    return ESP_OK;
}

esp_err_t read(Measurement& out) {
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    i2c_bus::Guard g;      // trigger -> poll -> read не можна переривати

    // 1. Запустити одне вимірювання
    esp_err_t err = i2c_bus::write_reg(s_addr, REG_CTRL_MEAS, CTRL_MEAS_FORCED);
    if (err != ESP_OK) { s_ready = false; return err; }

    // 2. Дочекатися завершення (типово ~8 мс для x1/x1/x1)
    uint8_t status = STATUS_MEASURING;
    const uint32_t t0 = millis();
    do {
        vTaskDelay(pdMS_TO_TICKS(POLL_STEP_MS));
        err = i2c_bus::read_regs(s_addr, REG_STATUS, &status, 1);
        if (err != ESP_OK) return err;
        if (millis() - t0 > cfg::BME_MEAS_TIMEOUT_MS) {
            APP_LOGE("BME280 measurement timeout");
            return ESP_ERR_TIMEOUT;
        }
    } while (status & STATUS_MEASURING);

    // 3. Burst-читання 0xF7..0xFE (атомарний знімок усіх трьох величин)
    uint8_t d[LEN_DATA];
    err = i2c_bus::read_regs(s_addr, REG_DATA, d, sizeof(d));
    if (err != ESP_OK) return err;

    const int32_t adc_P = (static_cast<int32_t>(d[0]) << 12) | (d[1] << 4) | (d[2] >> 4);
    const int32_t adc_T = (static_cast<int32_t>(d[3]) << 12) | (d[4] << 4) | (d[5] >> 4);
    const int32_t adc_H = (static_cast<int32_t>(d[6]) << 8)  |  d[7];

    // Значення 0x80000 / 0x8000 = "вимірювання пропущене" (skipped)
    constexpr int32_t ADC_TP_SKIPPED = 0x80000;
    constexpr int32_t ADC_H_SKIPPED  = 0x8000;
    if (adc_T == ADC_TP_SKIPPED || adc_P == ADC_TP_SKIPPED || adc_H == ADC_H_SKIPPED) {
        APP_LOGE("BME280 returned 'skipped' raw values - sensor not configured");
        return ESP_ERR_INVALID_RESPONSE;
    }

    out.temp_c    = compensate_T(adc_T) / TEMP_SCALE;  // T першою: рахує t_fine
    out.press_hpa = compensate_P(adc_P) / PRESS_Q24_8 / PA_PER_HPA;
    out.hum_pct   = compensate_H(adc_H) / HUM_SCALE;
    return ESP_OK;
}

bool is_ready() { return s_ready; }

} // namespace bme280
