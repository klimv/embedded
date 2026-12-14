# Environment Logger - ESP32-S3 + BME280 + DS1307 (Tiny RTC)

Фінальний проєкт курсу Embedded. Логер кожні 5 с (апаратний таймер, без `delay()`)
зчитує температуру, вологість і тиск з **BME280**, освітленість з фоторезистора **GL5516**
(ADC), прив'язує запис до часу **DS1307** і асинхронно виводить його в UART 115200.
PI-регулятор керує ШІМ-виходом «вентилятора» за температурою. Task Watchdog,
обробка I2C NACK (retry×3 → bus reset → reinit) і state machine не дають системі
«замерзнути».

**Dual-use:** бортові рекордери (БПЛА, бронетехніка), ambient-сенсори ECU,
моніторинг мікроклімату серверних і фармскладів.

---

## 1. Компоненти

| Компонент | Призначення |
|---|---|
| ESP32-S3 N16R8 DevKit | MCU: I2C master, UART, GPTimer, LEDC, ADC, Task WDT |
| BME280 (I2C 0x76) | T ±0.5 °C, H ±3 %, P ±1 гПа |
| Tiny RTC: DS1307 (I2C 0x68) + AT24C32 (0x50) | RTC (кварц 32 кГц, ~±20 ppm); fallback - внутрішній годинник ESP32 |
| GL5516 + 10 кОм | Дільник напруги → ADC1_CH0 |
| 6× 10 кОм | SDA/SCL → GND, на кожну лінію 10k ∥ (10k+10k) = 6.67 кОм: з 4.7 кОм→5 В на Tiny RTC дають «1» ≈ 2.9 В |
| LED зелений / червоний + 2× 220 Ом | Статус OK / ERROR |
| LED (або MOSFET + вентилятор) + 220 Ом | ШІМ-вихід PI-регулятора |
| Модуль кнопки (GND/OUT/VCC) | Коротко - скинути ERR, довго (≥2 с) - WDT-тест |

>  BME280 - лише **3.3 В**. DS1307 потребує **5 В** на VCC (мінімум 4.5 В), але лінії SDA/SCL мають підтягуватися **тільки до 3.3 В**: піни ESP32-S3 не витримують 5 В. Власні підтяжки Tiny RTC (4.7 кОм) тягнуть SDA/SCL до 5 В, тому на кожну лінію додано опір **10k ∥ (10k+10k) = 6.67 кОм до GND**: подільник дає «1» ≈ 5·6.67/(4.7+6.67) ≈ 2.9 В (вище VIH ESP32-S3 2.48 В і BME280 2.31 В, нижче 3.6 В). Окремих підтяжок до 3.3 В немає. Перед підключенням ESP32 обов'язково виміряти SDA/SCL: 2.8–3.3 В. Деталі - у `breadboard/wiring_steps.md`.
>  Модуль Tiny RTC має схему заряду для акумулятора **LIR2032**. Звичайну батарейку **CR2032** заряджати не можна: або вийняти її, або доопрацювати модуль (див. wiring_steps.md).

## 2. GPIO-мапа

| Сигнал | GPIO | Примітка |
|---|---|---|
| I2C SDA | 8 | 4.7 кОм → 5 В (на Tiny RTC) + 6.67 кОм → GND ⇒ «1» ≈ 2.9 В |
| I2C SCL | 9 | те саме, 100 кГц (межа DS1307) |
| UART0 TX / RX | 43 / 44 | лог + CLI, 115200 8N1 |
| LED_OK (зелений) | 4 | активний HIGH, 220 Ом → GND |
| LED_ERR (червоний) | 5 | активний HIGH, 220 Ом → GND |
| BUTTON | 6 | OUT модуля кнопки (VCC = 3.3 В), `BTN_ACTIVE_HIGH` у config.h (за замовч. натиснуто = HIGH, INPUT_PULLDOWN) |
| FAN_PWM | 7 | LEDC 5 кГц, 10 біт |
| LDR (ADC1_CH0) | 1 | 3V3 → GL5516 → вузол → 10 кОм → GND |

```
                                  3V3            5V (VCC Tiny RTC)
                                   │              │  на модулі: 4.7k→5V на SDA і SCL
                               ┌───┴───┐      ┌───┴────┐        GL5516
                               │BME280 │      │DS1307  │      3V3─[LDR]─┐
 GPIO8 SDA ──────┬─────────────┤SDA    ├──────┤SDA     │                ├── GPIO1 (ADC)
 GPIO9 SCL ──────┼──┬──────────┤SCL    ├──────┤SCL     │      GND─[10k]─┘
               [6.7k][6.7k]    │SDO=GND│      │        │
                 │  │          │CSB=3V3│      │        │
                GND GND   GND ─┴───────┘ GND ─┴────────┘
   6.7k = 10k ∥ (10k+10k);  «1» на шині = 5 В · 6.67 / (4.7 + 6.67) ≈ 2.9 В
 GPIO4 ──[220]──▶|── GND  (LED OK, зелений)
 GPIO5 ──[220]──▶|── GND  (LED ERR, червоний)
 GPIO7 ──[220]──▶|── GND  (FAN PWM / або затвор MOSFET)
 GPIO6 ── OUT [модуль кнопки] VCC=3V3, GND
```
Принципова схема та PCB - у KiCad-проєкті (окрема тека).

## 3. Архітектура

### 3.1 Три шари коду

```
src/
├── main.cpp                 setup(): периферія → WDT → задачі; loop() видаляє себе
├── periph/        ── Periph: тільки "залізо", без бізнес-логіки
│   ├── i2c_bus.*            Wire + рекурсивний mutex, retry×3, bus recovery (9 SCL + STOP)
│   ├── bme280.*             chip-id, trim-регістри, forced mode, компенсація Bosch
│   ├── ds1307.*             BCD-регістри часу, біт CH, маркер у NVRAM
│   ├── light_sensor.*       ADC → R → люкси, 2-точкове калібрування
│   ├── gpio_io.*            LED, LEDC PWM, кнопка (GPIO ISR + debounce)
│   └── sample_timer.*       GPTimer ISR → xTaskNotifyFromISR
├── logic/         ── Logic: потоки даних і алгоритми
│   ├── log_entry.h          struct LogEntry, enum SystemState
│   ├── app.*                задачі sensor / logger / control / cli, Queue, mailbox
│   ├── log_format.*         потокобезпечний UART-вивід, форматування рядка
│   ├── controller.*         PI з anti-windup
│   ├── time_source.*        DS1307 → fallback на RTC ESP32
│   ├── settings.*           налаштування + NVS (Preferences) + валідація
│   └── cli.*                парсер команд, стійкий до "сміття"
└── reliability/   ── Reliability: виживання системи
    ├── watchdog.*           Task WDT (5 с, panic → reboot), WDT-тест
    ├── fsm.*                state machine INIT/RUN/I2C_ERROR/RECOVERY + LED
    ├── reset_info.*         esp_reset_reason(), лічильники в RTC_NOINIT
    └── perf.*               esp_timer_get_time(): min/avg/max, CPU load
include/config.h             УСІ константи: піни, адреси, таймінги, межі - без магічних чисел
```

### 3.2 Задачі FreeRTOS і потоки даних

```
 GPTimer ISR (5 с) ─notify─► sensor_task (p4) ──Queue<LogEntry>[8]──► logger_task (p2) ──► UART
                               │   I2C mutex (BME280 + DS1307)
                               └──mailbox[1] + notify──► control_task (p3) ──► LEDC PWM (PI)
 Button GPIO ISR ─notify──────────────────────────────────────▲
 UART RX ──► cli_task (p1) ──► settings (mutex + NVS) ──────────┘
```

| Задача | Пріоритет | Стек | Що робить |
|---|---|---|---|
| `sensor`  | 4 | 4096 | Чекає тік таймера; RTC + BME280 + ADC → `LogEntry`; FSM; recovery |
| `control` | 3 | 3072 | PI-регулятор по останньому записі; події кнопки |
| `logger`  | 2 | 4096 | `xQueueReceive` → `snprintf` у статичний буфер → UART |
| `cli`     | 1 | 4096 | Команди з UART, зміна налаштувань |

Усі задачі на core 1 (core 0 - системні задачі Wi-Fi/IDF), кожна підписана на Task WDT.

### 3.3 Синхронізація (відсутність race conditions)

| Спільний ресурс | Механізм |
|---|---|
| Шина I2C (BME280, DS1307, скан із CLI) | рекурсивний mutex `i2c_bus::Guard` (RAII) на всю багатокрокову транзакцію |
| UART (усі задачі логують) | mutex у `logx::write_line` - рядки не перемішуються |
| Налаштування | mutex, назовні лише копія `settings::get()` |
| Дані sensor → logger / control | `Queue` (копія `LogEntry`) і mailbox `xQueueOverwrite` |
| ISR → задачі | лише `xTaskNotifyFromISR`, без логіки в ISR |
| Лічильники, стан FSM, duty | `std::atomic` |
| Статистика perf (також з ISR) | `portENTER_CRITICAL_SAFE` |

### 3.4 State machine

```
          ┌──────┐ init OK  ┌─────┐  I2C fail (після retry×3)  ┌───────────┐
   boot → │ INIT │ ───────► │ RUN │ ─────────────────────────► │ I2C_ERROR │
          └──────┘          └─────┘ ◄───────┐                  └─────┬─────┘
             │ init fail       ▲     reinit OK                       │ наступний тік
             └─────────────────┼───────────────┐                     ▼
                               │          ┌──────────┐ ◄─────────────┘
                               └───────── │ RECOVERY │ ── fail → I2C_ERROR
                                          └──────────┘
```
LED: `RUN` - зелений; `I2C_ERROR` / `RECOVERY` - червоний. Кожен перехід пишеться в лог:
`[WARN] STATE RUN -> I2C_ERROR (ESP_ERR_NOT_FOUND)`.

## 4. Формат логу

```
[HH:MM:SS] T:23.4 H:48.0% P:1013.2 LUX:450 ERR:0 FAN:35%
```

| Поле | Значення |
|---|---|
| `[HH:MM:SS]` | Час DS1307. Зірочка `[..]*` - час із внутрішнього RTC (DS1307 недоступний) |
| `T` / `H` / `P` | °C / %RH / гПа. `ERR` замість числа - значення відсутнє або поза діапазоном |
| `LUX` | освітленість GL5516, лк |
| `ERR` | кількість невдалих I2C-транзакцій з моменту `errclr` (з насиченням) |
| `FAN` | вихід PI-регулятора, % ШІМ |
| `[I2C_ERROR]` | додається, якщо стан FSM ≠ RUN |

Приклад старту і відновлення після від'єднання BME280:
```
==== EnvLogger v1.0.0  (build Dec 15 2026 10:00:00) ====
[INFO] Reset reason: POWERON (1), boot #1, WDT resets: 0
[INFO] Task WDT: timeout 5 s, panic+reboot
[INFO] I2C scan 0x08..0x77:
[INFO]   found 0x50  AT24C32 EEPROM (на модулі Tiny RTC)
[INFO]   found 0x68  DS1307
[INFO]   found 0x76  BME280
[INFO] STATE INIT -> RUN (init OK)
[10:00:05] T:23.4 H:48.0% P:1013.2 LUX:450 ERR:0 FAN:0%
[ERROR] I2C WRITE addr=0x76 reg=0xF4: NACK ADDR (ESP_ERR_NOT_FOUND) retry 1/3
[ERROR] I2C WRITE addr=0x76 reg=0xF4: NACK ADDR (ESP_ERR_NOT_FOUND) retry 2/3
[ERROR] I2C WRITE addr=0x76 reg=0xF4: NACK ADDR (ESP_ERR_NOT_FOUND) retry 3/3
[WARN] STATE RUN -> I2C_ERROR (ESP_ERR_NOT_FOUND)
[10:00:10] T:ERR H:ERR P:ERR LUX:451 ERR:3 FAN:100% [I2C_ERROR]
[WARN] STATE I2C_ERROR -> RECOVERY (bus reset + reinit)
[WARN] I2C bus recovery #1: driver deinit + 9 SCL clocks + STOP
...  (датчик підключили назад)
[INFO] BME280 @0x76 ready (chip-id 0x60, forced mode, osrs x1)
[INFO] STATE RECOVERY -> RUN (recovered)
```
*(Текст прикладу ілюстративний; реальні рядки зняти з терміналу на демо.)*

## 5. Стратегія обробки помилок

| Ситуація | Реакція |
|---|---|
| NACK / таймаут I2C | `retry×3` з паузою 10 мс, кожна спроба → `[ERROR] ... retry n/3`, лічильник `ERR` |
| 3 спроби не вдались | FSM → `I2C_ERROR`, червоний LED, поля `T/H/P = ERR`, регулятор → failsafe 100 % |
| Наступний тік у `I2C_ERROR` | `RECOVERY`: `Wire.end()` (аналог `i2c_driver_delete`) → до 9 імпульсів SCL, поки slave не відпустить SDA → STOP → `Wire.begin()` → повна реініціалізація BME280 (chip-id, trim) |
| Лінії SDA/SCL залишились LOW | `[ERROR] I2C lines stuck LOW - перевірте pull-up / КЗ` |
| Невірний chip-id (0x58 = BMP280, інше) | Відмова ініціалізації з поясненням, а не "сміття" в лозі |
| Значення поза діапазоном BME280 (−40…85 °C, 0…100 %, 300…1100 гПа) | Поле позначається `ERR`, `[WARN] out of range` |
| DS1307 недоступний | Fallback на внутрішній RTC ESP32 (`*` у мітці часу), раз на тік тиха перевірка ACK, автоматичне повернення |
| DS1307 CH=1 / немає маркера в NVRAM / рік < 2024 | Встановлюється час збірки + підказка `time YYYY-MM-DD HH:MM:SS` |
| Черга логу переповнена | Запис відкидається, лічильник `dropped`, sensor не блокується |
| Будь-яка задача зависла > 5 с | Task WDT → panic → reboot; після старту `Reset reason: TASK_WDT`, 3 блимання червоним |
| Пошкоджене NVS | Кожне поле перевіряється, некоректне → значення за замовчуванням |
| Сміття / задовгий рядок у UART | Ігнорується з повідомленням, логування не зупиняється |

### WDT-тест
* **Кнопка ≥ 2 с** або команда **`wdt`** → задача входить у нескінченний цикл без `esp_task_wdt_reset()`.
* Через ~5 с: `E (...) task_wdt: Task watchdog got triggered...` → перезавантаження.
* Після старту: `[WARN] Reset reason: TASK_WDT (6) - система відновилась після зависання. WDT resets: 1`.

## 6. Команди CLI (UART, 115200, кінець рядка LF або CR)

| Команда | Дія |
|---|---|
| `help` | список команд |
| `status` | стан FSM, uptime, reset reason, лічильники, налаштування |
| `stats` | час виконання ділянок (мкс), CPU load, вільний стек задач, heap |
| `scan` | I2C-сканер |
| `time 2026-12-15 10:30:00` | встановити час DS1307 + системний |
| `interval 5000` | період опитування, мс (1000…60000), одразу перебудовує таймер |
| `tset 28` / `kp 20` / `ki 0.5` | параметри PI-регулятора |
| `ldr` | напруга, опір LDR, люкси |
| `cal <lux>` (двічі) | 2-точкове калібрування GL5516 |
| `errclr` | скинути лічильник ERR (= коротке натискання кнопки) |
| `defaults` | повернути налаштування за замовчуванням |
| `wdt` | WDT-тест |

Усі `set`-команди перевіряють діапазон і зберігають значення в NVS (переживають перезавантаження).

## 7. ADC і калібрування GL5516

Дільник: `3V3 → GL5516 → вузол(ADC) → 10 кОм → GND`.
`analogReadMilliVolts()` використовує заводську eFuse-калібровку ADC; 16 вибірок усереднюються.

```
R_ldr = R_fix · (Vcc − V) / V
lux   = 10 · (R10 / R_ldr)^(1/γ)          (модель фоторезистора)
```
Стартові значення з даташиту: `R10 = 7.5 кОм`, `γ = 0.5`.
**Калібрування** (люксметр у телефоні як еталон):
1. Звичайне освітлення, напр. 300 лк → `cal 300`
2. Затінити / присвітити ліхтариком, напр. 20 лк → `cal 20`
3. Прошивка обчислює `γ = ln(R1/R2) / ln(L2/L1)`, `R10 = R1·(L1/10)^γ` і зберігає в NVS.

Таблиця для звіту (заповнити на демо командою `ldr`):

| Еталон, лк | ADC, мВ | R_ldr, Ом | Логер, лк | Похибка |
|---|---|---|---|---|
| | | | | |

## 8. PI-регулятор (зворотний зв'язок)

```
e = T − T_set;   I += e·dt (anti-windup);   u = Kp·e + Ki·I;   FAN = clamp(u, 0…100 %)
```
* `dt` = період опитування; параметри змінюються з CLI.
* **Anti-windup:** інтеграл не накопичується, коли вихід у насиченні й похибка штовхає далі.
* **Failsafe:** немає валідної температури → вентилятор 100 %.
* Демо: потримати BME280 пальцями → `T` росте → `FAN` збільшується.

## 9. Продуктивність

`stats` друкує min/avg/max для: ISR таймера, фактичного періоду таймера (джитер), повного
циклу опитування, читання BME280, форматування+UART, кроку PI, а також навантаження CPU.

| Ділянка | avg, мкс | max, мкс |
|---|---|---|
| timer ISR | | |
| BME280 read | | |
| sample total | | |
| log format+tx | | |
| PI step | | |
| CPU load | | |
*(заповнити з виводу `stats` після 5+ хв роботи)*

* **DMA не використано свідомо:** I2C-транзакції ~8–26 байт раз на 5 с, UART-драйвер ESP32 має
  апаратний FIFO і кільцевий буфер - DMA не дасть виграшу, лише ускладнить код.
* **Без зайвих копій:** `LogEntry` копіюється в чергу один раз, форматування - у статичний
  буфер через `snprintf`, без `String` і heap-алокацій у циклі.


