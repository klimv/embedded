/*
 * [Reliability] Скінченний автомат стану системи.
 *
 *          +------+ init OK  +-----+  I2C fail (після 3 спроб)  +-----------+
 *  boot -> | INIT | -------> | RUN | -------------------------> | I2C_ERROR |
 *          +------+          +-----+ <-------+                  +-----+-----+
 *             | init fail       ^     reinit OK                       | bus reset
 *             +-----------------+---------------+                     v
 *                               |          +----------+ <-------------+
 *                               +--------- | RECOVERY | -- reinit fail -> I2C_ERROR
 *                                          +----------+    (повтор на наступному тіку)
 *
 * Кожен перехід логується в UART і відображається на LED:
 *   RUN -> зелений,  I2C_ERROR / RECOVERY -> червоний.
 */
#pragma once
#include "../logic/log_entry.h"

namespace fsm {

SystemState state();

// Перехід із логуванням причини (ігнорується, якщо стан той самий).
void transition(SystemState to, const char* reason);

// Скільки разів система входила в I2C_ERROR / успішно відновлювалась.
uint32_t error_entries();
uint32_t recoveries_ok();

} // namespace fsm
