/*
 * [Logic] PI-регулятор температури (зворотний зв'язок):
 *        вхід - виміряна T, вихід - ШІМ "вентилятора" 0..100 %.
 *
 *   e(t)  = T - T_set                    (охолодження: гаряче -> більше обертів)
 *   I    += e*dt        (anti-windup: інтеграл не росте, коли вихід у насиченні)
 *   u     = Kp*e + Ki*I,  u обмежено 0..100 %
 */
#pragma once
#include <stdint.h>

class PiController {
public:
    // Один крок регулятора. temp_valid=false -> безпечний вихід (FAILSAFE_DUTY).
    float step(bool temp_valid, float temp_c, float t_set, float kp, float ki, float dt_s);
    void  reset() { integral_ = 0.0f; }
    float integral() const { return integral_; }

private:
    float integral_ = 0.0f;
};
