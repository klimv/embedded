/*
 * [Logic] PI-регулятор. Рахуємо похибку e = T - T_set, з неї пропорційну частину
 * (Kp*e) та інтегральну (Ki * сума похибок). Результат обрізаємо до 0..100 %.
 * Anti-windup: якщо вихід уже впирається в 0 або 100 %, інтеграл не накопичуємо,
 * інакше регулятор потім довго "відходить".
 */
#include "controller.h"
#include <math.h>
#include "config.h"

float PiController::step(bool temp_valid, float temp_c, float t_set, float kp, float ki, float dt_s) {
    if (!temp_valid || !isfinite(temp_c) || !(dt_s > 0.0f)) {
        return cfg::FAILSAFE_DUTY_PCT;          // немає зворотного зв'язку -> безпечний режим
    }
    const float e = temp_c - t_set;
    const float candidate_i = integral_ + e * dt_s;
    const float u_unsat = kp * e + ki * candidate_i;

    // Anti-windup: інтегруємо лише тоді, коли це не заганяє вихід глибше в насичення.
    const bool sat_hi = u_unsat > cfg::DUTY_MAX_PCT && e > 0.0f;
    const bool sat_lo = u_unsat < cfg::DUTY_MIN_PCT && e < 0.0f;
    if (!sat_hi && !sat_lo) integral_ = candidate_i;

    // Обмеження самого інтегралу (додатковий захист від переповнення)
    if (ki > 0.0f) {
        const float i_max = cfg::DUTY_MAX_PCT / ki;
        integral_ = fminf(fmaxf(integral_, -i_max), i_max);
    }

    const float u = kp * e + ki * integral_;
    return fminf(fmaxf(u, cfg::DUTY_MIN_PCT), cfg::DUTY_MAX_PCT);
}
