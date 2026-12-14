/*
 * [Reliability] Автомат станів INIT / RUN / I2C_ERROR / RECOVERY.
 * transition() змінює стан, пише про це в лог і перемикає світлодіоди
 * (RUN - зелений, помилка - червоний).
 */
#include "fsm.h"
#include <atomic>
#include "config.h"
#include "../logic/log_format.h"
#include "../periph/gpio_io.h"

namespace fsm {

namespace {
std::atomic<SystemState> s_state{SystemState::INIT};
std::atomic<uint32_t>    s_err_entries{0};
std::atomic<uint32_t>    s_recoveries{0};

void apply_leds(SystemState s) {
    const bool ok = (s == SystemState::RUN);
    gpio_io::led_ok(ok);
    gpio_io::led_err(!ok && s != SystemState::INIT);
}
} // namespace

SystemState state() { return s_state.load(); }

void transition(SystemState to, const char* reason) {
    const SystemState from = s_state.exchange(to);
    if (from == to) return;

    if (to == SystemState::I2C_ERROR && s_err_entries.load() < cfg::ERR_CNT_MAX) ++s_err_entries;
    if (from == SystemState::RECOVERY && to == SystemState::RUN && s_recoveries.load() < cfg::ERR_CNT_MAX) ++s_recoveries;

    apply_leds(to);
    if (to == SystemState::RUN) {
        APP_LOGI("STATE %s -> %s (%s)", logx::state_name(from), logx::state_name(to), reason);
    } else {
        APP_LOGW("STATE %s -> %s (%s)", logx::state_name(from), logx::state_name(to), reason);
    }
}

uint32_t error_entries() { return s_err_entries.load(); }
uint32_t recoveries_ok() { return s_recoveries.load(); }

} // namespace fsm
