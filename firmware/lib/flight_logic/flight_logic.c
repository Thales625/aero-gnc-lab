#include "flight_logic.h"

#include <math.h>

#include "kalman.h"

#ifdef SIMULATION_BUILD
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
static sim_log_callback_t sim_log_cb = NULL;
void flight_logic_set_sim_logger(sim_log_callback_t cb) {
    sim_log_cb = cb;
}
void sim_log_internal(const char *fmt, ...) {
    if (!sim_log_cb) return;

    char buffer[256];

    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    sim_log_cb(buffer);
}
#else
#include "esp_log.h"
static const char* TAG = "flight_logic";
#endif

void flight_logic_init(flight_logic_t *core) {
    core->state.phase = PHASE_WAITING;
    core->state.target_thrust = 0.0f;
    core->state.target_ang_vel.x = core->state.target_ang_vel.y = core->state.target_ang_vel.z = 0.0f;
    core->armed = false;
    core->state.rotor_cmd[0] = core->state.rotor_cmd[1] = core->state.rotor_cmd[2] = core->state.rotor_cmd[3] = 0.0f;
}

void flight_logic_update(flight_logic_t *core) {
    static uint32_t ut_0 = 0;

    // SIM_LOG("|ACCEL|: %f", sqrtf(core->state.accel.x*core->state.accel.x + core->state.accel.y*core->state.accel.y + core->state.accel.z*core->state.accel.z));

    switch (core->state.phase) {
        case PHASE_WAITING:
            if (core->armed) {
                ut_0 = core->state.ut;
                core->state.phase = PHASE_FLIGHT;
            }
            break;

        case PHASE_FLIGHT:
            core->state.rotor_cmd[0] = .30f;
            core->state.rotor_cmd[1] = .30f;
            core->state.rotor_cmd[2] = .30f;
            core->state.rotor_cmd[3] = .30f;

            if (!core->armed) {
                core->state.phase = PHASE_AUTO_LAND;
                break;
            }

            if (core->state.ut - ut_0 > 10000) {
                core->state.phase = PHASE_AUTO_LAND;
            }
            break;

        case PHASE_AUTO_LAND:
            break;
    }
}