#include "flight_logic.h"

#include "kalman.h"
#include "controller.h"

#include <string.h>

#define LQR_SAMPLING 1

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
#endif

void flight_logic_init(flight_logic_t *core) {
    memset(core, 0, sizeof(*core));

    kalman_init(&core->state.kalman,
        (float[]){
            0.f, 0.f, 0.f,
            0.f, 0.f, 0.f,
            1.f, 0.f, 0.f, 0.f,
            0.f, 0.f, 0.f
        }
    );
    lqr_init(&core->state.controller, 0.2f, 9.81f);
}

void flight_logic_update(flight_logic_t *core) {
    static float model_state[12];
    static float motor_throttle[4];
    static uint32_t lqr_counter = 0;
    // static uint32_t last_ut = 0;
    // static float prev_altitude_baro = 0.0f;

    /*
    if (last_ut == 0) {
        last_ut = core->state.ut;
        return;
    }

    // float dt = (core->state.ut - last_ut) * 0.001f;
    last_ut = core->state.ut;
    */

    // navigation
    // kalman_predict(&core->state.kalman, dt, &core->state.accel, &core->state.ang_vel);
    // kalman_update_accel(&core->state.kalman, &core->state.accel);
    /*
    if (core->state.altitude_baro != prev_altitude_baro) {
        kalman_update_baro(&core->state.kalman, core->state.altitude_baro);
        prev_altitude_baro = core->state.altitude_baro;
    }
    */

    // LOG("|ACCEL|^2: %f", core->state.accel.x*core->state.accel.x + core->state.accel.y*core->state.accel.y + core->state.accel.z*core->state.accel.z);
    // LOG("PHASE: %d", core->state.phase);

    switch (core->state.phase) {
        case PHASE_WAITING:
            // command throttle
            core->state.rotor_cmd[0] = 0.0f;
            core->state.rotor_cmd[1] = 0.0f;
            core->state.rotor_cmd[2] = 0.0f;
            core->state.rotor_cmd[3] = 0.0f;
            if (core->armed) {
                core->state.phase = PHASE_FLIGHT;
            }
            break;

        case PHASE_FLIGHT:
            if (!core->armed) {
                core->state.phase = PHASE_WAITING;
                break;
            }

            // control
            if (++lqr_counter >= LQR_SAMPLING){
                lqr_counter = 0;

                kalman_model_state(&core->state.kalman, &core->state.ang_vel, model_state);
                lqr_update(&core->state.controller, model_state);
                lqr_motor_mix(core->state.controller.thrust, core->state.controller.roll_torque, core->state.controller.pitch_torque, core->state.controller.yaw_torque, motor_throttle);

                // command throttle
                core->state.rotor_cmd[0] = motor_throttle[0];
                core->state.rotor_cmd[1] = motor_throttle[1];
                core->state.rotor_cmd[2] = motor_throttle[2];
                core->state.rotor_cmd[3] = motor_throttle[3];
            }
            break;

        case PHASE_AUTO_LAND:
            // command throttle
            core->state.rotor_cmd[0] = 0.0f;
            core->state.rotor_cmd[1] = 0.0f;
            core->state.rotor_cmd[2] = 0.0f;
            core->state.rotor_cmd[3] = 0.0f;
            break;

        default:
            break;
    }
}