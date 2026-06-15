#include "controller.h"

#include "math_helper.h"

#include <string.h>
#include <math.h>

void lqr_init(lqr_t *lqr, float mass, float gravity) {
    memset(lqr, 0, sizeof(*lqr));

    lqr->mass = mass;
    lqr->gravity = gravity;

    const float K[4][12] = {
        {
            -1.50756809e-14f, -5.66405761e-14f,  2.16044134f,
            4.72793809e-15f, -7.16848255e-14f,  1.34077511f,
            2.41452593e-13f, -2.90084018e-15f, -3.52570756e-14f,
            1.55564696e-15f, -1.64297751e-17f, -3.33431117e-16f
        },
        {
            -1.21321809e-14f, -3.41392410e-01f,  4.57049143e-14f,
            -7.84747079e-15f, -4.99434033e-01f,  1.82325899e-14f,
            1.90925086f,      -1.81457262e-14f,  7.98057034e-16f,
            3.62845225e-01f, -1.10793203e-16f, -1.57664970e-16f
        },
        {
            3.41392410e-01f,  9.27062651e-15f, -1.25985143e-14f,
            4.99434033e-01f,  1.79677952e-15f, -1.20312279e-16f,
            -1.66476491e-15f,  1.90925086f,      3.13010877e-16f,
            -2.93765142e-17f,  3.62845225e-01f, -7.73464314e-17f
        },
        {
            -1.93161756e-15f,  2.61108877e-15f, -1.52280755e-14f,
            -3.23279409e-15f,  2.40824412e-15f, -4.00478385e-15f,
            1.75554243e-15f, -1.50151200e-14f,  5.51496217e-01f,
            -7.16572349e-17f, -1.14003571e-16f,  5.59439019e-01f
        }
    };

    memcpy(lqr->K, K, sizeof(lqr->K));
}

void lqr_update(lqr_t *lqr, const float current_state[12]) {
    float error[12];

    for (int i = 0; i < 12; i++) {
        error[i] = lqr->target_state[i] - current_state[i];
    }

    float u[4] = {0};

    for (int row = 0; row < 4; row++) {
        for (int col = 0; col < 12; col++) {
            u[row] += lqr->K[row][col] * error[col];
        }
    }

    lqr->thrust = u[0] + (lqr->mass * lqr->gravity);
    lqr->roll_torque = u[1];
    lqr->pitch_torque = u[2];
    lqr->yaw_torque = u[3];
}

float force_to_throttle(float force) {
    static const float kt = 1e-6f;
    static const float max_ang_vel = 20e3f * 0.10472f;

    float max_thrust = kt * max_ang_vel * max_ang_vel;

    force = clampf(force, 0.0f, max_thrust);

    return sqrtf(force / max_thrust);
}

void lqr_motor_mix(float thrust, float roll_torque, float pitch_torque, float yaw_torque, float motor_throttle[4]) {
    static const float width = 0.2f;
    static const float b_kt_ratio = 2e-8f / 1e-6f;

    float delta_roll = roll_torque / (4.0f * width);
    float delta_pitch = pitch_torque / (4.0f * width);
    float delta_yaw = yaw_torque / (4.0f * b_kt_ratio);

    thrust *= 0.25f;

    motor_throttle[0] = force_to_throttle(thrust - delta_pitch + delta_yaw + delta_roll); // FR
    motor_throttle[1] = force_to_throttle(thrust - delta_pitch - delta_yaw - delta_roll); // FL
    motor_throttle[2] = force_to_throttle(thrust + delta_pitch - delta_yaw + delta_roll); // BR
    motor_throttle[3] = force_to_throttle(thrust + delta_pitch + delta_yaw - delta_roll); // BL
}