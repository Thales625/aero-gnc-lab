#include "controller.h"

#include "math_helper.h"

#include <string.h>
#include <math.h>

void lqr_init(lqr_t *lqr, float mass, float gravity) {
    memset(lqr, 0, sizeof(*lqr));

    lqr->mass = mass;
    lqr->gravity = gravity;

    const float K[4][12] = {
        {2.35348652e-15f, -4.34473433e-14f, 6.96253142e-01f, -2.28954273e-17f, -3.00597342e-14f, 6.12743783e-01f, 1.22658131e-13f, 7.92674657e-16f, 2.78189346e-15f, 1.55761255e-15f, 6.70370234e-17f, -3.66686429e-17f},
        {1.56714231e-14f, -2.09286426e-01f, 2.94072259e-14f, 7.58350825e-16f, -3.07642127e-01f, 4.76079811e-14f, 1.19159318e+00f, -1.60329603e-14f, 1.84710730e-15f, 2.30704520e-01f, -2.22382379e-16f, 2.25890986e-16f},
        {2.09286426e-01f, -5.38524098e-15f, 9.69955983e-15f, 3.07642127e-01f, 8.37072480e-17f, 3.20194504e-15f, -6.88738301e-15f, 1.19159318e+00f, 1.68608588e-15f, -1.76521021e-16f, 2.30704520e-01f, -6.49751864e-16f},
        {-6.59399161e-15f, -3.29337790e-15f, 2.02943759e-16f, -8.84799190e-15f, -2.00379929e-15f, -1.26343804e-15f, 7.65822628e-15f, -2.79464971e-14f, 2.58565200e-01f, 1.46292581e-16f, -4.67379681e-16f, 2.66445127e-01f}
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