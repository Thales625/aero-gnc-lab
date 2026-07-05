#include "controller.h"

#include "math_helper.h"

#include <string.h>
#include <math.h>

void lqr_init(lqr_t *lqr, float mass, float gravity) {
    memset(lqr, 0, sizeof(*lqr));

    lqr->mass = mass;
    lqr->gravity = gravity;

    const float K[4][12] = {
        {4.43122739e-15f, 2.81644992e-15f, 7.04922576e-01f, 1.82590830e-15f, 2.00636483e-14f, 6.17537204e-01f, -1.24610773e-13f, 3.62311566e-15f, 7.15223947e-14f, -1.81236661e-15f, 3.02125537e-17f, 1.79102568e-15f},
        {7.09594826e-14f, -2.90634662e-01f, -5.76919018e-14f, 3.85637434e-14f, -4.25808121e-01f, -8.44520419e-14f, 1.63386515e+00f, -3.50578848e-14f, 4.41046447e-15f, 3.12260947e-01f, -5.82678517e-16f, 1.55638841e-15f},
        {2.90634662e-01f, 4.70558633e-14f, -1.39616529e-15f, 4.25808121e-01f, 5.88028901e-14f, 1.32867188e-15f, -2.80759607e-14f, 1.63386515e+00f, -1.21957273e-14f, -5.75060419e-16f, 3.12260947e-01f, -2.81724376e-15f},
        {-1.98585267e-14f, 6.76765425e-14f, 1.78861694e-14f, -3.27913385e-14f, 1.65927027e-14f, 4.30054684e-14f, 2.54450161e-14f, -1.25188532e-13f, 3.03674650e-01f, 8.01542245e-16f, -1.52749823e-15f, 3.11571962e-01f}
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