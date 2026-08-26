#include "controller.h"

#include "math_helper.h"

#include <string.h>
#include <math.h>

void lqr_init(lqr_t *lqr, float mass, float gravity) {
    memset(lqr, 0, sizeof(*lqr));

    lqr->mass = mass;
    lqr->gravity = gravity;

    /*
    const float K[4][12] = {
        {4.43122739e-15f, 2.81644992e-15f, 7.04922576e-01f, 1.82590830e-15f, 2.00636483e-14f, 6.17537204e-01f, -1.24610773e-13f, 3.62311566e-15f, 7.15223947e-14f, -1.81236661e-15f, 3.02125537e-17f, 1.79102568e-15f},
        {7.09594826e-14f, -2.90634662e-01f, -5.76919018e-14f, 3.85637434e-14f, -4.25808121e-01f, -8.44520419e-14f, 1.63386515e+00f, -3.50578848e-14f, 4.41046447e-15f, 3.12260947e-01f, -5.82678517e-16f, 1.55638841e-15f},
        {2.90634662e-01f, 4.70558633e-14f, -1.39616529e-15f, 4.25808121e-01f, 5.88028901e-14f, 1.32867188e-15f, -2.80759607e-14f, 1.63386515e+00f, -1.21957273e-14f, -5.75060419e-16f, 3.12260947e-01f, -2.81724376e-15f},
        {-1.98585267e-14f, 6.76765425e-14f, 1.78861694e-14f, -3.27913385e-14f, 1.65927027e-14f, 4.30054684e-14f, 2.54450161e-14f, -1.25188532e-13f, 3.03674650e-01f, 8.01542245e-16f, -1.52749823e-15f, 3.11571962e-01f}
    };
    */
    /*
    const float K[4][9] = {
        {-1.04660332e-15f, -3.54350126e-14f, 3.15478655e-01f, 3.57556603e-13f, -3.35096215e-15f, -1.83721446e-13f, 4.57038527e-15f, 1.84583019e-16f, -4.71786635e-15f},
        {3.36639431e-14f, -2.79039938e-01f, 2.01728581e-13f, 1.30534105e+00f, 1.38353222e-13f, 1.77942719e-14f, 2.97110077e-01f, 1.62033811e-15f, -5.32700872e-16f},
        {2.79039938e-01f, -1.95385451e-15f, 9.47970336e-15f, 1.66516952e-14f, 1.30534105e+00f, 2.14548996e-14f, 1.43825227e-15f, 2.97110077e-01f, 1.96823653e-16f},
        {3.92005079e-15f, 3.26089438e-15f, -1.11057104e-13f, -2.97265095e-14f, 9.56201712e-15f, 2.97591950e-01f, -3.24237937e-16f, 9.66060137e-17f, 3.05487218e-01f}
    };
    */
    const float K[4][12] = {
        {2.36712649e-16f, -7.89306122e-14f, 7.05408223e-03f, -2.19172701e-15f, -7.62382620e-15f, 3.19909026e-01f, 2.19474313e-13f, -2.15565573e-14f, -3.66419577e-14f, 2.65393646e-15f, -3.13520352e-16f, -7.65684637e-16f},
        {4.69349142e-15f, -2.78681383e-03f, 7.34761131e-14f, 1.99074261e-14f, -2.80265266e-01f, 1.16352028e-13f, 1.55767258e+00f, 5.90283440e-14f, 4.21304842e-14f, 3.00154877e-01f, 6.34462229e-16f, -6.09848805e-16f},
        {2.78681383e-03f, -4.29380196e-16f, -2.51805892e-15f, 2.80265266e-01f, -2.52004203e-14f, -1.40646651e-14f, 7.81359643e-14f, 1.55767258e+00f, 5.60420796e-15f, 6.63045752e-16f, 3.00154877e-01f, 1.12111606e-16f},
        {-1.76179424e-15f, -2.39540774e-16f, -4.30207810e-16f, -3.71618299e-15f, 7.74712557e-16f, -1.77686878e-14f, 1.04679427e-14f, -1.35770594e-15f, 9.38168968e-01f, -3.20808953e-16f, 4.98707336e-17f, 3.20977888e-01f}
    };

    memcpy(lqr->K, K, sizeof(lqr->K));
}

void lqr_update(lqr_t *lqr, const float current_state[12]) {
    float error[12];

    for (int i=0; i<12; i++) {
        error[i] = lqr->target_state[i] - current_state[i];
    }

    float u[4] = {0};

    for (int row=0; row<4; row++) {
        for (int col=0; col<12; col++) {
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