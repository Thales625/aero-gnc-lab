#include "controller.h"

#include "math_helper.h"

#include <string.h>
#include <math.h>

void lqr_init(lqr_t *lqr, float mass, float gravity) {
    memset(lqr, 0, sizeof(*lqr));

    lqr->weight = mass*gravity;

    /*
    const float K[4][12] = {
        {-3.49194803e-16f, -1.39669145e-15f, 1.40058421e+00f, -1.21809272e-16f, -6.75272761e-16f, 8.11366417e-01f, -6.35809316e-15f, 3.12602820e-15f, 1.70737636e-16f, -1.03772258e-15f, 4.83015105e-16f, 2.56388478e-17f},
        {-5.30992546e-16f, -6.15335757e-03f, -6.42642875e-17f, -6.45499422e-16f, -8.90477938e-03f, -1.39023899e-17f, 5.56436087e-02f, -3.66238973e-15f, 3.43053440e-16f, 2.04377386e-02f, -4.60275112e-16f, 5.14698576e-17f},
        {6.15335757e-03f, 3.93237138e-16f, 7.43141417e-17f, 8.90477938e-03f, 3.29934549e-16f, 1.34125128e-17f, -1.15896888e-15f, 5.56436087e-02f, 1.59197891e-16f, -1.29661752e-16f, 2.04377386e-02f, 2.38619709e-17f},
        {-2.39427651e-16f, 6.52791002e-17f, 7.11779558e-17f, -3.42304191e-16f, 3.71049726e-17f, 1.13817949e-17f, 4.88529547e-16f, -1.75282772e-15f, 1.11744072e-02f, 7.80232862e-17f, -2.15221609e-16f, 2.83394928e-02f}
    };
    */

    const float K[4][12] = {
        {-8.66155315e-14f, 2.16587766e-14f, 4.11401894e+00f, -7.27437618e-14f, 1.82710658e-14f, 1.57856426e+00f, -1.76852048e-13f, -3.18198297e-13f, -2.23505926e-15f, -1.79674833e-15f, -3.18092580e-15f, -2.44064296e-17f},
        {-3.42524346e-14f, -1.69724537e-01f, -1.15145300e-14f, -4.45255122e-14f, -1.94606829e-01f, -2.12025818e-15f, 8.86059494e-01f, -2.03768958e-13f, 1.21633027e-14f, 2.07293594e-01f, -2.04113571e-15f, 1.28383460e-16f},
        {1.69724537e-01f, 2.40726994e-14f, 4.24039343e-15f, 1.94606829e-01f, 3.54407120e-14f, -2.26849074e-15f, -1.99268398e-13f, 8.86059494e-01f, 3.33762818e-15f, -2.00203626e-15f, 2.07293594e-01f, 2.95621786e-17f},
        {-3.50137739e-15f, 1.13499820e-15f, -4.92423175e-16f, -3.83201450e-15f, -6.61828434e-16f, -5.63201579e-17f, 2.49608627e-14f, -1.41376353e-14f, 1.72728195e-01f, 2.52547444e-16f, -1.40789567e-16f, 3.89793265e-01f}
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

    lqr->thrust = u[0] + lqr->weight;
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