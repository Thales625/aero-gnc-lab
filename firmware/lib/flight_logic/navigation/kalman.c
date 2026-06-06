#include "kalman.h"

#include <string.h>

void kalman_init(kalman_t *kf, const float initial_state[KALMAN_STATE_SIZE]) {
    memcpy(kf->state, initial_state, sizeof(float) * KALMAN_STATE_SIZE);

    memset(kf->P, 0, sizeof(kf->P));
    memset(kf->Q, 0, sizeof(kf->Q));
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        kf->P[i][i] = 1.0f;
        kf->Q[i][i] = 1.0f;
    }
}

void kalman_predict(kalman_t *kf, float dt, const vector3f_t *acc, const vector3f_t *gyro) {
    float *x = kf->state;

    quaternion_t q = {
        .w = x[6],
        .x = x[7],
        .y = x[8],
        .z = x[9]
    };

    vector3f_t acc_world = quaternion_rotate_vector(&q, acc);

    acc_world.z -= 9.80665f; // Earth gravity

    // position
    x[0] += x[3] * dt + 0.5f * acc_world.x * dt * dt;
    x[1] += x[4] * dt + 0.5f * acc_world.y * dt * dt;
    x[2] += x[5] * dt + 0.5f * acc_world.z * dt * dt;

    // velocity
    x[3] += acc_world.x * dt;
    x[4] += acc_world.y * dt;
    x[5] += acc_world.z * dt;

    // quaternion integration
    quaternion_t gyro_quat = {
        .w = 0.0f,
        .x = gyro->x,
        .y = gyro->y,
        .z = gyro->z
    };

    quaternion_t q_dot = quaternion_multiply(&q, &gyro_quat);

    q_dot.w *= 0.5f;
    q_dot.x *= 0.5f;
    q_dot.y *= 0.5f;
    q_dot.z *= 0.5f;

    q.w += q_dot.w * dt;
    q.x += q_dot.x * dt;
    q.y += q_dot.y * dt;
    q.z += q_dot.z * dt;

    quaternion_normalize(&q);

    x[6] = q.w;
    x[7] = q.x;
    x[8] = q.y;
    x[9] = q.z;

    // angular velocity
    x[10] = gyro->x;
    x[11] = gyro->y;
    x[12] = gyro->z;

    // covariance prediction
    float F[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];
    float Ft[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];

    float temp[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];
    float predicted_P[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];

    matrix_n_identity(F);

    F[0][3] = dt;
    F[1][4] = dt;
    F[2][5] = dt;

    matrix_n_transpose(F, Ft);
    matrix_n_multiply(F, kf->P, temp);
    matrix_n_multiply(temp, Ft, predicted_P);
    matrix_n_add(predicted_P, kf->Q, kf->P);
}