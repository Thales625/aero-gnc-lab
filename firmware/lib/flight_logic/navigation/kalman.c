#include "kalman.h"
#include "math_helper.h"

#include <string.h>

void kalman_init(kalman_t *kf, const float initial_state[KALMAN_STATE_SIZE]) {
    memcpy(kf->state, initial_state, sizeof(float) * KALMAN_STATE_SIZE);

    memset(kf->P, 0, sizeof(kf->P));
    memset(kf->Q, 0, sizeof(kf->Q));

    // initial error covariance (P)
    for (int i=0; i<3; i++)   kf->P[i][i] = 1.0f;  // initial position
    for (int i=3; i<6; i++)   kf->P[i][i] = 1.0f;  // initial velocity
    for (int i=6; i<10; i++)  kf->P[i][i] = 1e-3f; // initial attitude
    for (int i=10; i<13; i++) kf->P[i][i] = 1e-2f; // initial gyro bias

    // process noise matrix (Q)
    for (int i=0; i<3; i++)   kf->Q[i][i] = 1e-4f; // position
    for (int i=3; i<6; i++)   kf->Q[i][i] = 1e-3f; // velocity (acc noise)
    for (int i=6; i<10; i++)  kf->Q[i][i] = 1e-5f; // quaternion (gyro noise)
    for (int i=10; i<13; i++) kf->Q[i][i] = 1e-8f; // bias random walk (very slow)

    // barometer noise
    kf->R_baro = 10.0f;
}

void kalman_predict(kalman_t *kf, float dt, const vector3f_t *acc, const vector3f_t *gyro) {
    quaternion_t q = {
        .w = kf->state[6],
        .x = kf->state[7],
        .y = kf->state[8],
        .z = kf->state[9]
    };

    vector3f_t acc_world = quaternion_rotate_vector(&q, acc);
    acc_world.z -= 9.81f; // Earth gravity

    // position
    kf->state[0] += kf->state[3] * dt + 0.5f * acc_world.x * dt * dt;
    kf->state[1] += kf->state[4] * dt + 0.5f * acc_world.y * dt * dt;
    kf->state[2] += kf->state[5] * dt + 0.5f * acc_world.z * dt * dt;

    // velocity
    kf->state[3] += acc_world.x * dt;
    kf->state[4] += acc_world.y * dt;
    kf->state[5] += acc_world.z * dt;

    // quaternion integration (w/ bias correction)
    quaternion_t gyro_quat = {
        .w = 0.0f,
        .x = gyro->x - kf->state[10],
        .y = gyro->y - kf->state[11],
        .z = gyro->z - kf->state[12]
    };

    quaternion_t q_dot = quaternion_multiply(&q, &gyro_quat);

    q.w += 0.5f * q_dot.w * dt;
    q.x += 0.5f * q_dot.x * dt;
    q.y += 0.5f * q_dot.y * dt;
    q.z += 0.5f * q_dot.z * dt;

    quaternion_normalize(&q);

    kf->state[6] = q.w;
    kf->state[7] = q.x;
    kf->state[8] = q.y;
    kf->state[9] = q.z;

    // covariance prediction
    float F[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];
    memset(F, 0, sizeof(F));
    matrix_n_identity(F);

    F[0][3] = dt; // x += vx * dt
    F[1][4] = dt; // y += vy * dt
    F[2][5] = dt; // z += vz * dt

    // Jacobian of the quaternion with respect to itself
    F[6][6] = 1.0f;
    F[6][7] = -0.5f * gyro_quat.x * dt;
    F[6][8] = -0.5f * gyro_quat.y * dt;
    F[6][9] = -0.5f * gyro_quat.z * dt;

    F[7][6] =  0.5f * gyro_quat.x * dt;
    F[7][7] =  1.0f;
    F[7][8] =  0.5f * gyro_quat.z * dt;
    F[7][9] = -0.5f * gyro_quat.y * dt;

    F[8][6] =  0.5f * gyro_quat.y * dt;
    F[8][7] = -0.5f * gyro_quat.z * dt;
    F[8][8] =  1.0f;
    F[8][9] =  0.5f * gyro_quat.x * dt;

    F[9][6] =  0.5f * gyro_quat.z * dt;
    F[9][7] =  0.5f * gyro_quat.y * dt;
    F[9][8] = -0.5f * gyro_quat.x * dt;
    F[9][9] =  1.0f;

    // Jacobian of quaternion gyroscope bias
    F[6][10] = 0.5f * q.x * dt;
    F[6][11] = 0.5f * q.y * dt;
    F[6][12] = 0.5f * q.z * dt;

    F[7][10] = -0.5f * q.w * dt;
    F[7][11] =  0.5f * q.z * dt;
    F[7][12] = -0.5f * q.y * dt;

    F[8][10] = -0.5f * q.z * dt;
    F[8][11] = -0.5f * q.w * dt;
    F[8][12] =  0.5f * q.x * dt;

    F[9][10] =  0.5f * q.y * dt;
    F[9][11] = -0.5f * q.x * dt;
    F[9][12] = -0.5f * q.w * dt;

    float temp[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];

    // temp = F * P
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        for (int j = 0; j < KALMAN_STATE_SIZE; j++) {
            temp[i][j] = 0.0f;
            for (int k = 0; k < KALMAN_STATE_SIZE; k++) {
                temp[i][j] += F[i][k] * kf->P[k][j];
            }
        }
    }

    // P = temp * F^T + Q
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        for (int j = 0; j < KALMAN_STATE_SIZE; j++) {
            float pf_t = 0.0f;
            for (int k = 0; k < KALMAN_STATE_SIZE; k++) {
                pf_t += temp[i][k] * F[j][k]; // F[j][k] = F^T
            }
            kf->P[i][j] = pf_t + kf->Q[i][j];
        }
    }
}

void kalman_update_baro(kalman_t *kf, float baro_altitude) {
    // H = [0, 0, 1, 0, 0, 0, 0, 0, 0, 0]
    float *x = kf->state;

    // y = z - H*x
    float innovation = baro_altitude - x[2];

    // S = H * P * H^T + R
    float S = kf->P[2][2] + kf->R_baro;

    // kalman gain: K = P * H^T / S
    float K[KALMAN_STATE_SIZE];
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        K[i] = kf->P[i][2] / S;
    }

    // update state: x = x + K * y
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        x[i] += K[i] * innovation;
    }

    quaternion_t q = {x[6], x[7], x[8], x[9]};
    quaternion_normalize(&q);
    x[6] = q.w;
    x[7] = q.x;
    x[8] = q.y;
    x[9] = q.z;

    // update error covariance: P = (I - K*H) * P
    for (int i = 0; i < KALMAN_STATE_SIZE; i++) {
        for (int j = 0; j < KALMAN_STATE_SIZE; j++) {
            kf->P[i][j] -= K[i] * kf->P[2][j];
        }
    }
}

void kalman_model_state(const kalman_t *kf, const vector3f_t *gyro, float state[12]) {
    float roll;
    float pitch;
    float yaw;

    quaternion_t quat;
    quat.w = kf->state[6];
    quat.x = kf->state[7];
    quat.y = kf->state[8];
    quat.z = kf->state[9];

    quaternion_to_euler(&quat, &roll, &pitch, &yaw);

    state[0]  = kf->state[0];
    state[1]  = kf->state[1];
    state[2]  = kf->state[2];

    state[3]  = kf->state[3];
    state[4]  = kf->state[4];
    state[5]  = kf->state[5];

    state[6]  = roll;
    state[7]  = pitch;
    state[8]  = yaw;

    state[9]  = gyro->x - kf->state[10];
    state[10] = gyro->y - kf->state[11];
    state[11] = gyro->z - kf->state[12];
}