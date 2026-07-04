#ifndef __KALMAN_H__
#define __KALMAN_H__

#include "math_helper.h"

#define KALMAN_STATE_SIZE 13

typedef struct {
    float state[KALMAN_STATE_SIZE]; // [x, y, z, vx, vy, vz, qw, qx, qy, qz, br, bp, by]
    float P[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE]; // error covariance
    float Q[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE]; // process noise
    float R_baro; // barometer noise

    vector3f_t acc_bias;
} kalman_t;

void kalman_init(kalman_t *kf, const float initial_state[KALMAN_STATE_SIZE]);
void kalman_static_calibrate(kalman_t *kf, const vector3f_t *acc_mean, const vector3f_t *gyro_mean);
void kalman_predict(kalman_t *kf, float dt, const vector3f_t *acc, const vector3f_t *gyro);
void kalman_update_accel(kalman_t *kf, const vector3f_t *acc_measured);
void kalman_update_baro(kalman_t *kf, float baro_altitude);
void kalman_model_state(const kalman_t *kf, const vector3f_t *gyro, float state[12]);

#endif