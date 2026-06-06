#ifndef __KALMAN_H__
#define __KALMAN_H__

#include "math_helper.h"

#define KALMAN_STATE_SIZE 13

typedef struct {
    vector3f_t position;
    vector3f_t velocity;

    quaternion_t rotation;
    vector3f_t angular_velocity;
} kalman_state_t;

typedef struct {
    // kalman_state_t state; // [x, y, z, vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
    float state[KALMAN_STATE_SIZE]; // [x, y, z, vx, vy, vz, qw, qx, qy, qz, vr, vp, vy]
    float P[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];
    float Q[KALMAN_STATE_SIZE][KALMAN_STATE_SIZE];
} kalman_t;

// void kalman_init(kalman_t *kf, const kalman_state_t initial_state);
void kalman_init(kalman_t *kf, const float initial_state[KALMAN_STATE_SIZE]);
void kalman_predict(kalman_t *kf, float dt, const vector3f_t *acc, const vector3f_t *gyro);

#endif