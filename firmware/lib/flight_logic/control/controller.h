#ifndef __CONTROLLER_H__
#define __CONTROLLER_H__

typedef struct {
    float mass;
    float gravity;

    float K[4][12];

    float target_state[12]; // x, y, z, vx, vy, vz, roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate

    float thrust;
    float roll_torque;
    float pitch_torque;
    float yaw_torque;
} lqr_t;

void lqr_init(lqr_t *lqr, float mass, float gravity);
void lqr_update(lqr_t *lqr, const float current_state[12]);

void lqr_motor_mix(float thrust, float roll_torque, float pitch_torque, float yaw_torque, float motor_throttle[4]);

#endif