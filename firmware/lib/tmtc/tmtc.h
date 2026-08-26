#ifndef __TMTC_H__
#define __TMTC_H__

#include <inttypes.h> // IWYU pragma: keep
#include <unistd.h>

#include "math_helper.h"

#define FIXED_POINT_SCALE 10000.0f

#define TELEMETRY_MAGIC 0xAABBCCDD
#define TELECOMMAND_MAGIC 0xDDCCBBAA

// uplink
typedef enum {
    TC_DISARM,
    TC_ARM,
    TC_SET_TARGET_PITCH_VEL,
    TC_SET_TARGET_ROLL_VEL,
    TC_SET_TARGET_YAW_VEL,
    TC_SET_TARGET_THRUST
} telecommand_t;

typedef struct __attribute__((packed)) {
    uint16_t id;
    int32_t param;
} telecommand_payload_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;

    telecommand_payload_t payload;
} telecommand_packet_t;



// downlink
typedef struct __attribute__((packed)) {
    uint32_t ut;
    uint8_t phase;
    vector3f_t accel;
    vector3f_t ang_vel;
    vector3f_t ang;
    vector3f_t position;

    float target_thrust;
    vector3f_t target_ang_vel;
} telemetry_payload_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;

    telemetry_payload_t payload;
} telemetry_packet_t;

#endif
