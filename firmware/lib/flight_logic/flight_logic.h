#ifndef __FLIGHT_LOGIC_H__
#define __FLIGHT_LOGIC_H__

#include "kalman.h"
#include "controller.h"

#ifdef SIMULATION_BUILD
typedef void (*sim_log_callback_t)(const char *msg);
void flight_logic_set_sim_logger(sim_log_callback_t cb);
void sim_log_internal(const char *fmt, ...);
typedef unsigned int uint32_t;
typedef signed int int32_t;
typedef unsigned char uint8_t;
typedef signed char int8_t;
#ifndef CTYPESGEN
#define LOG(fmt, ...) sim_log_internal(fmt, ##__VA_ARGS__)
#endif
#else
#include "esp_log.h"
#include <stdbool.h>
#include <stdint.h>
#define LOG(fmt, ...) ESP_LOGI("flight_logic", fmt, ##__VA_ARGS__)
#endif

#include "math_helper.h"

typedef enum {
    PHASE_WAITING,
    PHASE_FLIGHT,
    PHASE_AUTO_LAND
} flight_phase_t;

typedef struct {
    uint32_t ut;
    flight_phase_t phase;
    vector3f_t accel;
    vector3f_t ang_vel;
    float altitude_baro;

    // navigation
    kalman_t kalman;

    // controller
    lqr_t controller;

    // command
    float rotor_cmd[4];
} flight_state_t;

typedef struct {
    flight_state_t state;
    bool armed;
} flight_logic_t;

void flight_logic_init(flight_logic_t *core);
void flight_logic_update(flight_logic_t *core);

#endif