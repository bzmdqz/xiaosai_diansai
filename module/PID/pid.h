/* Auto-converted C version of PID from original C++ implementation
 * - Replaces pid.hpp and pid.cpp usage with C functions and structs
 * - Relies on bsp_dwt.h for timing (DWT_GetDeltaT)
 */

#ifndef MODULE_PID_H
#define MODULE_PID_H

#include <stdint.h>
#include <math.h>
#include "dwt/bsp_dwt.h"

#ifdef __cplusplus
extern "C" {
#endif

// PID 模式
#define PID_MODE_POSITION 0
#define PID_MODE_DELTA 1

// Improve masks
#define PID_IMPROVE_NONE 0x00
#define PID_IMPROVE_INTEGRAL_LIMIT 0x01
#define PID_IMPROVE_DIFFERENTIAL_FORWARD 0x02
#define PID_IMPROVE_TRAPEZOID_INTEGRAL 0x04
#define PID_IMPROVE_CHANGING_INTEGRATION 0x08
#define PID_IMPROVE_DERIVATIVE_FILTER 0x10
#define PID_IMPROVE_OUTPUT_FILTER 0x20

typedef struct {
    float MaxOutput;
    float IntegralLimit;
    float Kp;
    float Ki;
    float Kd;

    float Integral_Max;
    float Integral_Min;
    float Output_LPF;
    float D_LPF;
    float gama;

    uint8_t Improve;
    uint32_t pid_mode;
    float max_err;
    float deadband;
} PID_Init_Config_s;

typedef struct {
    PID_Init_Config_s config;

    float dt;
    uint32_t dwt_count;

    float set[3];
    float get[3];
    float err[3];

    float pout;
    float Iterm;
    float iout;
    float dout;
    float derr;

    float pos_out;
    float last_pos_out;
    float last_dout;
    float last_iterm;

    float delta_u;
    float delta_out;
    float last_delta_out;

    const float *get_data;
} PIDInstance;

// PID object supports up to 2 instances (similar to original class)
typedef struct {
    PIDInstance pidinstance[2];
    uint8_t pid_num;
    // improve function masks order is fixed internally
} PID_Object;

// API
void PID_InitObject(PID_Object *obj);
void PID_SetConfig_Single(PID_Object *obj, PID_Init_Config_s *config, float *get);
void PID_SetConfig_SingleFollow(PID_Object *obj, float *get);
void PID_SetConfig_Dual(PID_Object *obj, PID_Init_Config_s *configpos, PID_Init_Config_s *configv, float *getpos, float *getv);

void PID_ClearAll(PID_Object *obj);
void PID_ClearI(PID_Object *obj);
float PID_Handle(PID_Object *obj, float target);

// utility
static inline float abs_clip(float v, float limit) { if (limit<=0.0f) return v; if (v>limit) return limit; if (v<-limit) return -limit; return v; }

#ifdef __cplusplus
}
#endif

#endif // MODULE_PID_H
