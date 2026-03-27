//
// Created by BZMDQZ on 2026/3/27.
//

#ifndef XUNJIXIAOCHE_CAR_DEF_H
#define XUNJIXIAOCHE_CAR_DEF_H
#include "PID/pid.h"

extern PID_Init_Config_s speed_PID_config;

extern PID_Init_Config_s place_PID_config;

extern PID_Init_Config_s angle_PID_config;

extern PID_Object speed_pid;
extern PID_Object place_pid;
extern PID_Object angle_pid;

extern float speed_feedback;
extern float place_feedback;
extern float angle_feedback;

extern float speed_target;
extern float place_target;
extern float angle_target;

extern float speed_output;
extern float place_output;
extern float angle_output;

void Car_Def_Init(void);
void Car_Def_Compute(void);

#endif //XUNJIXIAOCHE_CAR_DEF_H
