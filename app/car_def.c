//
// Created by BZMDQZ on 2026/3/27.
//

#include "car_def.h"

PID_Init_Config_s speed_PID_config = {
	.MaxOutput = 7000.0f,
	.IntegralLimit = 1000.0f,
	.Kp = 200.0f,
	.Ki = 0.0f,
	.Kd = 100.0f,

	.Integral_Max = 1000.0f,
	.Integral_Min = -1000.0f,
	.Output_LPF = 0.0f,
	.D_LPF = 0.0f,
	.gama = 1.0f,

	.Improve = PID_IMPROVE_INTEGRAL_LIMIT | PID_IMPROVE_DIFFERENTIAL_FORWARD | PID_IMPROVE_CHANGING_INTEGRATION,
	.pid_mode = PID_MODE_POSITION,
	.max_err = 10000.0f,
	.deadband = 0.0f
};

PID_Init_Config_s place_PID_config = {
	.MaxOutput = 7000.0f,
	.IntegralLimit = 0.0f,
	.Kp = 4.5f,
	.Ki = 0.0f,
	.Kd = 4.5f,

	.Integral_Max = 0.0f,
	.Integral_Min = 0.0f,
	.Output_LPF = 0.0f,
	.D_LPF = 0.11f,
	.gama = 0.15f,

	.Improve = PID_IMPROVE_NONE,
	.pid_mode = PID_MODE_POSITION,
	.max_err = 10000.0f,
	.deadband = 5.0f
};

PID_Init_Config_s angle_PID_config = {
	.MaxOutput = 50.0f,
	.IntegralLimit = 0.0f,
	.Kp = 4.0f,
	.Ki = 0.0f,
	.Kd = 2.0f,

	.Integral_Max = 0.0f,
	.Integral_Min = 0.0f,
	.Output_LPF = 0.0f,
	.D_LPF = 0.0f,
	.gama = 0.0f,

	.Improve = PID_IMPROVE_NONE,
	.pid_mode = PID_MODE_POSITION,
	.max_err = 10000.0f,
	.deadband = 0.0f
};

PID_Object speed_pid;
PID_Object place_pid;
PID_Object angle_pid;

float speed_feedback = 0.0f;
float place_feedback = 0.0f;
float angle_feedback = 0.0f;

float speed_target = 0.0f;
float place_target = 0.0f;
float angle_target = 0.0f;

float speed_output = 0.0f;
float place_output = 0.0f;
float angle_output = 0.0f;

void Car_Def_Init(void)
{
	PID_InitObject(&speed_pid);
	PID_InitObject(&place_pid);
	PID_InitObject(&angle_pid);

	PID_SetConfig_Single(&speed_pid, &speed_PID_config, &speed_feedback);
	PID_SetConfig_Single(&place_pid, &place_PID_config, &place_feedback);
	PID_SetConfig_Single(&angle_pid, &angle_PID_config, &angle_feedback);
}

void Car_Def_Compute(void)
{
	speed_output = PID_Handle(&speed_pid, speed_target);
	place_output = PID_Handle(&place_pid, place_target);
	angle_output = PID_Handle(&angle_pid, angle_target);
}