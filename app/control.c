//
// Created by BZMDQZ on 2026/3/27.
//

#include "control.h"

#include "car_def.h"
#include "element.h"
#include "encode/encode.h"
#include "error_cal.h"
#include "motor/motor.h"
#include "mpu6050/inv_mpu.h"
#include "mpu6050/mpu6050.h"
#include "sensor/sensor.h"

#define MAX_PWM 6800.0f

#define CLAMPF(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

short gyrox = 0;
short gyroy = 0;
short gyroz = 0;
short aacx = 0;
short aacy = 0;
short aacz = 0;

uint8_t Place_Enable = 1;
uint8_t PWM_Enable = 1;
uint8_t Angle_Enable = 0;

int Basic_Speed = 0;
int Left_Speed = 0;
int Right_Speed = 0;

int Speed_Out_L = 0;
int Speed_Out_R = 0;
int Place_Out = 0;
int Angle_out = 0;

float sensor_err = 0.0f;
float final_err = 0.0f;

void Control_UpdateIMU(void)
{
	(void)MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz);
	// (void)MPU_Get_Accelerometer(&aacx, &aacy, &aacz);
	(void)mpu_dmp_get_data(&pitch, &roll, &yaw);
}

static void control_compute_targets(void)
{
	float k;
	const float turn_factor = 0.5f;

	if (Place_Out >= 0)
	{
		k = Place_Out * 0.01f + Angle_out * 0.01f;
		Left_Speed = (int)(Basic_Speed * (1.0f - k));
		Right_Speed = (int)(Basic_Speed * (1.0f + k * turn_factor));
	}
	else
	{
		k = -(Place_Out * 0.01f + Angle_out * 0.01f);
		Left_Speed = (int)(Basic_Speed * (1.0f + k * turn_factor));
		Right_Speed = (int)(Basic_Speed * (1.0f - k));
	}
}

static int control_handle_triangle_turn(void)
{
	if (left_sanjiao == 1)
	{
		if (sensor_err != 0.0f)
		{
			return 1;
		}
		if (L1 == 1 || M == 1)
		{
			left_sanjiao = 0;
			return 0;
		}

		motor_left_set(-3000);
		motor_right_set(7000);
		return 1;
	}

	if (right_sanjiao == 1)
	{
		if (sensor_err != 0.0f)
		{
			return 1;
		}
		if (R1 == 1 || M == 1)
		{
			right_sanjiao = 0;
			return 0;
		}

		motor_left_set(7000);
		motor_right_set(-3000);
		return 1;
	}

	return 0;
}

void Control_Init(void)
{
	Car_Def_Init();
}

void Control_Process(void)
{
	sensor_err = error_calcaulate();
	final_err = mpuerror_calcaulate(sensor_err, (float)gyroz);

	if (control_handle_triangle_turn())
	{
		return;
	}

	Element_Process();

	encode_cal();

	place_target = 0.0f;
	place_feedback = final_err;

	angle_target = 0.0f;
	angle_feedback = yaw;

	speed_target = (float)Basic_Speed;
	speed_feedback = (float)(encode_l + encode_r) * 0.5f;

	Car_Def_Compute();

	if (!Place_Enable)
	{
		place_output = 0.0f;
	}
	if (!Angle_Enable)
	{
		angle_output = 0.0f;
	}

	Place_Out = (int)place_output;
	Angle_out = (int)angle_output;

	control_compute_targets();

	Speed_Out_L = (int)CLAMPF(speed_output + (float)(Left_Speed - Basic_Speed), -MAX_PWM, MAX_PWM);
	Speed_Out_R = (int)CLAMPF(speed_output + (float)(Right_Speed - Basic_Speed), -MAX_PWM, MAX_PWM);

	if (PWM_Enable)
	{
		motor_left_set((int16_t)Speed_Out_L);
		motor_right_set((int16_t)Speed_Out_R);
	}
}