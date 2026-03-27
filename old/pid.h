//
// Created by BZMDQZ on 2026/2/16.
//

#ifndef XUNJIXIAOCHE_PID_H
#define XUNJIXIAOCHE_PID_H
#include "../../Hardware/mpu6050/mpu6050.h"
#include "../Hardware/mpu6050/inv_mpu.h"
#include "error_cal.h"
#include "../../Hardware/encode.h"
#include "../../Hardware/motor.h"
extern float roll,pitch,yaw; //横滚（立面滚动） 俯仰（上下） 偏航（平面左右）
extern short gyrox,gyroy,gyroz;     //陀螺仪
extern short	aacx,aacy,aacz;      //加速度
void Control();
extern int left_out,right_out,place_out,Angle_out;
extern int left_speed,right_speed;
extern float sensor_err ,final_err;
extern int Place_Out;
extern uint8_t Place_Enable,PWM_Enable,Angle_Enable;


// Basic speed control (tunable from menu/buttons)
extern int Basic_Speed;

#define MINMAX(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))

#define version2
#endif //XUNJIXIAOCHE_PID_H