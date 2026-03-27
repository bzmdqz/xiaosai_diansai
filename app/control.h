//
// Created by BZMDQZ on 2026/3/27.
//

#ifndef XUNJIXIAOCHE_CONTROL_H
#define XUNJIXIAOCHE_CONTROL_H

#include <stdint.h>

extern float roll;
extern float pitch;
extern float yaw;

extern short gyrox;
extern short gyroy;
extern short gyroz;
extern short aacx;
extern short aacy;
extern short aacz;

extern uint8_t Place_Enable;
extern uint8_t PWM_Enable;
extern uint8_t Angle_Enable;

extern int Basic_Speed;
extern int Left_Speed;
extern int Right_Speed;

extern int Speed_Out_L;
extern int Speed_Out_R;
extern int Place_Out;
extern int Angle_out;

extern float sensor_err;
extern float final_err;

void Control_Init(void);
void Control_UpdateIMU(void);
void Control_Process(void);

#endif //XUNJIXIAOCHE_CONTROL_H