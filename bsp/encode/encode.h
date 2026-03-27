//
// Created by BZMDQZ on 2026/3/26.
//

#ifndef XUNJIXIAOCHE_ENCODE_H
#define XUNJIXIAOCHE_ENCODE_H
#pragma once

#include "main.h"

extern int encode_l;
extern int encode_r;
extern float Location;
extern float Real_Distance;
extern int loc;
extern char show_speed[20];

int get_encoder(TIM_HandleTypeDef *htim);
void encode_cal(void);

#endif //XUNJIXIAOCHE_ENCODE_H