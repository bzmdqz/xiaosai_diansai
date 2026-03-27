//
// Created by BZMDQZ on 2026/2/16.
//

#ifndef XUNJIXIAOCHE_SENSOR_H
#define XUNJIXIAOCHE_SENSOR_H
#include <stdint.h>
unsigned char digital(unsigned char channel);

#define L2 digital(1)
#define L1 digital(2)
#define M digital(3)
#define R1 digital(4)
#define R2 digital(5)

void SENSOR_GPIO_Config(void);

uint8_t digital(uint8_t channel);  	//获取X通道数字值（0，1） 1~5

#endif //XUNJIXIAOCHE_SENSOR_H