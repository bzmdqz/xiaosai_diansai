//
// Created by BZMDQZ on 2026/2/16.
//

#ifndef XUNJIXIAOCHE_KEY_H
#define XUNJIXIAOCHE_KEY_H
#include "stdint.h"
void Key_Tick();
uint8_t Key_GetNum(void);
uint8_t Key_GetState(void);
extern uint8_t KeyNum;
#endif //XUNJIXIAOCHE_KEY_H