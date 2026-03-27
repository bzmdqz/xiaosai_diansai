//
// Created by BZMDQZ on 2026/2/16.
//

#include "sensor.h"
#include "main.h"

unsigned char digital(unsigned char channel)    //获取通道数字值
{
    uint8_t value = 0;
    switch(channel)
    {
        case 1:
            if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_4) == 1) value = 1;  //l2
            else value = 0;
            break;
        case 2:
            if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5) == 1) value = 1;  //l1
            else value = 0;
            break;
        case 3:
            if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_12) == 1) value = 1; //middle
            else value = 0;
            break;
        case 4:
            if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0) == 1) value = 1;  //r1
            else value = 0;
            break;
        case 5:
            if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1) == 1) value = 1;  //r2
            else value = 0;
            break;
    }
    return value;
}
