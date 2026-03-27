//
// Created by BZMDQZ on 2026/2/16.
//

#include "motor.h"
#include "tim.h"

void motor_left_set(int16_t Duty)
{
    if (Duty >= 0)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12,1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13,0);
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,Duty);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13,1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12,0);
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,-Duty);
    }
}

void motor_right_set(int16_t Duty)
{
    if (Duty >= 0)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15,1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14,0);
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,Duty);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14,1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15,0);
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,-Duty);
    }

}