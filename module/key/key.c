//
// Created by BZMDQZ on 2026/2/16.
//

#include "key.h"
#include "main.h"


uint8_t KeyNum=0;

uint8_t Key_GetState(void)
{
    if (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET)
    {
        return 1;
    }
    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET)
    {
        return 2;
    }
    return 0;
}

void Key_Tick()
{
    static uint8_t Count;
    static uint8_t CurrState, PrevState;
    Count ++;

    if (Count >=3)
    {
        Count = 0;
        PrevState = CurrState;
        CurrState = Key_GetState();
        if (CurrState == 0 && PrevState != 0)
        {
            KeyNum = PrevState;
        }
    }
}

uint8_t Key_GetNum(void)
{
    uint8_t Temp;
    if (KeyNum)
    {
        Temp = KeyNum;
        KeyNum = 0;
        return Temp;
    }
    return 0;
}

