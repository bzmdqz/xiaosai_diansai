//
// Created by BZMDQZ on 2026/3/26.
//

#ifndef XUNJIXIAOCHE_BSP_DWT_H
#define XUNJIXIAOCHE_BSP_DWT_H
#pragma once

#include "main.h"

    typedef struct {
        uint32_t s;
        uint16_t ms;
        uint16_t us;
    } DWT_Time_t;

    void DWT_Init(uint32_t CPU_Freq_mHz);
    float DWT_GetDeltaT(uint32_t *cnt_last);
    float DWT_GetTimeline_s(void);
    float DWT_GetTimeline_ms(void);
    uint64_t DWT_GetTimeline_us(void);
    void DWT_Delay(float Delay);
    void DWT_SysTimeUpdate(void);

#endif //XUNJIXIAOCHE_BSP_DWT_H