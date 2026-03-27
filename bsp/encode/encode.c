//
// Created by BZMDQZ on 2026/3/26.
//

// Rewritten to match bsp-style encapsulation and project conventions
#include "encode.h"
#include <stdio.h>
#include "tim.h"
#include "dwt/bsp_dwt.h"

// Globals (kept extern in header for compatibility)
int encode_l = 0;
int encode_r = 0;
float Location = 0.0f;
float Real_Distance = 0.0052173913043478f; // meters per pulse
int loc = 0;
char show_speed[20] = {0};

// Initialize encoder hardware state if needed (timers started elsewhere)
void encode_init(void)
{
    // Reset counters to zero to avoid large first readings
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    encode_l = 0;
    encode_r = 0;
    Location = 0.0f;
}

// Read a TIM encoder counter as signed 16-bit and clear it
int get_encoder(TIM_HandleTypeDef *htim)
{
    int16_t val = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    __HAL_TIM_SET_COUNTER(htim, 0);
    return (int)val;
}

// Update encoder calculations; intended to be called periodically
void encode_cal(void)
{
    // Read pulses (left wheel uses htim4 with inverse sign)
    encode_l = -get_encoder(&htim4);
    encode_r = get_encoder(&htim3);

    // Compute average traveled distance (meters)
    Location += (encode_l + encode_r) * 0.5f * Real_Distance;

    // Maintain an integer copy and textual speed placeholder
    loc = (int)Location;
    // If snprintf is available, fill show_speed with integer location for debug
    snprintf(show_speed, sizeof(show_speed), "%d", loc);
}
