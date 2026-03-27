//
// Created by BZMDQZ on 2026/2/19.
//

#include "error_cal.h"

#include <stdint.h>
#include "sensor.h"

#define CLAMPF(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

int left_sanjiao = 0;
int right_sanjiao = 0;

static float right_err(void);
static float lowout(float input, float a);

typedef struct {
    float sensor_error;
    uint8_t sensor_id;
} SensorError;

/* 从左到右传感器加权误差值 */
static const SensorError sensor_errors[5] = {
    {-2.7f, 1},
    {-1.3f, 2},
    { 0.0f, 3},
    { 1.3f, 4},
    { 2.7f, 5}
};

typedef struct {
    float angle;
    float error;
    float alpha;
    uint16_t times;
} FusedAngle;

static FusedAngle fused_angle = {0.0f, 0.0f, 0.4f, 100};

float error_calcaulate(void)
{
    float sensor_err = 0.0f;
    int active_sensor_num = 0;

    for (int i = 0; i < 5; i++) {
        if (digital(sensor_errors[i].sensor_id)) {
            active_sensor_num++;
            sensor_err += sensor_errors[i].sensor_error;
        }
    }

    if (active_sensor_num == 0) {
        return 0.0f;
    }

    return (sensor_err * 10.0f / active_sensor_num) * right_err();
}

/* 用于处理三角转弯标志 */
static float right_err(void)
{
    if ((L2 == 1 && L1 == 0 && M == 1) ||
        (L2 == 1 && L1 == 1 && M == 1) ||
        (L2 == 1 && L1 == 1 && M == 0)) {
        left_sanjiao = 1;
    } else if ((R2 == 1 && R1 == 0 && M == 1) ||
               (R2 == 1 && R1 == 1 && M == 1) ||
               (R2 == 1 && R1 == 1 && M == 0)) {
        right_sanjiao = 1;
    }

    return 1.0f;
}

/* 陀螺仪辅助计算 */
float mpuerror_calcaulate(float sensor_err, float gyro_z)
{
    static float last_gyro_z = 0.0f;
    const float dt1 = 0.003f;

    fused_angle.angle += (last_gyro_z + gyro_z) * 0.5f * dt1;
    fused_angle.angle = CLAMPF(fused_angle.angle, -10.0f, 10.0f);

    if (sensor_err != 0.0f || digital(3) == 1) {
        fused_angle.angle = fused_angle.angle * (1.0f - fused_angle.alpha) + sensor_err * fused_angle.alpha;
        fused_angle.error = fused_angle.angle * (1.0f - fused_angle.alpha) +
                            sensor_err * fused_angle.alpha * fused_angle.times;
    } else {
        fused_angle.error = fused_angle.angle * fused_angle.times;
    }

    last_gyro_z = gyro_z;
    fused_angle.error = CLAMPF(fused_angle.error, -30.0f, 30.0f);

    return lowout(fused_angle.error, 0.5f);
}

/* 低通滤波: a 为参数 */
static float lowout(float input, float a)
{
    static float low_out = 0.0f;
    low_out = a * input + (1.0f - a) * low_out;
    return low_out;
}