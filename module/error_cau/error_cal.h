//
// Created by BZMDQZ on 2026/2/19.
//

#ifndef XUNJIXIAOCHE_ERROR_CAL_H
#define XUNJIXIAOCHE_ERROR_CAL_H

float error_calcaulate(void);
float mpuerror_calcaulate(float sensor_error, float gyro_z);

extern int left_sanjiao;
extern int right_sanjiao;

#endif //XUNJIXIAOCHE_ERROR_CAL_H