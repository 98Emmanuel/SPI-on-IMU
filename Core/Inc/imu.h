/*
 * imu.h
 *
 *  Created on: May 17, 2026
 *      Author: emman
 */
#include "main.h"


#ifndef INC_IMU_H_
#define INC_IMU_H_

void IMU_Init();

//void IMU_Accel_Read(int16_t *az_raw, int16_t *ay_raw, int16_t *ax_raw);

//void IMU_Accel_Read_Conv(void);

//void IMU_Gyro_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw);

void IMU_Gyro_Read_Conv(void);

int16_t IMU_Read_Temp(void);

void IMU_Read_Temp_Conv();

//void Gyro_Calibrate(float *gyro_bias_x, float *gyro_bias_y, float *gyro_bias_z);

//void IMU_Gyro_Calibrated_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw);

void IMU_Gyro_Calibrated_Read_Conv();





#endif /* INC_IMU_H_ */
