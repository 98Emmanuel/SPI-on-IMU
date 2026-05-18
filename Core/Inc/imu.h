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

void IMU_Accel_Read_Conv(void);

void IMU_Gyro_Read_Conv(void);

int16_t IMU_Read_Temp(void);

void IMU_Read_Temp_Conv();

void IMU_Gyro_Calibrated_Read_Conv();


//Static functions do  not need to be here on this file


#endif /* INC_IMU_H_ */
