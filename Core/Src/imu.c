/*
 * imu.c
 *
 *  Created on: May 17, 2026
 *      Author: emman
 */


#include "imu.h"
#include "spi_tools.h"
#include "uart_Debug.h"

#include <string.h>
#include <stdio.h>

SPI_HandleTypeDef * hspi_handle;

int16_t az_raw;

int16_t ay_raw;

int16_t ax_raw;


// Gyroscope variables
int16_t gx_raw;

int16_t gy_raw;

int16_t gz_raw;

float gyro_bias_x = 0.0f;

float gyro_bias_y = 0.0f;

float gyro_bias_z = 0.0f;

#define 		IMU_CS_LOW()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define 		IMU_CS_HIGH()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

#define 		SPI_READ_BIT			0X80
#define			SPI_WRITE_BIT			0X7F

#define			CTRL1					0X10
#define 		CTRL2					0X11
#define 		CTRL3					0X12
#define 		CTRL6					0X15

#define			CTRL8					0X17
#define 		TEMP_L					0x20
#define 		TEMP_H					0x21

#define 		GYRO_SAMPLES			500

void IMU_Init(){


	//  This is done to ensure that there is communication
	  SPI_Read(0X0F, "Whoami");

	//  I now want to power on the accelerometer (Mark you that the accelerometer register is CTRL1)
	  uint8_t accelerometer = SPI_Read(CTRL1, "Accelerometer");

	  accelerometer &= 0x00;

	  accelerometer |= 0X24;

	  SPI_Write(CTRL1, accelerometer);

	//  SPI_Read(CTRL1, "Accelerometer2");

	//  I want to do register auto-increment (Mark you that the if_inc register is CTRL3)

	  uint8_t if_inc = SPI_Read(CTRL3, "If-Inc");

	  if_inc &= 0x00;

	  if_inc |= 0x44;

	  SPI_Write(CTRL3, if_inc);

	//  SPI_Read(CTRL3, "If-Inc2");

	//  I want to set the full-scale to 2g. (Mark you that Fs register is CTRL8)

	  uint8_t fs = SPI_Read(CTRL8, "Fullscale");

	  fs &= 0x00;

	  fs |= 0xFC;

	  SPI_Write(CTRL8, fs);

	//  SPI_Read(CTRL8, "fs2");

	//  Now we are ready to read the accelerometer data


	//   Power on the gyroscope(Mark you that the gyroscope register is

	  uint8_t gyroscope = SPI_Read(CTRL2, "Gyroscope");

	  gyroscope &= 0x00;

	  gyroscope |= 0X04;  //high performance and at a frequency of 30Hz

	  SPI_Write(CTRL2, gyroscope);

	//  Set Full Scale for the Gyroscope

	  uint8_t gyro_fs = SPI_Read(CTRL6, "Gyro_fs");

	  gyro_fs &= 0x00;

	  gyro_fs |= 0x01;

	  SPI_Write(CTRL6, gyro_fs);

	  //  SPI_Read(CTRL6, "Gyro_fs2");

	  //  Now we can read the Gyroscope registers(Check out the function IMU_Gyro_Read())
}

static void IMU_Accel_Read(int16_t *az_raw, int16_t *ay_raw, int16_t *ax_raw){
	uint8_t accel_read_tx[7];
	uint8_t accel_read_rx[7];

	accel_read_tx[0] = 0x28 | SPI_READ_BIT;
	accel_read_tx[1] = 0x00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(hspi_handle, accel_read_tx, accel_read_rx, 7, HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*az_raw = (int16_t)(accel_read_rx[2] << 8 | accel_read_rx[1]);

	*ay_raw = (int16_t)(accel_read_rx[4] << 8 | accel_read_rx[3]);

	*ax_raw = (int16_t)(accel_read_rx[6] << 8 | accel_read_rx[5]);
}


void IMU_Accel_Read_Conv(){
	IMU_Accel_Read(&az_raw, &ay_raw, &ax_raw);

	float az_g = az_raw * 0.000061f;

	float ay_g = ay_raw * 0.000061f;

	float ax_g = ax_raw * 0.000061f;

//	char msg1[64];
//
//	int len1 = snprintf(msg1, sizeof(msg1), "\nA_z : %.3f A_y : %.3f A_x : %.3f \n\r", az_g, ay_g, ax_g);
//
//	HAL_UART_Transmit(&huart2, (uint8_t *)msg1, len1, HAL_MAX_DELAY);

	UART_Load_Read_Msg("Accel", az_g, ay_g, ax_g);
}

static void IMU_Gyro_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw){
	uint8_t gyro_read_tx[7];
	uint8_t gyro_read_rx[7];

	gyro_read_tx[0] = 0x22 | SPI_READ_BIT;
	gyro_read_tx[1] = 0X00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(hspi_handle, gyro_read_tx, gyro_read_rx, 7, HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*gx_raw = (int16_t) (gyro_read_rx[2] << 8 | gyro_read_rx[1]);

	*gy_raw = (int16_t) (gyro_read_rx[4] << 8 | gyro_read_rx[3]);

	*gz_raw = (int16_t) (gyro_read_rx[6] << 8 | gyro_read_rx[5]);


}

void IMU_Gyro_Read_Conv(){
	IMU_Gyro_Read(&gx_raw, &gy_raw, &gz_raw);

	float gx_dps = gx_raw * 0.00875;

	float gy_dps = gy_raw * 0.00875;

	float gz_dps = gz_raw * 0.00875;

//	char msg2[64];
//
//	int len2 = snprintf(msg2, sizeof(msg2), "G_x : %.3f G_y : %.3f  G_z : %.3f ", gx_dps, gy_dps, gz_dps);
//
//	HAL_UART_Transmit(&huart2, (uint8_t *)msg2, len2, HAL_MAX_DELAY);

	UART_Load_Read_Msg("Gyro", gx_dps, gy_dps, gz_dps);
}

int16_t IMU_Read_Temp(){
	uint8_t temp_l = SPI_Read(TEMP_L, "Temp_l"); // Recall that all the times when you are reading the registers you will always use the int8_t data type!
	uint8_t temp_h = SPI_Read(TEMP_H, "Temp_h");

	return (int16_t)(temp_h << 8 | temp_l);
}

void IMU_Read_Temp_Conv(){
	int16_t raw = IMU_Read_Temp();

	float temperature = 25.0f + (raw / 256.0f);

	UART_Load_Flt_Msg(temperature);
}

static void Gyro_Calibrate(float *gyro_bias_x, float *gyro_bias_y, float *gyro_bias_z){

	int32_t sum_x = 0;

	int32_t sum_y = 0;

	int32_t sum_z = 0;

	for(int i = 0; i < GYRO_SAMPLES; i++){
		IMU_Gyro_Read(&gx_raw, &gy_raw, &gz_raw);

		sum_x += gx_raw;

		sum_y += gy_raw;

		sum_z += gz_raw;

	}

	*gyro_bias_x = (float) sum_x / GYRO_SAMPLES;

	*gyro_bias_y = (float) sum_y / GYRO_SAMPLES;

	*gyro_bias_z = (float) sum_z / GYRO_SAMPLES;
}

static void IMU_Gyro_Calibrated_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw){

	Gyro_Calibrate(&gyro_bias_x, &gyro_bias_y, &gyro_bias_z);

	uint8_t gyro_read_tx[7];
	uint8_t gyro_read_rx[7];

	gyro_read_tx[0] = 0x22 | SPI_READ_BIT;
	gyro_read_tx[1] = 0X00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(hspi_handle, gyro_read_tx, gyro_read_rx, 7, HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*gx_raw = (int16_t) ((gyro_read_rx[2] << 8 | gyro_read_rx[1]) - gyro_bias_x);

	*gy_raw = (int16_t) ((gyro_read_rx[4] << 8 | gyro_read_rx[3]) - gyro_bias_y);

	*gz_raw = (int16_t) ((gyro_read_rx[6] << 8 | gyro_read_rx[5]) - gyro_bias_z);


}

void IMU_Gyro_Calibrated_Read_Conv(){
	IMU_Gyro_Calibrated_Read(&gx_raw, &gy_raw, &gz_raw);

	float gx_dps = gx_raw * 0.00875;

	float gy_dps = gy_raw * 0.00875;

	float gz_dps = gz_raw * 0.00875;

	UART_Load_Read_Msg("Gyro", gx_dps, gy_dps, gz_dps);

//	char msg2[64];
//
//	int len2 = snprintf(msg2, sizeof(msg2), "\nCalibrated \n\r G_x : %.3f G_y : %.3f  G_z : %.3f \n\r", gx_dps, gy_dps, gz_dps);
//
//	HAL_UART_Transmit(&huart2, (uint8_t *)msg2, len2, HAL_MAX_DELAY);
}
