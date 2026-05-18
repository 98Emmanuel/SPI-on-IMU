/*
 * spi_tools.c
 *
 *  Created on: May 15, 2026
 *      Author: emman
 */

#include "spi_tools.h"
#include "uart_Debug.h"

SPI_HandleTypeDef * spi_handle;

#define 		IMU_CS_LOW()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define 		IMU_CS_HIGH()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

#define 		SPI_READ_BIT			0X80
#define			SPI_WRITE_BIT			0X7F

void SPI_Tools_Init(SPI_HandleTypeDef  * hspi){
	spi_handle = hspi;
}

uint8_t SPI_Read(uint8_t reg, char *name){
	  uint8_t read_tx[2];

	  uint8_t read_rx[2];

	  read_tx[0] = reg | SPI_READ_BIT;
	  read_tx[1] = 0x00;

	  IMU_CS_LOW();

	  HAL_SPI_TransmitReceive(spi_handle, read_tx, read_rx, 2, HAL_MAX_DELAY);

	  IMU_CS_HIGH();

	  UART_Load_Reg_Msg(name, read_rx[1]);

	  return read_rx[1];

  }

 void SPI_MultiReg_Read(uint8_t reg, int16_t *z_raw, int16_t *y_raw, int16_t *x_raw){
	uint8_t multi_read_tx[7];
	uint8_t multi_read_rx[7];

	multi_read_tx[0] = reg | SPI_READ_BIT;
	multi_read_tx[1] = 0x00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(spi_handle, multi_read_tx, multi_read_rx, 7, HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*z_raw = (int16_t)(multi_read_rx[2] << 8 | multi_read_rx[1]);

	*y_raw = (int16_t)(multi_read_rx[4] << 8 | multi_read_rx[3]);

	*x_raw = (int16_t)(multi_read_rx[6] << 8 | multi_read_rx[5]);
}

void SPI_Write(uint8_t reg, uint8_t value){
	uint8_t write_tx[2];

	write_tx[0] = reg & SPI_WRITE_BIT;
	write_tx[1] = value;

	IMU_CS_LOW();

	HAL_SPI_Transmit(spi_handle, write_tx, 2, HAL_MAX_DELAY);

	IMU_CS_HIGH();
}


