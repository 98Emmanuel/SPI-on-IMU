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

void SPI_Write(uint8_t reg, uint8_t value){
	uint8_t write_tx[2];

	write_tx[0] = reg & SPI_WRITE_BIT;
	write_tx[1] = value;

	IMU_CS_LOW();

	HAL_SPI_Transmit(spi_handle, write_tx, 2, HAL_MAX_DELAY);

	IMU_CS_HIGH();
}


