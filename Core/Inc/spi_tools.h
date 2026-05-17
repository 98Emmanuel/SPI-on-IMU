/*
 * spi_tools.h
 *
 *  Created on: May 15, 2026
 *      Author: emman
 */

#include "main.h"

#ifndef INC_SPI_TOOLS_H_
#define INC_SPI_TOOLS_H_

void SPI_Tools_Init(SPI_HandleTypeDef  * hspi);

uint8_t SPI_Read(uint8_t reg, char *name);

void SPI_Write(uint8_t reg, uint8_t value);



#endif /* INC_SPI_TOOLS_H_ */
