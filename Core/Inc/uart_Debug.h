/*
 * uart_Debug.h
 *
 *  Created on: May 14, 2026
 *      Author: emman
 *
 */

#include "main.h"

#ifndef INC_UART_DEBUG_H_
#define INC_UART_DEBUG_H_

void UART_Init(UART_HandleTypeDef * huart);

//void UART_Print_Char(char * msg);

void UART_Load_Reg_Msg(char * name, uint8_t value);

void UART_Load_Read_Msg(char * name, float a, float b, float c);

void UART_Load_Flt_Msg(float temperature);



#endif /* INC_UART_DEBUG_H_ */
