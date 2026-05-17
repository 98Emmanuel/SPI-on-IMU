/*
 * uart_Debug.c
 *
 *  Created on: May 14, 2026
 *      Author: emman
 */

#include "uart_Debug.h"

#include <string.h>
#include <stdio.h>

UART_HandleTypeDef * uart_handle;

void UART_Init(UART_HandleTypeDef * huart){

	uart_handle = huart;

}

static void UART_Print_Char(char * msg){ // Please why am I passing the ,sg as a pointer variable

	HAL_UART_Transmit(uart_handle, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);

}

void UART_Load_Reg_Msg(char * name, uint8_t value){ // Yet here I am passing the uint8_t as a variable

	char msg[64];

	snprintf(msg, sizeof(msg), "Value in the %s register is : 0x%02X\n\r", name, value);

	UART_Print_Char(msg);
}

void UART_Load_Read_Msg(char * name, float a, float b, float c){

	char msg[64];

	snprintf(msg, sizeof(msg), "The %s readings is : %.2f, %.2f, %.2f\n\r", name, a, b, c);

	UART_Print_Char(msg);
}

void UART_Load_Flt_Msg(float temperature){

	char msg[64];

	snprintf(msg, sizeof(msg), "Temperature is : %.3f\n\r", temperature);

	UART_Print_Char(msg);

}
