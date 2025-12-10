#ifndef __USART_H
#define __USART_H

#include "stm32f10x.h"                  // Device header


#define USART_DEBUG		USART1		//调试打印所使用的串口组


void Usart1_Init(uint32_t baud);

void Usart2_Init(uint32_t baud);

void Usart_SendString(USART_TypeDef *USARTx, unsigned char *str, unsigned short len);

void UsartPrintf(USART_TypeDef *USARTx, char *fmt,...);

#endif
