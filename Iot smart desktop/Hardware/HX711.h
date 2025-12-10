#ifndef __HX711_H
#define __HX711_H
#include "sys.h"

#define  HX711_DATA  PAin(11)
#define  HX711_SCK   PAout(12)


// USART GPIO Òý½Åºê¶¨Òå
#define  HX711_GPIO_CLK            RCC_APB2Periph_GPIOA
#define  HX711_GPIO_APBxClkCmd     RCC_APB2PeriphClockCmd
	
#define  HX711_DATA_GPIO_PORT      GPIOA
#define  HX711_DATA_GPIO_PIN       GPIO_Pin_11	
#define  HX711_SCK_GPIO_PORT       GPIOA 
#define  HX711_SCK_GPIO_PIN        GPIO_Pin_12



void HX711_GPIO_Init(void);
uint32_t Read_HX711(void);
void Get_Tare(void);
void Get_Weight(void);
u32 weight_value(void);

#endif

