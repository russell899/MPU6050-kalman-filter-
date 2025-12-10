#ifndef _INFRARED_H_
#define _INFRARED_H_


#define PORT GPIOA
#define PIN GPIO_Pin_2
#define GPIOB_RCC RCC_APB2Periph_GPIOA



void Infrared_Init(void);
void  infrared_LED(void);
#endif
