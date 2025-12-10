#include "stm32f10x.h"                  // Device header
#include "adc.h"
#include "Delay.h"


void Light_Sensor_GPIOinit(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitTypeDef Light_Sensor_GPIO_InitStruct;
	Light_Sensor_GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AIN ;
	Light_Sensor_GPIO_InitStruct.GPIO_Pin = GPIO_Pin_1;
	GPIO_Init(GPIOA,&Light_Sensor_GPIO_InitStruct);
}


u16 Lsens_Get_Val(void)
{
	u32 temp_val = 0;
	u8 t;
	for(t=0;t<10;t++)//对ADC进行10次采样
	{
		temp_val+=Get_Adc(); //读取ADC值
		Delay_ms(5);
	}
	temp_val /= 10;
	if(temp_val>4000)
		temp_val = 4000;
	return (100-temp_val/40);
}
