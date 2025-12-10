#include "stm32f10x.h"                  // Device header

#define LED_OFF()   GPIO_SetBits(GPIOB,  GPIO_Pin_1 )
#define LED_NO()   GPIO_ResetBits(GPIOB,  GPIO_Pin_1 )

/**
   * @brief  光敏传感器DO引脚所连接32的PC14引脚的初始化，
			 PC14设置为输入模式，读取DO传过来的电平。		 
   * @param  无
   * @retval 无
   */
void Light_Sensor_GPIOinit(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC,ENABLE);
	GPIO_InitTypeDef Light_Sensor_GPIO_InitStruct;
	Light_Sensor_GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU ;
	Light_Sensor_GPIO_InitStruct.GPIO_Pin = GPIO_Pin_14;
	Light_Sensor_GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC,&Light_Sensor_GPIO_InitStruct);
}

/**
   * @brief   光敏传感器所控制的led的初始化，这里我是自己外接的led
   * @param   无
   * @retval  无
   */
void Test_Sensor_LEDinit(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	GPIO_InitTypeDef Test_Sensor_LEDinit;
	Test_Sensor_LEDinit.GPIO_Mode = GPIO_Mode_Out_PP ;
	Test_Sensor_LEDinit.GPIO_Pin = GPIO_Pin_1;
	Test_Sensor_LEDinit.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOB,&Test_Sensor_LEDinit);
	LED_OFF();   //high--->led off
}

/**
   * @brief  功能函数，读取DO电平，来控制外接LED
   * @param
   * @retval
   */
void Sensor_Contral_LED(void)
{
	//uint8_t value = 0;
	
	if( GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_14) == 0 )
	{
		LED_OFF();
	}
	else
		LED_NO(); 
	
}