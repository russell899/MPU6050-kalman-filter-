#include "stm32f10x.h"
#include "INFRARED.h"
#include "LED.h"




//红外引脚初始化
void Infrared_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;//定义结构体变量   
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;//设置gpio为下拉输入
	GPIO_InitStructure.GPIO_Pin  =  GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed= GPIO_Speed_50MHz;
	GPIO_Init(GPIOA ,&GPIO_InitStructure);
}


//红外人体感应功能测试
//感应到人体输出高电平，离开感应区域输出低电平
//下面的判断语句中根据自己的功能来进行修改
void  infrared_LED(void)
{
	if( GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2) == 0)//如果没人，人体红外传感输出低电平，led关灯
	{
		LED_OFF();	
	}
	else
	{
		 LED_ON();;
	}
}
