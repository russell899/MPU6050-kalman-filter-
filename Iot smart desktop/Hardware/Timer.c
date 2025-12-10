#include "stm32f10x.h"                  // Device header


extern u16 NUM;//声明外部变量NUM

void Timer_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;//与输入滤波有关，这里选择不分频
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;//选择向上计数模式
	TIM_TimeBaseInitStructure.TIM_Period =10000 - 1;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 7200 - 1;//设置定时1s，1s后进入中断
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;//高级定时器配置，通用定时器还用不到
	
  TIM_TimeBaseInit(TIM2,&TIM_TimeBaseInitStructure);
	
	TIM_ClearFlag(TIM2,TIM_FLAG_Update);//要清除中断标志位，这是因为在时基单元初始化后，中断标志位会立刻置1，进入一次中断，如果不清除这次标志位，那么计数器就会在复位时显示0而不是1
	
	TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE);//选择更新中断
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;//使能NVIC通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;//指定NVIC线路抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;//指定NVIC线路响应优先级
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_Cmd(TIM2,ENABLE);//使能TIM
}


void TIM2_IRQHandler(void)//配置TIM2中断
{
	if(TIM_GetITStatus(TIM2,TIM_IT_Update)==SET)//判断TIM2的更新事件是否触发中断
	{
		if( GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2) == 1)
		{
		NUM++;
		}
		TIM_ClearITPendingBit(TIM2,TIM_IT_Update);//清除中断标志位
}
	}
