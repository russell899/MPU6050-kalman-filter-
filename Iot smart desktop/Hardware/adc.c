#include "stm32f10x.h"                  // Device header
#include "Delay.h"

void Adc_Init(void)//ADC通道初始化
{
	
	RCC_APB2PeriphClockCmd( RCC_APB2Periph_ADC1,ENABLE);//开启ADC，GPIOA时钟
	RCC_ADCCLKConfig(RCC_PCLK2_Div6); //ADC选择6分频，即12mhz、
	
	ADC_InitTypeDef ADC_InitStructure;
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;//ADC模数转换工作在单通道模式
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;//ADC数据右对齐
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;//转换由软件而不是外部触发启动
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent; //ADC1,ADC2工作在独立模式。
	ADC_InitStructure.ADC_NbrOfChannel = 1;//顺序进行规则转换ADC通道数目
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;
	ADC_Init(ADC1,&ADC_InitStructure);
	
	ADC_RegularChannelConfig(ADC1,ADC_Channel_1,1,ADC_SampleTime_239Cycles5);//ADC1,ADC通道3，第一个转换，采样时间为239.5周期
	
	ADC_Cmd(ADC1,ENABLE); //使能adc1
	
	ADC_ResetCalibration(ADC1);//重置指定的ADC1的复位寄存器
	
	while(ADC_GetResetCalibrationStatus(ADC1) == SET);//获取ADC1重置校准寄存器状态，设置状态等待
	
	ADC_StartCalibration(ADC1);
	
	while(ADC_GetCalibrationStatus(ADC1) == SET);
}

u16 Get_Adc(void)//获取ADC某个通道的值
{
	 
	 ADC_SoftwareStartConvCmd(ADC1,ENABLE);//使能指定的ADC1的软件软启动转换
	 while(ADC_GetFlagStatus(ADC1,ADC_FLAG_EOC) == RESET);//等待软件转换结束
	 return ADC_GetConversionValue(ADC1); //返回最近一次ADC1规则组转换结果
}

