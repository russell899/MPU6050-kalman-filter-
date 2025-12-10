#include "stm32f10x.h"                  // Device header
#include "lightsensor.h"
#include "adc.h"
#include "OLED.h"
#include "LED.h"
#include "sys.h"
#include "HC.h"
#include "BAZZER.h"
#include "Delay.h"
#include "HX711.h"
#include "INFRARED.h"
#include "Timer.h"
#include "usart.h"
#include "beep.h"
#include "onenet.h"
#include "esp8266.h"
#include "stdio.h"

u16 light;
float length;
u32 Length;
u32 WEIGHT;
u16 NUM;
const char *topics[] = {"/mysmarthome/sub"};

int main (void)
{ 
	 unsigned short timeCount = 0;	//发送间隔变量
	 unsigned char *dataPtr = NULL;
   NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);//设置中断优先级分组为组2：2位抢占优先级，2位响应优先级
   Adc_Init();
	 HX711_GPIO_Init();
	 Usart1_Init(115200);
	 Usart2_Init(115200);
	 Get_Tare();
	 Light_Sensor_GPIOinit();
	 LED_Init();
	 BAZZER_Init();
	 Infrared_Init();
	 Timer_Init();
   Beep_Init();
	 OLED_Init();
   OLED_ShowString(1,1,"weight:");
   OLED_ShowChar(1,12,'g');
	 OLED_ShowString(3,1,"light:");
	 OLED_ShowString(2,1,"Length:");
   OLED_ShowString(2,14,"cm");
	 OLED_ShowString(4,1,"TIME:");
   HC_Init();
	 UsartPrintf(USART_DEBUG, "Hardware init ok\r\n");
	 
	 ESP8266_Init();					//初始化ESP8266
	 
	 while(OneNet_DevLink())			//接入OneNET
	 Delay_ms(500);
	 
	 Beep_Set(BEEP_ON);				//鸣叫提示接入成功
	 Delay_ms(250);
	 Beep_Set(BEEP_OFF);
	
	OneNet_Subscribe(topics, 1);
	 
	while(1)
	{
		Get_Weight();
		WEIGHT = weight_value();
	  light = Lsens_Get_Val();
		length =HC_Get(); 
		Length =length*100; //eg:54.25->5425
		OLED_ShowNum(2,9,Length/1000,1);  // 千
		OLED_ShowNum(2,10,Length%1000/100,1); //百
		OLED_ShowString(2,11,".");
		OLED_ShowNum(2,12,Length%100/10,1); //十
		OLED_ShowNum(2,13,Length%10/1,1);  //个
		OLED_ShowNum(3,8, light, 3);
		OLED_ShowNum(1,8,WEIGHT,4);
		OLED_ShowNum(4,6,NUM,5);
		Delay_ms(300);
		if(light < 30 || GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2) == 1 )
		{
			LED_ON();
		}
		else
		{
			LED_OFF();
		}
	 	if(Length > 1200 || WEIGHT > 1500 || NUM == 30)
		{
			BAZZER_ON();
			Delay_ms(500);
		}
		else
		{
			BAZZER_OFF();
		} 
		
		if(++timeCount >= 500)									//发送间隔5s
		{
			UsartPrintf(USART_DEBUG, "OneNet_Publish\r\n");
			
			OneNet_Publish("pcTopic", "MQTT Publish Test");
			
			timeCount = 0;
			ESP8266_Clear();
		}
		
		dataPtr = ESP8266_GetIPD(3);
		if(dataPtr != NULL)
			OneNet_RevPro(dataPtr);
		
		Delay_ms(10);
		
	}
}
