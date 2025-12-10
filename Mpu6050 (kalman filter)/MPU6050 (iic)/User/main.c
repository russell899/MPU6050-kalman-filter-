#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"
#include "Serial.h"

uint8_t ID;								//定义用于存放ID号的变量
int16_t AX, AY, AZ, GX, GY, GZ;			//定义用于存放各个数据的变量

int main(void)
{
	/*模块初始化*/
	OLED_Init();		//OLED初始化
	MPU6050_Init();		//MPU6050初始化
	Serial_Init();
	
	while (1)
	{
		OLED_ShowString(1, 1, "Pitch:");		//显示静态字符串
	  //OLED_ShowHexNum(1, 4, ID, 2);		//OLED显示ID号
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);		//获取MPU6050的数据
		OLED_ShowSignedNum(2, 1, AX, 5);					//OLED显示数据
		//OLED_ShowSignedNum(3, 1, AY, 5);
		OLED_ShowSignedNum(3, 1, AZ, 5);
		//OLED_ShowSignedNum(2, 8, GX, 5);
		OLED_ShowSignedNum(2, 8, GY, 5);
		//OLED_ShowSignedNum(4, 8, GZ, 5);
	  Serial_Printf("%d,%d,%d\r\n", AX, AZ, GY);
    Delay_ms(10); //每10ms采集一次数据
	}
}
