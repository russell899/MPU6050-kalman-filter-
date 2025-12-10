#ifndef __Light_Sensor_H
#define __Light_Sensor_H


void Light_Sensor_GPIOinit(void);
u16 Lsens_Get_Val(void); //得到某个通道10次采样平均值


#endif
