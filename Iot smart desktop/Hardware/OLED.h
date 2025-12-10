#ifndef __OLED_H
#define __OLED_H

void OLED_Init(void); //OLED初始化函数
void OLED_Clear(void); //OLED清零函数
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);//OLED显示字符函数
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);//OLED显示字符串函数
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);//显示数字函数
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);//显示有符号字符函数
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);//显示16进制数字函数
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);//显示2进制数字函数

#endif
