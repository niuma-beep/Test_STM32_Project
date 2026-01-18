#include "vofa.h"
#include "stdio.h"
#include "string.h"
extern int16_t ACCEL_XOUT;
extern int16_t ACCEL_YOUT;
extern int16_t ACCEL_ZOUT;
char tail[4]={0x00,0x00,0x80,0x7f};  
void Vofa_data(float data1,float data2,float data3)
{
//    int16_t data[3];  
    float data[3];	
    float tempFloat[3];   
    uint8_t tempData[16];   
 
    data[0] = data1;
    data[1] = data2;
    data[2] = data3;
//    data[3] = data4;
//    data[4] = data5;
//    data[5] = data6;
 
    tempFloat[0] = (float)data[0];    
    tempFloat[1] = (float)data[1];
    tempFloat[2] = (float)data[2];
//    tempFloat[3] = (float)data[3];
//    tempFloat[4] = (float)data[4];
//    tempFloat[5] = (float)data[5];
 
    memcpy(tempData,(uint8_t *)tempFloat, sizeof(tempFloat));  
 
    tempData[12] = 0x00;
    tempData[13] = 0x00;
    tempData[14] = 0x80;
    tempData[15] = 0x7f;
 
    HAL_UART_Transmit(&huart1,tempData,16,0xffff);
}
void Vofa_datas(float data1,float data2,float data3,float data4,float data5,float data6)
{
//    int16_t data[3];  
    float data[6];	
    float tempFloat[6];   
    uint8_t tempData[28];   //传送字节数4*6+4=28
 
    data[0] = data1;
    data[1] = data2;
    data[2] = data3;
    data[3] = data4;
    data[4] = data5;
    data[5] = data6;
 
    tempFloat[0] = (float)data[0];     
    tempFloat[1] = (float)data[1];
    tempFloat[2] = (float)data[2];
    tempFloat[3] = (float)data[3];
    tempFloat[4] = (float)data[4];
    tempFloat[5] = (float)data[5];
 
    memcpy(tempData,(uint8_t *)tempFloat, sizeof(tempFloat));  
 
    tempData[24] = 0x00;
    tempData[25] = 0x00;
    tempData[26] = 0x80;
    tempData[27] = 0x7f;
 
    HAL_UART_Transmit(&huart1,tempData,28,0xffff);
}
void Vofa_data1(float data1,float data2,float data3,float data4,float data5)
{
//    int16_t data[3];  
    float data[5];	
    float tempFloat[5];   
    uint8_t tempData[24];   
 
    data[0] = data1;
    data[1] = data2;
    data[2] = data3;
    data[3] = data4;
	data[4] = data5;
//    data[4] = data5;
//    data[5] = data6;
 
    tempFloat[0] = (float)data[0];     
    tempFloat[1] = (float)data[1];
    tempFloat[2] = (float)data[2];
    tempFloat[3] = (float)data[3];
	tempFloat[4] = (float)data[4];
//    tempFloat[4] = (float)data[4];
//    tempFloat[5] = (float)data[5];
 
    memcpy(tempData,(uint8_t *)tempFloat, sizeof(tempFloat));  //将tempfloat数据赋值给tempdata
 
    tempData[20] = 0x00;//协议尾部
    tempData[21] = 0x00;
    tempData[22] = 0x80;
    tempData[23] = 0x7f;
 
    HAL_UART_Transmit(&huart1,tempData,24,0xffff);//通过串口发送数据
}