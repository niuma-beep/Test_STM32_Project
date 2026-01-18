#ifndef Foccontrol_h
#define Foccontrol_h

//#include "stm32f1xx.h"
#include "tim.h"
#include "As5600.h"
#include "math.h"
#include "vofa.h"
#define POLARITY 7      // 更正拼写
#define PI 3.141592653589793f  // 使用float精度的π
#define PwmTime   900      //定义SPWM调制周期pwm周期
#define Udc       12.1      //定义电源电压12.2V
#define R         2.3       //定义相电阻

void motor_roll(void);
void motor_Angle(float x);
void FOC_control(float Id,float Iq);
void FOC_control1(float Id,float Iq);          //Id不需要，Iq表示期望转矩
void motor_roll1(float x);
void FOC_SPWM_Control(float x,float y,float Tpwm,int ARR);             //输入电压值Uapha和Ubeda,pwm周期,及最大计数值
#endif