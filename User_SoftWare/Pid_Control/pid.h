#ifndef pid_h
#define pid_h
#include "Foccontrol.h"
extern float rotation;   //当前转速
struct pid_paramter   //PID结构体
{
	float Kp;
	float Ki;
	float Kd;
	
	float errror;
	float old_error;
	float ts;     //单位时间
	
	float Cumulative_error;  //误差累积值
	float Error_variation;   //误差变化值
	float Kp_value;   //三项的值
	float Ki_value;
	float Kd_value;
	
	float pid_output;   //pid控制器输出结果
};
void Rotation_pid_control(float Target_vel);
#endif