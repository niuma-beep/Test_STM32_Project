#include "pid.h"
struct pid_paramter pid_control_paramter={
											.Kp=0.24,       //初始化结构体参数
											.Ki=0,
											.Kd=0,
											.old_error=0,
											.ts=0.0001,      //0.1ms
											.Cumulative_error=0,
											.Error_variation=0,
											.Kd_value=0,
											.Ki_value=0,
											.Kp_value=0,};
extern AS5600_Info_t sensor_info;
void Rotation_pid_control(float Target_vel)
{
	pid_control_paramter.errror=Target_vel-sensor_info.velocity_rpm;    //计算当前的转速误差
	
	if((pid_control_paramter.errror>0?pid_control_paramter.errror:-pid_control_paramter.errror)>1000)     //偏差过大禁止积分作用
		pid_control_paramter.Ki=0;
	else
		pid_control_paramter.Ki=0;
	pid_control_paramter.Cumulative_error+=(pid_control_paramter.errror+pid_control_paramter.old_error)*pid_control_paramter.ts*0.5;
	pid_control_paramter.Error_variation=pid_control_paramter.errror-pid_control_paramter.old_error;
	//计算PID三项的值
	pid_control_paramter.Kp_value=pid_control_paramter.Kp*pid_control_paramter.errror;   
	pid_control_paramter.Ki_value=pid_control_paramter.Cumulative_error*pid_control_paramter.Ki;  
	pid_control_paramter.Kd_value=(pid_control_paramter.errror-pid_control_paramter.old_error)/pid_control_paramter.ts*pid_control_paramter.Kd;
	
	pid_control_paramter.pid_output=pid_control_paramter.Kp_value+pid_control_paramter.Ki_value+pid_control_paramter.Kd_value;  //计算PID输出
	
	if(pid_control_paramter.pid_output>2000)    //限制PID控制器输出
		pid_control_paramter.pid_output=2000;
	pid_control_paramter.old_error=pid_control_paramter.errror;      //前一时刻误差赋值
	FOC_control1(0,-pid_control_paramter.pid_output);     //输出矢量控制
}