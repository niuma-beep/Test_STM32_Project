#include "Foccontrol.h"

float Ia,Ib,Ic,Iq,Id,NowAngle,Iapha,Ibeda,ElectAngle;           //定义电流变量
float Ua,Ub,Uc,Uapha,Ubeda;            //定义三相电压
float Udef;                //Udef为期望电压（转矩控制）,Udc为电源电压
int number=0;            //定义扇区号
float NowAngle2;
extern float compare1,compare2,compare3;
//float compare1,compare2,compare3;                               //定义三路占空比 
float t1,t2,t0,t7;              //定义其余两个标注向量的时间
extern float private_angle;
void motor_roll(void)
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,20);
	HAL_Delay(10);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,20);
	HAL_Delay(10);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,20);
	HAL_Delay(10);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
}
void motor_Angle(float x)
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
	HAL_Delay(5);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
	HAL_Delay(5);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
	HAL_Delay(5);
}
//将整个圆周分为六个扇区
void motor_control1(float x)     //0°矢量  100
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
}
void motor_control2(float x)     //60°矢量  110
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
}
void motor_control3(float x)     //-60°矢量 101
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
}
void motor_control4(float x)     //120°矢量  010
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
}
void motor_control5(float x)     //-120°矢量 001
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
}
void motor_control6(float x)    //180°矢量   011
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
}
void motor_control7(float x)    //0矢量控制，无转矩 111
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,x);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,x);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,x);
}
void motor_control0(void)    //0矢量控制，无转矩    000
{
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0);      
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0);
}
void motor_roll1(float x)
{
	  motor_control0();
	HAL_Delay(5);
	  motor_control1(x);
	HAL_Delay(5);
	  motor_control2(x);
	HAL_Delay(5);
	  motor_control4(x);
	HAL_Delay(5);
	  motor_control6(x);
	HAL_Delay(5);
	  motor_control5(x);
	HAL_Delay(5);
	  motor_control3(x);
	HAL_Delay(5);
	  motor_control7(x);
	HAL_Delay(5);
}
// 高效扇区判断实现
int DetermineSector(float Ualpha, float Ubeta)
{
    int sector = 0;
    
    // 计算判断变量
    float v1 = Ubeta;
    float v2 = 0.8660254 * Ualpha - 0.5 * Ubeta; // sin(60°)×Ualpha - cos(60°)×Ubeta
    float v3 = -0.8660254 * Ualpha - 0.5 * Ubeta; // -sin(60°)×Ualpha - cos(60°)×Ubeta
//    float select=Ubeda/Ualpha;   //求两者之比
//	if((Ubeta>0)&&(Ualpha>0)&&(select<1.732050807))   //0-60°
//		sector=1;
//	else if((Ubeta>0)&&(select>1.732050807)||(select<-1.732050807))  //60-120°
//		sector=2;
//	else if((Ubeta>0)&&(Ualpha<0)&&(select>-1.732050807))     //120°-180°
//		sector=3;
//	else if((Ubeta<0)&&(Ualpha<0)&&(select<1.732050807))    //180°-240°
//		sector=4;
//	else if((Ubeta<0)&&(select<-1.732050807)||(select>1.732050807))        //240°-300°
//		sector=5;
//	else if((Ubeta<0)&&(Ualpha>0)&&(select>-1.732050807))   //300°-360°
//		sector=6;
	//Vofa_data(v1,v2,v3);
    // 根据符号判断
    if (v1 > 0) sector += 1;
    if (v2 > 0) sector += 2;
    if (v3 > 0) sector += 4;
    
    // 映射到扇区号
    const int sector_map[8] = {0, 2, 6, 1, 4, 3, 5, 0};
    return sector_map[sector];
}
void FOC_TransFormer(float Id,float Iq)          //Id不需要，Iq表示期望转矩
{
	NowAngle=bsp_as5600GetRawAngle()/4096.0*2*PI*POLARITY;      //获取当前角度值
	
	Iapha=cos(NowAngle)*Id-sin(NowAngle)*Iq;           //Park反变换
	Ibeda=cos(NowAngle)*Iq+sin(NowAngle)*Id;
//Rev-clark变换
	Ia=Iapha;
	Ib=(sqrt(3)*Ibeda-Iapha)/2.0;
	Ic=(-sqrt(3)*Ibeda-Iapha)/2.0;
	
	Ua=Ia*R;    //计算三相电压
	Ub=Ib*R;
	Uc=Ic*R;
	
	if(Ua>Udc)
		Ua=Udc;
	if(Ub>Udc)
		Ub=Udc;
	if(Uc>Udc)
		Uc=Udc;
	
	compare1=Ua/Udc*PwmTime;
	compare2=Ub/Udc*PwmTime;
	compare3=Uc/Udc*PwmTime;
	
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,compare1);        //输出给各个PWM占空比
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,compare2);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,compare3);
}
void FOC_SPWM_Control(float x,float y,float Tpwm,int ARR)             //输入电压值Uapha和Ubeda
{
    //输出变量初始化
float Tcm1 = 0;
float Tcm2 = 0;
float Tcm3 = 0;
int   sector = 0;
float Valpha=x;
float Vbeta=y;
float X,Y,Z,T1,T2,T3,ta,tb,tc;
//扇区计算
//N与扇区对应的关系
//  3   1   5    4  6  2
//  I  II  III  IV  V  VI
	float Vref1,Vref2,Vref3;
Vref1 = Vbeta;
Vref2 = (1.7320508*Valpha-Vbeta)*0.5;
Vref3 = (-1.7320508*Valpha-Vbeta)*0.5;

if(Vref1>0)
    sector = 1;
if(Vref2>0)
    sector = sector+2;
if(Vref3>0)
    sector = sector+4;
//扇区内合成矢量作用时间计算
X = sqrt(3)*Vbeta*Tpwm/Udc;
Y = Tpwm/Udc*(1.5*Valpha+0.866025*Vbeta);
Z = Tpwm/Udc*(-1.5*Valpha+0.866025*Vbeta);

switch(sector)
{
	case 1:                  //扇区二
	{T1 = Z;T2 = Y;}break;
    case 2:                 //扇区六
	{T1 = Y;T2 = -X;}break;
    case 3:                  //扇区一
	{T1 = -Z;T2 = X;}break;
    case 4:                  //扇区四
	{T1 = -X;T2 = Z;}break;
    case 5:                  //扇区三
	{T1 = X;T2 = -Y;}break;
    case 6:                  //扇区五
	{T1 = -Y;T2 = -Z;}break;
}
//过调制处理
if(T1+T2>Tpwm)
{
	T1 = Tpwm*T1/(T1+T2);
    T2 = Tpwm*T2/(T1+T2);
}
else
{
	T1 = T1;
    T2 = T2;
}
//扇区内合成矢量切换点时间计算
//此处为7段式，两个零矢量000 111 111插在中间，000均分插在两端
ta = (Tpwm-(T1+T2))/4;      //只空了半个空矢量周期    //三种组合方式
tb = ta+T1*0.5;               //空矢量周期+半个T1周期（空了一个空矢量周期+半个T2周期）
tc = tb+T2*0.5;               //高电平只持续了半个空矢量周期
//输出调制信号
switch(sector)
{
	case 1 :              //扇区二
	{Tcm1 = tb;
        Tcm2 = ta;
        Tcm3 = tc;}
		break;
    case 2 :            //扇区六
	{Tcm1 = ta;
        Tcm2 = tc;
        Tcm3 = tb;
	}
	break;
    case 3 :              //扇区一
	{Tcm1 = ta;
        Tcm2 = tb;
        Tcm3 = tc;}
	break;
    case 4 :              //扇区四
	{Tcm1 = tc;
        Tcm2 = tb;
        Tcm3 = ta;}
	break;
    case 5 :              //扇区三
	{Tcm1 = tc;
        Tcm2 = ta;
        Tcm3 = tb;}
	break;
    case 6 :              //扇区五
	{Tcm1 = tb;
        Tcm2 = tc;
        Tcm3 = ta;}
	break;
}
//输入到MCU中的调制信号
	Tcm1 = 2*Tcm1/Tpwm;     //计算时间持续比例
	Tcm2 = 2*Tcm2/Tpwm;
	Tcm3 = 2*Tcm3/Tpwm;

	Tcm1 = Tcm1*ARR; 
	Tcm2 = Tcm2*ARR; 
	Tcm3 = Tcm3*ARR;

	compare1=Tcm1;
	compare2=Tcm2;
	compare3=Tcm3;

    __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,Tcm1);        //输出给各个PWM占空比
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,Tcm2);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,Tcm3);
}
void FOC_control1(float Id,float Iq)          //Id不需要，Iq表示期望转矩
{
	float NowAngle1=bsp_as5600GetRawAngle()*0.00048828125*PI*POLARITY;      //获取当前电角度值
	float Tpwm1=2*PwmTime*0.000000027777;                              //计算PWM的周期
	
	Iapha=cos(NowAngle1)*Id-sin(NowAngle1)*Iq;           //Park反变换
	Ibeda=cos(NowAngle1)*Iq+sin(NowAngle1)*Id;
	
	Uapha=Iapha*R;        //计算电压值
	Ubeda=Ibeda*R;
	
	FOC_SPWM_Control(Uapha,Ubeda,Tpwm1,PwmTime);   //开始调制SVPWM
}