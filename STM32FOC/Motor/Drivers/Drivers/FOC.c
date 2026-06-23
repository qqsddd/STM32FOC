#include "stm32f1xx_hal.h"
#include "gpio.h"
#include "tim.h"
#include "tim3.h"
#include "AS5600.h"
#include "lowpass_filter.h"
#include "PID.h"
#include "ADC1.h"
#include "SMO.h"
#include <math.h>

#define PI 3.1415926535
#define voltage_power_supply 12.0
#define _3PI_2 4.71238898038f
#define SQRT3 sqrt(3)
#define DIR -1

static uint32_t open_loop_timestamp = 0;
static float shaft_angle = 0.0f;
float zero_electric_angle = 0.0;

SMO_Input SMO_input;
SMO_Output SMO_output;

float U,V,W;
float pid_v, pid_c;

float angle;

#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
//宏定义实现的一个约束函数,用于限制一个值的范围。
//具体来说，该宏定义的名称为 _constrain，接受三个参数 amt、low 和 high，分别表示要限制的值、最小值和最大值。该宏定义的实现使用了三元运算符，根据 amt 是否小于 low 或大于 high，返回其中的最大或最小值，或者返回原值。
//换句话说，如果 amt 小于 low，则返回 low；如果 amt 大于 high，则返回 high；否则返回 amt。这样，_constrain(amt, low, high) 就会将 amt 约束在 [low, high] 的范围内。



/*
			shaft_angle 机械角度     pole_pairs 极对数     zero_electric_angle偏差角度
			计算电角度
*/
float electricalAngle(float shaft_angle, int pole_pairs, float zero_electric_angle, int dir)
{
		return shaft_angle * pole_pairs * dir - zero_electric_angle;
}

// 归一化角度到 [0,2PI]
float normalizeAngle(float angle)
{
		float a = fmod(angle, 2*PI);   //取余运算可以用于归一化，列出特殊值例子算便知
		return a >= 0 ? a : (a + 2*PI);  
		//三目运算符。格式：condition ? expr1 : expr2 
		//其中，condition 是要求值的条件表达式，如果条件成立，则返回 expr1 的值，否则返回 expr2 的值。可以将三目运算符视为 if-else 语句的简化形式。
		//fmod 函数的余数的符号与除数相同。因此，当 angle 的值为负数时，余数的符号将与 _2PI 的符号相反。也就是说，如果 angle 的值小于 0 且 _2PI 的值为正数，则 fmod(angle, _2PI) 的余数将为负数。
		//例如，当 angle 的值为 -PI/2，_2PI 的值为 2PI 时，fmod(angle, _2PI) 将返回一个负数。在这种情况下，可以通过将负数的余数加上 _2PI 来将角度归一化到 [0, 2PI] 的范围内，以确保角度的值始终为正数。
}

void setPwm(float Ua, float Ub, float Uc)
{
		float dc_a = constrain(Ua / voltage_power_supply, 0.0f , 1.0f );
		float dc_b = constrain(Ub / voltage_power_supply, 0.0f , 1.0f );
		float dc_c = constrain(Uc / voltage_power_supply, 0.0f , 1.0f );
	
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,1800-round(dc_a*1800));
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,1800-round(dc_b*1800));
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,1800-round(dc_c*1800));
}

// SPWM
void FOC_SPWM(float Uq,float Ud, float angle_el)
{
		angle_el = normalizeAngle(angle_el);
	
		// 帕克逆变换
		float Ualpha =  -Uq*sin(angle_el); 
		float Ubeta = Uq*cos(angle_el);
	
		SMO_input.ua = Ualpha;
		SMO_input.ub = Ubeta;

		 // 克拉克逆变换
		float Ua = Ualpha + voltage_power_supply/2;
		float Ub = (sqrt(3)*Ubeta-Ualpha)/2 + voltage_power_supply/2;
		float Uc = (-Ualpha-sqrt(3)*Ubeta)/2 + voltage_power_supply/2;
		
		setPwm(Ua, Ub, Uc);
}

void FOC_SVPWM(float Uq,float Ud, float angle_el)
{
		angle_el = normalizeAngle(angle_el);
	
		// 帕克逆变换
		float Ualpha =  -Uq*sin(angle_el); 
		float Ubeta = Uq*cos(angle_el);
	    
		// 判断扇区
		Ualpha = Ualpha;
		Ubeta = Ubeta;
		
		float sector_array[3];
		uint8_t sector = 0;
		uint8_t N = 0;
	
		sector_array[0] = Ubeta;
		sector_array[1] = SQRT3 * Ualpha - Ubeta;
		sector_array[2] = -SQRT3 * Ualpha - Ubeta;
	
		if(sector_array[0]>0)N += 1;
		if(sector_array[1]>0)N += 2;
		if(sector_array[2]>0)N += 4;
	
		switch(N){
        case 3:
            sector = 1;
            break;
        case 1:
            sector = 2;
            break;
        case 5:
            sector = 3;
            break;
        case 4:
            sector = 4;
            break;
        case 6:
            sector = 5;
            break;
        case 2:
            sector = 6;
            break;
    }
		
		
		// 计算矢量时间
		float Udc = voltage_power_supply * 1.5f;    
		float K = (float)3600 * SQRT3/Udc;
		
		float X = K *(Ubeta);
    float Y = K *(SQRT3 * Ualpha / 2 + Ubeta / 2);
    float Z = K *(-SQRT3 * Ualpha / 2 + Ubeta / 2);
		
		uint32_t T4 = 0, T6 = 0;
    uint32_t Ta = 0, Tb = 0, Tc = 0;
    uint32_t T1 = 0, T2 = 0, T3 = 0;

    switch(sector){
        case 1:
            T4 = Z;
            T6 = Y;
            break;
        case 2:
            T4 = Y;
            T6 = -X;
            break;
        case 3:
            T4 = -Z;
            T6 = X;
            break;
        case 4:
            T4 = -X;
            T6 = Z;
            break;
        case 5:
            T4 = X;
            T6 = -Y;
            break;
        case 6:
            T4 = -Y;
            T6 = -Z;
            break;
    }
		
		T4 = (T4 > 0) ? T4 : -T4;
		T6 = (T6 > 0) ? T6 : -T6;
		
		// 
		if(T4+T6 > 3600){
        T4 = T4/(T4+T6) *3600;
        T6 = T6/(T4+T6) *3600;
    }
		
		Ta = (3600-T4-T6)/4;
    Tb = Ta + T4/2;
    Tc = Tb + T6/2;
		
		switch(sector){
        case 1:
            T1 = Ta;
            T2 = Tb;
            T3 = Tc;
            break;
        case 2:
            T1 = Tb;
            T2 = Ta;
            T3 = Tc;
            break;
        case 3:
            T1 = Tc;
            T2 = Ta;
            T3 = Tb;
            break;
        case 4:
            T1 = Tc;
            T2 = Tb;
            T3 = Ta;
            break;
        case 5:
            T1 = Tb;
            T2 = Tc;
            T3 = Ta;
            break;
        case 6:
            T1 = Ta;
            T2 = Tc;
            T3 = Tb;
            break;
    }
		
		// PWM输出
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,round(T1));
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,round(T2));
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,round(T3));
			
		U = T1 / 1800.0f * 12.0f;  
		V = T2 / 1800.0f * 12.0f;
		W = T3 / 1800.0f * 12.0f;
		
}

// 核心开环速度控制函数
float velocityOpenloop(float target_velocity) {
    // 1. 获取当前微秒时间戳（简单利用 TIM3 计数，不考虑 32 位溢出，但 16 位溢出后差值计算仍正确）
    uint32_t now_us = TIM3->CNT;            // 实际只能到 65535，但下面用无符号减法没问题
    // 为了更好的精度，可以扩展成 32 位，此处简化演示

    // 2. 计算时间差（秒）
    uint32_t dt_us = now_us - open_loop_timestamp;   // 无符号减法，溢出正确
    if (dt_us > 500000) dt_us = 1000;                // 异常间隔 >0.5s 则强制 1ms
    float Ts = dt_us * 1e-6f;

    // 3. 角度积分
    shaft_angle = normalizeAngle(shaft_angle + target_velocity * Ts);

    // 4. 电压输出（固定为 Vbus/3）
    float Uq = voltage_power_supply / 3.0f;
    float elec_angle = electricalAngle(shaft_angle, 7, 0, DIR);   // 极对数 7
    FOC_SPWM(Uq, 0.0f, elec_angle);

    // 5. 更新时间戳
    open_loop_timestamp = now_us;

    return Uq;
}


// 闭环位置控制
void Motor_Control_Angle(float motor_target)
{
		float Kp = 0.133;
		float Sensor_Angle = getAngle();
		FOC_SPWM(constrain(Kp*(motor_target-DIR*Sensor_Angle)*180/PI,-6,6),0,electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR));
}

// 速度PID闭环
float Motor_Control_Velocity(float motor_target)
{
	
//		float Kp = 0.1;
//		float Ki = 0.01;
//		float Kd = 0.0;
		
		float Kp = 0.01;
		float Ki = 0.045;
		float Kd = 0.0;
		
		//float Sensor_Angle = getAngle();
		//float Sensor_Velocity = DIR * getVelocity();
		float Sensor_Velocity = LowPassFilter_Velocity(DIR * getVelocity(), 0.133f);   // 速度滤波0.00001f
		float error = motor_target - Sensor_Velocity;
		angle = electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR);
		pid_v = My_PID_Velocity(Kp,Ki,Kd,error,6);
		FOC_SVPWM(pid_v,0,angle);
		
		//FOC_SPWM(constrain(Kp*(motor_target-Sensor_Velocity),-6,6),0,electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR));
		return Sensor_Velocity;
}

float current_transform(float *current_array)
{
		float angle_el = electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR);
		angle_el = normalizeAngle(angle_el);
	
		// 克拉克变换
		float Ia = current_array[0];
		float Ib = (current_array[1] - current_array[3]) / SQRT3;
	
		// 滑膜观测赋值
		SMO_input.ia = Ia;
		SMO_input.ib = Ib;
	
		// 帕克变换
		float Id = Ia * cos(angle_el) + Ib * sin(angle_el);
		float Iq = -Ia * sin(angle_el) + Ib * cos(angle_el);
	
		return Iq;
}

// 速度电流PID闭环
float Motor_Control_Velocity_Current(float motor_target)
{
	
		float Kp_v = 0.02;
		float Ki_v = 0.001;
		float Kd_v = 0.0;
	
		float Kp_i = 4.0f;
		float Ki_i = 0.5f;
		float Kd_i = 0.0;
		
		float Sensor_Velocity = LowPassFilter_Velocity(DIR * getVelocity(), 0.133f);   // 速度滤波
	
		float adc[4];
	
		if (ADC_GetValue(adc) != 1)
		{	
				return -1;
		}
	
		float error = motor_target - Sensor_Velocity;
		
		// 速度环
		float current_target = My_PID_Velocity(Kp_v,Ki_v,Kd_v,error,0.5);
		pid_v = current_target;
		current_target = LowPassFilter_Velocity(current_target, 0.133f);
	
		float current = current_transform(adc);
		
		// 电流环
		float Uq = My_PID_Current(Kp_i,Ki_i,Kd_i,current_target - current,6); 
		pid_c = Uq;
		FOC_SVPWM(Uq,0,electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR));
		//FOC_SPWM(constrain(Kp*(motor_target-Sensor_Velocity),-6,6),0,electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR));
		return Sensor_Velocity;
}


// 闭环位置控制
float Motor_Control_Angle_Init(void)
{
		FOC_SPWM(3, 0,_3PI_2);
		HAL_Delay(3000);
		zero_electric_angle = electricalAngle(getAngle_Without_track(),7,zero_electric_angle,DIR);
		FOC_SPWM(0, 0,_3PI_2);
	
		return zero_electric_angle;
}

void FOC_Init(void)
{
		HAL_TIM_Base_Start(&htim2);   // 在 main() 中调用一次
		start_timer_for_measurement();
		
		HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);  // 启动通道1 (PA0)
		HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);  // 启动通道2 (PA1)
		HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);  // 启动通道3 (PA2)
	
		Motor_Control_Angle_Init();
}
