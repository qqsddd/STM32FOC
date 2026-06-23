#include "stm32f1xx_hal.h"
#include "SMO.h"
#include "lowpass_filter.h"
#include "PID.h"
#include "tim3.h"
#include <math.h>

#define KSMO 3.8f
#define Ts 0.00005f         //0.00005f
#define Rs 2.55f
#define Ls 0.00086f
#define flue 0.0035f
#define lowpass_filter 0.90f

#define PI 3.1415926535

//extern SMO_Input SMO_input;
float ia,ib;
float wc;    // 截止频率
float Ea_prev,Eb_prev;
float kp,ki,kd;
uint64_t time_prev;

float Sat(float x, float delta)
{
		if (x > delta)return 1.0f;
		else if (x < -delta)return -1.0f;
		else return x / delta;
}

void SMO_Init(void)
{
		wc = - logf(lowpass_filter) / Ts * (2 * PI);
		ia = 0;
		ib = 0;
		Ea_prev = 0;
		Eb_prev = 0;
		kp = 20.0f;
		ki = 0.1f;
		kd = 20.0f;
		time_prev = 0.0f;
}

void SMO_Run(SMO_Input *SMO_input, SMO_Output *SMO_Output)
{	
		// 计算电流误差
		float sa, sb;
		sa = ia - SMO_input->ia;
		sb = ib - SMO_input->ib;
	
		// 计算反电动势 
		float Ea = KSMO*Sat(sa,1);
		float Eb = KSMO*Sat(sb,1);
	
		// 低通滤波
		Ea = lowpass_filter * Ea_prev + (1 - lowpass_filter) * Ea;
		Eb = lowpass_filter * Eb_prev + (1 - lowpass_filter) * Eb;
	
		// 计算 k+1 观测电流
//		uint64_t time = get_current_time_us();
//		float dt = (float)(time - time_prev) * 1e-6f;     // us >> s
		
		ia += Ts / Ls * (SMO_input->ua - Rs * ia - Ea);
		ib += Ts / Ls * (SMO_input->ub - Rs * ib - Eb);

		
	
		// 计算角度
		//SMO_Output->theta = - atan2f(Ea,Eb);
		SMO_Output->e = sqrtf(Ea * Ea + Eb * Eb);
		SMO_Output->speed = SMO_Output->e / flue;
		SMO_Output->theta = atan2f(Eb, -Ea) + atan2f(SMO_Output->speed, wc);
		
		// 反电动势
		SMO_Output->Ea = Ea;
		SMO_Output->Eb = Eb;
		
		if (SMO_Output->theta > 2 * PI)
		{
				SMO_Output->theta -= 2 * PI;
		}
		
		if (SMO_Output->theta < 0)
		{
				SMO_Output->theta += 2 * PI;
		}
		
		// PLL
		SMO_Output->ed = -Ea * cosf(SMO_Output->theta_pll) - Eb * sinf(SMO_Output->theta_pll);
		
		SMO_Output->speed_pi = My_PID_PLL(kp, ki, kd, SMO_Output->ed,2 * PI) ;
		SMO_Output->speed_pll = SMO_Output->speed + SMO_Output->speed_pi;
		SMO_Output->theta_pll += SMO_Output->speed * 0.007f * 7;
		
		if (SMO_Output->theta_pll > 2 * PI)
		{
				SMO_Output->theta_pll -= 2 * PI;
		}
		
		if (SMO_Output->theta_pll < 0)
		{
				SMO_Output->theta_pll += 2 * PI;
		}
		 
		
		Ea_prev = Ea;
		Eb_prev = Eb;
		//time_prev = time;
	
}

