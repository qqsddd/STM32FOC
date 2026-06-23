#include "stm32f1xx_hal.h"
#include "tim3.h"

#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

float integral_prev_v = 0;
float error_prev_v = 0;
float time_prev_v = 0;

float integral_prev_c = 0;
float error_prev_c = 0;
float time_prev_c = 0;

float integral_prev_p = 0;
float error_prev_p = 0;
float time_prev_p = 0;

float test_dt = 0;

float My_PID_Velocity(float P, float I, float D, float error, float limit)
{
		uint64_t time = get_current_time_us();
		float dt = (time - time_prev_v) * 1e-6f;     // us >> s
	
		test_dt = dt;
	
		// P 
		float proportional = P * error;
	
		// I
		float integral = integral_prev_v + I *0.5f * (error - error_prev_v) * dt;
	
		// D
		float derivative = D * (error - error_prev_v) / dt;
	
		float output = proportional + integral + derivative;
    output = constrain(output, -limit, limit);
	
		integral_prev_v = integral;
	
		time_prev_v = time;
	
		return output;
	
}

float My_PID_Current(float P, float I, float D, float error, float limit)
{
		uint64_t time = get_current_time_us();
		float dt = (time - time_prev_c) * 1e-6f;     // us >> s
	
		// P 
		float proportional = P * error;
	
		// I
		float integral = integral_prev_c + I *0.5f * (error - error_prev_c) * dt;
	
		// D
		float derivative = D * (error - error_prev_c) / dt;
	
		float output = proportional + integral + derivative;
    output = constrain(output, -limit, limit);
	
		integral_prev_c = integral;
	
		time_prev_c = time;
	
		return output;
	
}

float My_PID_PLL(float P, float I, float D, float error, float limit)
{
		uint64_t time = get_current_time_us();
		float dt = (time - time_prev_p) * 1e-6f;     // us >> s
	
		// P 
		float proportional = P * error;
	
		// I
		float integral = integral_prev_p + I *0.5f * (error - error_prev_p) * dt;
	
		// D
		float derivative = D * (error - error_prev_p) / dt;
	
		float output = proportional + integral + derivative;
    output = constrain(output, -limit, limit);
	
		integral_prev_p = integral;
	
		time_prev_p = time;
	
		return output;
	
}