#include "stm32f1xx_hal.h"
#include "tim3.h"


uint64_t timestamp_prev_v = 0;
float y__prev_v = 0;

uint64_t timestamp_prev_c = 0;
float y__prev_c = 0;

float LowPassFilter_Velocity(float x, float Tf)
{
		uint64_t timestamp = get_current_time_us();
		float dt = (timestamp - timestamp_prev_v) * 1e-6f;
	
		if (dt > 0.3f)
		{
				y__prev_v = x;
				return x;
		}
		
		float alpha = Tf / (Tf + dt);
		
		float y = alpha * y__prev_v + (1 - alpha) * x;
		
		y__prev_v = y;
		timestamp_prev_v = timestamp;
		return y;
	
}

float LowPassFilter_Current(float x, float Tf)
{
		uint64_t timestamp = get_current_time_us();
		float dt = (timestamp - timestamp_prev_c) * 1e-6f;
	
		if (dt > 0.3f)
		{
				y__prev_c = x;
				return x;
		}
		
		float alpha = Tf / (Tf + dt);
		
		float y = alpha * y__prev_c + (1 - alpha) * x;
		
		y__prev_c = y;
		timestamp_prev_c = timestamp;
		return y;
	
}