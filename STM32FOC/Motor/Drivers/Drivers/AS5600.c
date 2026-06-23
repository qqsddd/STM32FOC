#include "stm32f1xx_hal.h"
#include "AS5600.h"
#include "i2c.h"
#include "tim3.h"
#include <math.h>
#include <stdlib.h>

#define PI 3.1415926535


int32_t full_rotations = 0; // full rotation tracking;
float angle_prev = 0; // 最后一次调用 getSensorAngle() 的输出结果，用于得到完整的圈数和速度
float last_angle = 0;
uint64_t last_time_us = 0;

extern I2C_HandleTypeDef hi2c2;

struct AS5600_I2CConfig_s AS5600_I2C_Config = {
  .chip_address   = 0x36, // AS5600的I2C地址
  .bit_resolution = 12,   // 分辨率
  .angle_register = 0x0C, // 角度寄存器
  .data_start_bit = 11    // 数据起始位
};

void AS5600_Init(void)
{
		
}

int AS5600_I2C_Read(void)
{
		uint8_t buffer[2];
		HAL_StatusTypeDef status;
		status = HAL_I2C_Mem_Read(&hi2c2,AS5600_I2C_Config.chip_address<<1, AS5600_I2C_Config.angle_register, I2C_MEMADD_SIZE_8BIT, buffer, 2, 50);
		if (status != HAL_OK)
		{
				return -1;
		}
    int value = (buffer[0] << 8) | buffer[1];
    return value;
}

int getRawAngle(void)
{
		return AS5600_I2C_Read();
}

float getAngle_Without_track(void)
{
		return AS5600_I2C_Read()* 2.0f * PI / 4096.0f;
}

float getAngle(void)
{
    float val = getAngle_Without_track();
    float d_angle = val - angle_prev;
    //计算旋转的总圈数
    //通过判断角度变化是否大于80%的一圈(0.8f*6.28318530718f)来判断是否发生了溢出，如果发生了，则将full_rotations增加1（如果d_angle小于0）或减少1（如果d_angle大于0）。
    if(fabsf(d_angle) > (0.8f*6.28318530718f) ) full_rotations += ( d_angle > 0 ) ? -1 : 1; 
    angle_prev = val;
    return (float)full_rotations * 6.28318530718f + angle_prev;
    
}

float getVelocity(void)
{
		float angle = getAngle();
		uint64_t time = get_current_time_us();
	
		float velocity = (angle - last_angle)/((time - last_time_us) / 1000000.0f);
	
		last_time_us = time;
		last_angle = angle;
	
		return velocity;
}
