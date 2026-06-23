#include "stm32f1xx_hal.h"
#include "tim.h"    // 定时器头文件
//#include "main.h"

extern volatile uint32_t timer_overflow_cnt;

void start_timer_for_measurement(void)
{
    HAL_TIM_Base_Start_IT(&htim3);   // 启动定时器
    // 如果需要溢出中断，取消下面注释
    // __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
}


// 读取当前 64 位时间戳（微秒），解决溢出问题
uint64_t get_current_time_us(void)
{
    uint64_t time_us;
    uint32_t cnt;
    uint32_t ov_temp;

    // 关中断或使用临界段保护（FreeRTOS 下用 taskENTER_CRITICAL）
    __disable_irq();
    ov_temp = timer_overflow_cnt;
    cnt = __HAL_TIM_GET_COUNTER(&htim3);
    __enable_irq();

    time_us = (uint64_t)ov_temp * 65536 + cnt;  // 65536 = 自动重载值+1
    return time_us;
}