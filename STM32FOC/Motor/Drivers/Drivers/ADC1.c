#include "stm32f1xx_hal.h"
#include "adc.h"
#include "usart.h"
#include <stdio.h>

// 已知参数
#define VREF           3.3f     // ADC 参考电压 (V)
#define ADC_MAX        4095.0f  // 12位最大值
#define INA240_GAIN    20.0f    // INA240A1
#define R_SHUNT        0.1f    // 分流电阻 (Ω)

#define VREF_MID        (VREF/2.0)   /* INA REF = VCC/2 */

static uint16_t adc_raw[4];
static volatile uint8_t adc_done = 0;
extern char print_buf[64];

void ADC1_Init(void)
{
		HAL_ADCEx_Calibration_Start(&hadc1);
		HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_raw, 4);
}


float adc_to_current(uint16_t adc_value) 
{
    float v_out = (float)adc_value / ADC_MAX * VREF;
    float v_shunt = (v_out - VREF_MID) / INA240_GAIN;  // REF=GND
    return v_shunt / R_SHUNT;
}

uint8_t ADC_GetValue(float *current_array) 
{
    if (!adc_done) {
        return 0;          // 还没有新数据
    }
    // 拷贝最新的电流值
    for (int i = 0; i < 4; i++) {
        current_array[i] = -adc_to_current(adc_raw[i]);
    }
    adc_done = 0;          // 清除标志，准备下一次

    // 重新启动下一次 DMA 转换（连续模式）
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_raw, 4);
		
		current_array[2] = 0;
//		uint8_t header_cur = 0x02;
//		HAL_UART_Transmit(&huart1, &header_cur, 1, 0xFFFF);
//		sprintf(print_buf, "A=%.2f B=%.2f C=%.2f D=%.2f\r\n", current_array[0], current_array[1], current_array[2], current_array[3]);
//		HAL_UART_Transmit(&huart1, (uint8_t*)print_buf, strlen(print_buf), 100);
		
    return 1;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {
        adc_done = 1;      // 通知数据已准备好
//				// 在 DMA 回调或主循环中打印
//				char buf[100];
//				sprintf(buf, "ADC: %u, %u, %u, %u\r\n", adc_raw[0], adc_raw[1], adc_raw[2], adc_raw[3]);
//				HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
    }
}

