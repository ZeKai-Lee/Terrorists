#include "adc_joy.h"
#include "main.h"
#include "adc.h"
//测一次电压
uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR3 = ch;                        /* 切换通道（寄存器，最快） */
    HAL_ADC_Start(&hadc1);                  /* 上电+校准+启动（HAL 管） */
    HAL_ADC_PollForConversion(&hadc1, 10);  /* 等转换完成（带 10ms 超时） */
    return (uint16_t)HAL_ADC_GetValue(&hadc1);
}
//连续测十六次电压取平均值
uint16_t adc_read_avg(uint8_t ch)
{
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++)
    {
        sum += adc_read(ch);
    }
    return (uint16_t)(sum / 16);
}
//压缩成0~255
uint8_t joy_to_byte(uint16_t raw)
{
    return (uint8_t)(raw >> 4);
}