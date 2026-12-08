#ifndef ADC_JOY_H
#define ADC_JOY_H

#include <stdint.h>

uint16_t adc_read(uint8_t ch);
uint16_t adc_read_avg(uint8_t ch);
uint8_t  joy_to_byte(uint16_t raw);

#endif