#ifndef __ESC_H__
#define __ESC_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>

/**
 * ESC Driver for 4-in-1 ESC using TIM2
 * Motors:
 * M1: TIM2_CH1 (PA0)
 * M2: TIM2_CH2 (PA1)
 * M3: TIM2_CH3 (PB10)
 * M4: TIM2_CH4 (PA3)
 */

void esc_init(TIM_HandleTypeDef *htim);
void esc_set_motor(uint8_t motor, uint16_t value); // value 1000-2000
void esc_stop_all(void);

float esc_read_current(ADC_HandleTypeDef *hadc);

#endif // __ESC_H__
