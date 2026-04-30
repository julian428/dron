#include "esc.h"

static TIM_HandleTypeDef *esc_htim;

void esc_init(TIM_HandleTypeDef *htim) {
    esc_htim = htim;
    HAL_TIM_PWM_Start(esc_htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(esc_htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(esc_htim, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(esc_htim, TIM_CHANNEL_4);
    esc_stop_all();
}

void esc_set_motor(uint8_t motor, uint16_t value) {
    if (value < 1000) value = 1000;
    if (value > 2000) value = 2000;

    switch (motor) {
        case 1: __HAL_TIM_SET_COMPARE(esc_htim, TIM_CHANNEL_1, value); break;
        case 2: __HAL_TIM_SET_COMPARE(esc_htim, TIM_CHANNEL_2, value); break;
        case 3: __HAL_TIM_SET_COMPARE(esc_htim, TIM_CHANNEL_3, value); break;
        case 4: __HAL_TIM_SET_COMPARE(esc_htim, TIM_CHANNEL_4, value); break;
    }
}

void esc_stop_all(void) {
    for (int i = 1; i <= 4; i++) {
        esc_set_motor(i, 1000);
    }
}

float esc_read_current(ADC_HandleTypeDef *hadc) {
    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK) {
        uint32_t raw = HAL_ADC_GetValue(hadc);
        
        // Convert to voltage (ADC 12-bit, Vref=3.3V)
        float voltage = (float)raw * 3.3f / 4095.0f;
        
        // Typical sensor offset is around 0.1V - 0.5V. 
        // If you see 83A at rest, it means voltage is ~2.7V.
        // Let's assume a standard scale of 100mV/A and calibrate 
        // current = (voltage - offset) * scale
        
        float current = (voltage - 0.1f) * 20.0f; // Adjusted for small motors 1404
        
        if (current < 0) current = 0;
        return current;
    }
    return 0.0f;
}
