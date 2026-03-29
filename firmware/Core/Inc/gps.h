#ifndef __GPS_H__
#define __GPS_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float latitude;
    float longitude;
    float altitude;
    float speed;
    float course;
    int satellites;
    int fix_quality;
    bool is_valid;
    
    // Time and date
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t day;
    uint8_t month;
    uint16_t year;
} gps_t;

void gps_init(UART_HandleTypeDef *huart);
void gps_decode(uint8_t data);
gps_t* gps_get_data(void);

#endif // __GPS_H__
