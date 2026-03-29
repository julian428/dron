#ifndef __VL6180X_H__
#define __VL6180X_H__

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define VL6180X_DEFAULT_ADDR 0x29

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint16_t addr;
} vl6180x_t;

bool vl6180x_init(vl6180x_t *dev);
uint8_t vl6180x_read_range(vl6180x_t *dev);
bool vl6180x_set_address(vl6180x_t *dev, uint8_t new_addr);

#endif // __VL6180X_H__
