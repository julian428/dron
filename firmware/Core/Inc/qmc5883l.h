#ifndef __QMC5883L_H__
#define __QMC5883L_H__

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define QMC5883L_I2C_ADDR 0x2C

typedef struct {
    int16_t mag_x;
    int16_t mag_y;
    int16_t mag_z;
} qmc5883l_data_t;

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint16_t addr;
} qmc5883l_t;

bool qmc5883l_init(qmc5883l_t *dev);
bool qmc5883l_read_data(qmc5883l_t *dev, qmc5883l_data_t *data);

#endif // __QMC5883L_H__
