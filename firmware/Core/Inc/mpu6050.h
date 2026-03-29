#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define MPU6050_I2C_ADDR 0x68

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    float temperature;
} mpu6050_data_t;

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint16_t addr;
    volatile bool data_ready;
} mpu6050_t;

bool mpu6050_init(mpu6050_t *dev);
bool mpu6050_read_data(mpu6050_t *dev, mpu6050_data_t *data);

#endif // __MPU6050_H__
