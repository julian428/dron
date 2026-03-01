#ifndef _MPU6050_H_
#define _MPU6050_H_

#include "stm32f4xx_hal.h"
#include <math.h>

typedef struct {
	int16_t ax_raw, ay_raw, az_raw;
	int16_t gx_raw, gy_raw, gz_raw;

	int32_t ax_offset, ay_offset, az_offset;
	int32_t gx_offset, gy_offset, gz_offset;

	float pitch, roll, yaw;
	float ax, ay, az, gx, gy, gz;
	uint32_t last_tick;
} MPU6050_t;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, MPU6050_t *data, uint16_t samples);
uint8_t MPU6050_Update(I2C_HandleTypeDef *hi2c, MPU6050_t *data);

#endif // !_MPU6050_H_
