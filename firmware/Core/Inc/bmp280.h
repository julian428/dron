#ifndef _BMP280_H_
#define _BMP280_H_

#include "stm32f4xx_hal.h"
#include <math.h>

// adres I2C
#define BMP280_ADDR (0x76 << 1)

typedef struct {
	uint16_t dig_T1, dig_T2, dig_T3;
	uint16_t dig_P1, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

	float temp, pressure, alt;
	float base_pressure;
} BMP280_t;

uint8_t BMP280_SetBaseline(I2C_HandleTypeDef *hi2c, BMP280_t *data, int samples);
uint8_t BMP280_Init(I2C_HandleTypeDef *hi2c, BMP280_t *data);
uint8_t BMP280_Read(I2C_HandleTypeDef *hi2c, BMP280_t *data);

#endif // !_BMP280_H_
