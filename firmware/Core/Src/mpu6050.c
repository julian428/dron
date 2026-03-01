#include "mpu6050.h"

uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, MPU6050_t *data, uint16_t samples){
	if(!hi2c || !data || samples < 1) return 1;
	
	int32_t temp_gx = 0, temp_gy = 0, temp_gz = 0;
	int32_t temp_ax = 0, temp_ay = 0, temp_az = 0;
	uint8_t buffer[14];

	for(uint16_t i = 0; i < samples; i++){
		HAL_I2C_Mem_Read(hi2c, (0x68 << 1), 0x3B, 1, buffer, 14, 100);
		temp_ax += (int16_t)(buffer[0] << 8 | buffer[1]);
		temp_ay += (int16_t)(buffer[2] << 8 | buffer[3]);
		temp_az += (int16_t)(buffer[4] << 8 | buffer[5]);
		temp_gx += (int16_t)(buffer[8] << 8 | buffer[9]);
		temp_gy += (int16_t)(buffer[10] << 8 | buffer[11]);
		temp_gz += (int16_t)(buffer[12] << 8 | buffer[13]);
		HAL_Delay(2);
	}

	data->ax_offset = temp_ax / samples;
	data->ay_offset = temp_ay / samples;
	data->az_offset = (temp_az / samples) - 16384; // zakładamy 1g na osi z.
	data->gx_offset = temp_gx / samples;
	data->gy_offset = temp_gy / samples;
	data->gz_offset = temp_gz / samples;

	return 0;
}

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c){
	if(!hi2c) return 1;

	if (HAL_I2C_IsDeviceReady(hi2c, (0x68 << 1), 3, 10) != HAL_OK) return 2;

	uint8_t mpu_wake = 0x00;
	HAL_I2C_Mem_Write(hi2c, (0x68 << 1), 0x6B, 1, &mpu_wake, 1, 100);

	return 0;
}

uint8_t MPU6050_Update(I2C_HandleTypeDef *hi2c, MPU6050_t *data){
	if(!hi2c || !data) return 1;
	
	uint8_t imu_data[14];
  HAL_I2C_Mem_Read(hi2c, (0x68 << 1), 0x3B, 1, imu_data, 14, 100);

  data->ax_raw = (imu_data[0] << 8) | imu_data[1];
  data->ay_raw = (imu_data[2] << 8) | imu_data[3];
	data->az_raw = (imu_data[4] << 8) | imu_data[5];

	// Konwersja na stopnie na sekundę (dla skali +/- 250 deg/s dzielimy przez 131.0)
	data->gx_raw = (int16_t)(imu_data[8] << 8 | imu_data[9]);
	data->gy_raw = (int16_t)(imu_data[10] << 8 | imu_data[11]);
	data->gz_raw = (int16_t)(imu_data[12] << 8 | imu_data[13]);

	const float a_sense = 16384.0f;
	data->ax = (data->ax_raw - data->ax_offset) / a_sense;
	data->ay = (data->ay_raw - data->ay_offset) / a_sense;
	data->az = (data->az_raw - data->az_offset) / a_sense;

	const float g_sense = 131.0f;
	data->gx = (data->gx_raw - data->gx_offset) / g_sense;
	data->gy = (data->gy_raw - data->gy_offset) / g_sense;
	data->gz = (data->gz_raw - data->gz_offset) / g_sense;

	return 0;
}
