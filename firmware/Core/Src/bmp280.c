#include "bmp280.h"

int32_t t_fine;

uint8_t BMP280_SetBaseline(I2C_HandleTypeDef *hi2c, BMP280_t *data, int samples){
	if(!hi2c || !data || samples < 1) return 1;

	for(int i = 0; i < 10; i++){
    BMP280_Read(hi2c, data);
    HAL_Delay(20);
  }

	double sum = 0;
	int valid_samples = 0;
	for(int i = 0; i < samples; i++){
		HAL_Delay(20);
		if(BMP280_Read(hi2c, data) != 0) continue;
		sum += (double)data->pressure;
		valid_samples++;
	}
	if(valid_samples < 1) return 2;
	data->base_pressure = (float)(sum / (double)valid_samples);
	
	return 0;
}

uint8_t BMP280_Init(I2C_HandleTypeDef *hi2c, BMP280_t *data){
	if(!hi2c || !data) return 1;
	uint8_t calib[24];

	if(HAL_I2C_Mem_Read(hi2c, BMP280_ADDR, 0x88, 1, calib, 24, 100) != HAL_OK) return 2;

	// Odczyt 24 bajtów parametrów kalibracyjnych (rejestry 0x88 do 0xA1)
	data->dig_T1 = (calib[1] << 8) | calib[0];
	data->dig_T2 = (calib[3] << 8) | calib[2];
	data->dig_T3 = (calib[5] << 8) | calib[4];

	data->dig_P1 = (calib[7] << 8) | calib[6];
	data->dig_P2 = (calib[9] << 8) | calib[8];
	data->dig_P3 = (calib[11] << 8) | calib[10];
	data->dig_P4 = (calib[13] << 8) | calib[12];
	data->dig_P5 = (calib[15] << 8) | calib[14];
	data->dig_P6 = (calib[17] << 8) | calib[16];
	data->dig_P7 = (calib[19] << 8) | calib[18];
	data->dig_P8 = (calib[21] << 8) | calib[20];
	data->dig_P9 = (calib[23] << 8) | calib[22];

	uint8_t ctrl_meas = 0x57;
	HAL_I2C_Mem_Write(hi2c, BMP280_ADDR, 0xF4, 1, &ctrl_meas, 1, 100);

	uint8_t config = 0x10;
	HAL_I2C_Mem_Write(hi2c, BMP280_ADDR, 0xF5, 1, &config, 1, 100);

	return 0;
}

uint8_t BMP280_Read(I2C_HandleTypeDef *hi2c, BMP280_t *data){
	if(!hi2c || !data) return 1;
	uint8_t raw_data[6];
	
	if(HAL_I2C_Mem_Read(hi2c, BMP280_ADDR, 0xF7, 1, raw_data, 6, 100) != HAL_OK) return 2;

	int32_t adc_P = (raw_data[0] << 12) | (raw_data[1] << 4) | (raw_data[2] >> 4);
	int32_t adc_T = (raw_data[3] << 12) | (raw_data[4] << 4) | (raw_data[5] >> 4);

	// kompensacja temperatury
	int32_t var1_t, var2_t;
	var1_t = ((((adc_T >> 3) - ((int32_t)data->dig_T1 << 1))) * ((int32_t)data->dig_T2)) >> 11;
	var2_t = (((((adc_T >> 4) - ((int32_t)data->dig_T1)) * ((adc_T >> 4) - ((int32_t)data->dig_T1))) >> 12) * ((int32_t)data->dig_T3)) >> 14;

	t_fine = var1_t + var2_t;
	data->temp = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

	// kompensacja ciśnienia
	int64_t var1_p, var2_p, p;
	var1_p = ((int64_t)t_fine) - 128000;
	var2_p = var1_p * var1_p * (int64_t)data->dig_P6;
	var2_p = var2_p + ((var1_p * (int64_t)data->dig_P5) << 17);
	var2_p = var2_p + (((int64_t)data->dig_P4) << 35);
	var1_p = ((var1_p * var1_p * (int64_t)data->dig_P3) >> 8) + ((var1_p * (int64_t)data->dig_P2) << 12);
  var1_p = (((((int64_t)1) << 47) + var1_p)) * ((int64_t)data->dig_P1) >> 33;

	if (var1_p == 0) return 3; // Uniknięcie dzielenia przez zero
	
	p = 1048576 - adc_P;
	p = (((p << 31) - var2_p) * 3125) / var1_p;
	var1_p = (((int64_t)data->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
	var2_p = (((int64_t)data->dig_P8) * p) >> 19;
	p = ((p + var1_p + var2_p) >> 8) + (((int64_t)data->dig_P7) << 4);

	data->pressure = (float)p / 256.0f; // wynik w Pa
	
	// Obliczanie wysokości dla przyjętego ciśnienia na poziomie 1013.25 hPa
	data->alt = 44330.0f * (1.0f - powf((data->pressure) / data->base_pressure, 0.1903f));

	return 0;
}
