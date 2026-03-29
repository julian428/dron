#include "qmc5883l.h"

#define QMC5883L_DATA_X_LSB 0x00
#define QMC5883L_CONTROL_1  0x09
#define QMC5883L_SET_RESET  0x0B

bool qmc5883l_init(qmc5883l_t *dev) {
    // 0x1D: Continuous mode, 200Hz Data Rate, 8G range, Over Sampling Ratio 512
    uint8_t qmc_config = 0x1D;
    if (HAL_I2C_Mem_Write(dev->i2c, (dev->addr << 1), QMC5883L_CONTROL_1, 1, &qmc_config, 1, 100) != HAL_OK) {
        return false;
    }

    uint8_t qmc_period = 0x01;
    if (HAL_I2C_Mem_Write(dev->i2c, (dev->addr << 1), QMC5883L_SET_RESET, 1, &qmc_period, 1, 100) != HAL_OK) {
        return false;
    }
    return true;
}

bool qmc5883l_read_data(qmc5883l_t *dev, qmc5883l_data_t *data) {
    uint8_t mag_buf[6];
    if (HAL_I2C_Mem_Read(dev->i2c, (dev->addr << 1), QMC5883L_DATA_X_LSB, 1, mag_buf, 6, 100) != HAL_OK) {
        return false;
    }

    // QMC sends LSB first
    data->mag_x = (int16_t)((mag_buf[1] << 8) | mag_buf[0]);
    data->mag_y = (int16_t)((mag_buf[3] << 8) | mag_buf[2]);
    data->mag_z = (int16_t)((mag_buf[5] << 8) | mag_buf[4]);

    return true;
}
