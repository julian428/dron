#include "mpu6050.h"
#include "main.h"

#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_INT_ENABLE   0x38
#define MPU6050_INT_STATUS   0x3A

bool mpu6050_init(mpu6050_t *dev) {
    uint8_t data = 0x00;
    // Wake up
    if (HAL_I2C_Mem_Write(dev->i2c, (dev->addr << 1), MPU6050_PWR_MGMT_1, 1, &data, 1, 100) != HAL_OK) {
        return false;
    }
    
    // Enable Data Ready Interrupt
    data = 0x01;
    if (HAL_I2C_Mem_Write(dev->i2c, (dev->addr << 1), MPU6050_INT_ENABLE, 1, &data, 1, 100) != HAL_OK) {
        return false;
    }

    dev->data_ready = false;
    return true;
}

bool mpu6050_read_data(mpu6050_t *dev, mpu6050_data_t *data) {
    uint8_t mpu_buf[14];
    if (HAL_I2C_Mem_Read(dev->i2c, (dev->addr << 1), MPU6050_ACCEL_XOUT_H, 1, mpu_buf, 14, 100) != HAL_OK) {
        return false;
    }

    data->accel_x = (int16_t)((mpu_buf[0] << 8) | mpu_buf[1]);
    data->accel_y = (int16_t)((mpu_buf[2] << 8) | mpu_buf[3]);
    data->accel_z = (int16_t)((mpu_buf[4] << 8) | mpu_buf[5]);
    
    int16_t raw_temp = (int16_t)((mpu_buf[6] << 8) | mpu_buf[7]);
    data->temperature = (float)raw_temp / 340.0 + 36.53;

    data->gyro_x = (int16_t)((mpu_buf[8] << 8) | mpu_buf[9]);
    data->gyro_y = (int16_t)((mpu_buf[10] << 8) | mpu_buf[11]);
    data->gyro_z = (int16_t)((mpu_buf[12] << 8) | mpu_buf[13]);

    dev->data_ready = false; // Reset flag after reading
    return true;
}

// External variables from main.c
extern mpu6050_t mpu6050;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == IMU_INT_Pin) {
        mpu6050.data_ready = true;
    }
}
