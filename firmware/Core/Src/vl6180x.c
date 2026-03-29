#include "vl6180x.h"

// VL6180X Register Map
#define VL6180X_ID_MODEL_ID             0x000
#define VL6180X_SYSTEM_FRESH_OUT_OF_RESET 0x016
#define VL6180X_SYSRANGE_START          0x018
#define VL6180X_SYSRANGE_RESULT_RANGE_VAL 0x062
#define VL6180X_SYSRANGE_RESULT_STATUS  0x04D
#define VL6180X_I2C_SLAVE_DEVICE_ADDRESS 0x212

static bool write8(vl6180x_t *dev, uint16_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(dev->i2c, dev->addr << 1, reg, I2C_MEMADD_SIZE_16BIT, &val, 1, 100) == HAL_OK;
}

static uint8_t read8(vl6180x_t *dev, uint16_t reg) {
    uint8_t val = 0xFF;
    HAL_I2C_Mem_Read(dev->i2c, dev->addr << 1, reg, I2C_MEMADD_SIZE_16BIT, &val, 1, 100);
    return val;
}

bool vl6180x_init(vl6180x_t *dev) {
    if (read8(dev, VL6180X_ID_MODEL_ID) != 0xB4) {
        return false;
    }

    // Recommended initialization sequence from datasheet (mandatory)
    write8(dev, 0x0207, 0x01);
    write8(dev, 0x0208, 0x01);
    write8(dev, 0x0096, 0x00);
    write8(dev, 0x0097, 0xfd);
    write8(dev, 0x00e3, 0x00);
    write8(dev, 0x00e4, 0x04);
    write8(dev, 0x00e5, 0x02);
    write8(dev, 0x00e6, 0x01);
    write8(dev, 0x00e7, 0x03);
    write8(dev, 0x00f5, 0x02);
    write8(dev, 0x00d9, 0x05);
    write8(dev, 0x00db, 0xce);
    write8(dev, 0x00dc, 0x03);
    write8(dev, 0x00dd, 0xf8);
    write8(dev, 0x009f, 0x00);
    write8(dev, 0x00a3, 0x3c);
    write8(dev, 0x00b7, 0x00);
    write8(dev, 0x00bb, 0x3c);
    write8(dev, 0x00b2, 0x09);
    write8(dev, 0x00ca, 0x09);
    write8(dev, 0x0198, 0x01);
    write8(dev, 0x01b0, 0x17);
    write8(dev, 0x01ad, 0x00);
    write8(dev, 0x01ff, 0x05);
    write8(dev, 0x0100, 0x05);
    write8(dev, 0x0199, 0x05);
    write8(dev, 0x01a6, 0x1b);
    write8(dev, 0x01ac, 0x3e);
    write8(dev, 0x01a7, 0x1f);
    write8(dev, 0x0030, 0x00);

    return true;
}

uint8_t vl6180x_read_range(vl6180x_t *dev) {
    // Start ranging
    write8(dev, VL6180X_SYSRANGE_START, 0x01);
    
    // Wait for data ready (minimal polling for lightweight driver)
    uint32_t timeout = 100;
    while (!(read8(dev, VL6180X_SYSRANGE_RESULT_STATUS) & 0x04)) {
        HAL_Delay(1);
        if (--timeout == 0) return 0xFF;
    }

    uint8_t range = read8(dev, VL6180X_SYSRANGE_RESULT_RANGE_VAL);
    
    // Clear interrupt
    write8(dev, 0x015, 0x07);
    
    return range;
}

bool vl6180x_set_address(vl6180x_t *dev, uint8_t new_addr) {
    if (write8(dev, VL6180X_I2C_SLAVE_DEVICE_ADDRESS, new_addr & 0x7F)) {
        dev->addr = new_addr;
        return true;
    }
    return false;
}
