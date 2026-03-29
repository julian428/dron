#include "platform.h"
#include <string.h>

/**
 * These functions link the ST ULD to your STM32 HAL.
 */

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_value) {
    return VL53L5CX_RdMulti(p_platform, RegisterAddress, p_value, 1);
}

uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t value) {
    return VL53L5CX_WrMulti(p_platform, RegisterAddress, &value, 1);
}

uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size) {
    if (HAL_I2C_Mem_Read(p_platform->handle, p_platform->address, RegisterAddress, I2C_MEMADD_SIZE_16BIT, p_values, size, 1000) != HAL_OK) {
        return 1;
    }
    return 0;
}

uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size) {
    if (HAL_I2C_Mem_Write(p_platform->handle, p_platform->address, RegisterAddress, I2C_MEMADD_SIZE_16BIT, p_values, size, 1000) != HAL_OK) {
        return 1;
    }
    return 0;
}

uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *p_platform, uint32_t TimeMs) {
    HAL_Delay(TimeMs);
    return 0;
}

void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size) {
    uint32_t i, tmp;
    uint32_t *ptr = (uint32_t *)buffer;
    for (i = 0; i < size / 4; i++) {
        tmp = (ptr[i] << 24) | ((ptr[i] & 0xFF00) << 8) | ((ptr[i] & 0xFF0000) >> 8) | (ptr[i] >> 24);
        ptr[i] = tmp;
    }
}

uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform *p_platform) {
    // Hardware reset not implemented via platform layer here, handled in main.c via XSHUT
    return 0;
}
