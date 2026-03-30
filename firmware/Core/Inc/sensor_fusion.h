#ifndef __SENSOR_FUSION_H__
#define __SENSOR_FUSION_H__

#include <stdint.h>
#include "mpu6050.h"
#include "qmc5883l.h"

typedef struct {
    float roll;
    float pitch;
    float yaw;
} attitude_t;

typedef struct {
    float altitude;
    float vertical_velocity;
} altitude_fusion_t;

void sensor_fusion_init(float sample_rate);
void sensor_fusion_calibrate_gyro(mpu6050_t *mpu, uint16_t samples);
void sensor_fusion_update_attitude(mpu6050_data_t *imu, qmc5883l_data_t *mag, float dt);
void sensor_fusion_get_attitude(attitude_t *attitude);

void sensor_fusion_update_altitude(float baro_alt, float tof_dist, float acc_z, float dt);
void sensor_fusion_get_altitude(altitude_fusion_t *alt);

#endif // __SENSOR_FUSION_H__
