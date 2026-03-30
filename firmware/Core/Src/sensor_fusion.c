#include "sensor_fusion.h"
#include "main.h"
#include <math.h>

#define PI 3.14159265358979323846f

// Mahony filter parameters
#define twoKpDef (2.0f * 0.5f) // 2 * proportional gain
#define twoKiDef (2.0f * 0.0f) // 2 * integral gain

static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f; // quaternion of sensor frame relative to auxiliary frame
static float twoKp = twoKpDef;                          // 2 * proportional gain (Kp)
static float twoKi = twoKiDef;                          // 2 * integral gain (Ki)
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f; // integral error terms scaled by Ki

static attitude_t internal_attitude;
static altitude_fusion_t internal_altitude;

static float gyro_offset_x = 0.0f, gyro_offset_y = 0.0f, gyro_offset_z = 0.0f;

// MPU6050 scales (default ±2g, ±250 deg/s)
#define ACCEL_SCALE 16384.0f
#define GYRO_SCALE 131.0f

void sensor_fusion_init(float sample_rate) {
    // Initialization code if needed
    internal_attitude.roll = 0.0f;
    internal_attitude.pitch = 0.0f;
    internal_attitude.yaw = 0.0f;
    
    internal_altitude.altitude = 0.0f;
    internal_altitude.vertical_velocity = 0.0f;
    
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    integralFBx = 0.0f; integralFBy = 0.0f; integralFBz = 0.0f;
}

void sensor_fusion_calibrate_gyro(mpu6050_t *mpu, uint16_t samples) {
    long gx_sum = 0, gy_sum = 0, gz_sum = 0;
    mpu6050_data_t data;

    for (int i = 0; i < samples; i++) {
        while (!mpu->data_ready) {
            HAL_Delay(1);
        }
        if (mpu6050_read_data(mpu, &data)) {
            gx_sum += data.gyro_x;
            gy_sum += data.gyro_y;
            gz_sum += data.gyro_z;
            mpu->data_ready = false;
        }
    }
    gyro_offset_x = (float)gx_sum / samples;
    gyro_offset_y = (float)gy_sum / samples;
    gyro_offset_z = (float)gz_sum / samples;
}

// Fast inverse square root
float invSqrt(float x) {
    return 1.0f / sqrtf(x);
}

void sensor_fusion_update_attitude(mpu6050_data_t *imu, qmc5883l_data_t *mag, float dt) {
    float ax = (float)imu->accel_x / ACCEL_SCALE;
    float ay = (float)imu->accel_y / ACCEL_SCALE;
    float az = (float)imu->accel_z / ACCEL_SCALE;
    
    float gx = (((float)imu->gyro_x - gyro_offset_x) / GYRO_SCALE) * (PI / 180.0f);
    float gy = (((float)imu->gyro_y - gyro_offset_y) / GYRO_SCALE) * (PI / 180.0f);
    float gz = (((float)imu->gyro_z - gyro_offset_z) / GYRO_SCALE) * (PI / 180.0f);
    
    float mx = (float)mag->mag_x;
    float my = (float)mag->mag_y;
    float mz = (float)mag->mag_z;

    float recipNorm;
    float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;
    float hx, hy, bx, bz;
    float halfvx, halfvy, halfvz, halfwx, halfwy, halfwz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    // Use IMU algorithm if magnetometer measurement invalid (avoids NaN in magnetometer normalisation)
    if((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
        // Mahony IMU
        if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            // Normalise accelerometer
            recipNorm = invSqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm;
            ay *= recipNorm;
            az *= recipNorm;

            // Estimated direction of gravity
            halfvx = q1 * q3 - q0 * q2;
            halfvy = q0 * q1 + q2 * q3;
            halfvz = q0 * q0 - 0.5f + q3 * q3;

            // Error is sum of cross product between estimated direction and measured direction of field vectors
            halfex = (ay * halfvz - az * halfvy);
            halfey = (az * halfvx - ax * halfvz);
            halfez = (ax * halfvy - ay * halfvx);

            // Compute and apply integral feedback if enabled
            if(twoKi > 0.0f) {
                integralFBx += twoKi * halfex * dt;
                integralFBy += twoKi * halfey * dt;
                integralFBz += twoKi * halfez * dt;
                gx += integralFBx;
                gy += integralFBy;
                gz += integralFBz;
            } else {
                integralFBx = 0.0f;
                integralFBy = 0.0f;
                integralFBz = 0.0f;
            }

            // Apply proportional feedback
            gx += twoKp * halfex;
            gy += twoKp * halfey;
            gz += twoKp * halfez;
        }
    } else {
        // Normalise accelerometer
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // Normalise magnetometer
        recipNorm = invSqrt(mx * mx + my * my + mz * mz);
        mx *= recipNorm;
        my *= recipNorm;
        mz *= recipNorm;

        // Auxiliary variables to avoid repeated arithmetic
        q0q0 = q0 * q0;
        q0q1 = q0 * q1;
        q0q2 = q0 * q2;
        q0q3 = q0 * q3;
        q1q1 = q1 * q1;
        q1q2 = q1 * q2;
        q1q3 = q1 * q3;
        q2q2 = q2 * q2;
        q2q3 = q2 * q3;
        q3q3 = q3 * q3;

        // Reference direction of Earth's magnetic field
        hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
        hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
        bx = sqrt(hx * hx + hy * hy);
        bz = 2.0f * (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));

        // Estimated direction of gravity and magnetic field
        halfvx = q1q3 - q0q2;
        halfvy = q0q1 + q2q3;
        halfvz = q0q0 - 0.5f + q3q3;
        halfwx = bx * (0.5f - q2q2 - q3q3) + bz * (q1q3 - q0q2);
        halfwy = bx * (q1q2 - q0q3) + bz * (q0q1 + q2q3);
        halfwz = bx * (q0q2 + q1q3) + bz * (0.5f - q1q1 - q2q2);

        // Error is sum of cross product between estimated direction and measured direction of field vectors
        halfex = (ay * halfvz - az * halfvy) + (my * halfwz - mz * halfwy);
        halfey = (az * halfvx - ax * halfvz) + (mz * halfwx - mx * halfwz);
        halfez = (ax * halfvy - ay * halfvx) + (mx * halfwy - my * halfwx);

        // Compute and apply integral feedback if enabled
        if(twoKi > 0.0f) {
            integralFBx += twoKi * halfex * dt;
            integralFBy += twoKi * halfey * dt;
            integralFBz += twoKi * halfez * dt;
            gx += integralFBx;
            gy += integralFBy;
            gz += integralFBz;
        } else {
            integralFBx = 0.0f;
            integralFBy = 0.0f;
            integralFBz = 0.0f;
        }

        // Apply proportional feedback
        gx += twoKp * halfex;
        gy += twoKp * halfey;
        gz += twoKp * halfez;
    }

    // Integrate rate of change of quaternion
    gx *= (0.5f * dt);
    gy *= (0.5f * dt);
    gz *= (0.5f * dt);
    qa = q0;
    qb = q1;
    qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    // Normalise quaternion
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;

    // Convert to Euler angles
    internal_attitude.roll = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2) * (180.0f / PI);
    internal_attitude.pitch = asinf(-2.0f * (q1*q3 - q0*q2)) * (180.0f / PI);
    internal_attitude.yaw = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3) * (180.0f / PI);
}

void sensor_fusion_get_attitude(attitude_t *attitude) {
    *attitude = internal_attitude;
}

// Simple complementary filter for altitude
void sensor_fusion_update_altitude(float baro_alt, float tof_dist, float acc_z, float dt) {
    // Basic implementation: trust TOF at low altitudes, Baro at high altitudes
    // and use accelerometer for vertical velocity
    
    float alpha = 0.98f; // Trust integrated velocity
    float beta = 0.01f;  // Trust TOF/Baro

    // Calculate vertical acceleration (removing gravity)
    // Needs proper orientation rotation, but for simplicity we assume upright
    float vertical_acc = (acc_z / ACCEL_SCALE - 1.0f) * 9.81f;

    // TOF is much more accurate but limited in range
    float measured_alt;
    if (tof_dist > 0 && tof_dist < 2000.0f) { // TOF valid up to 2m
        measured_alt = tof_dist / 1000.0f; // mm to m
    } else {
        measured_alt = baro_alt;
    }

    // Integrate vertical velocity
    internal_altitude.vertical_velocity += vertical_acc * dt;
    
    // Fuse altitude
    internal_altitude.altitude = alpha * (internal_altitude.altitude + internal_altitude.vertical_velocity * dt) + (1.0f - alpha) * measured_alt;
    
    // Correct velocity (optional but good for stability)
    internal_altitude.vertical_velocity += beta * (measured_alt - internal_altitude.altitude);
}

void sensor_fusion_get_altitude(altitude_fusion_t *alt) {
    *alt = internal_altitude;
}
