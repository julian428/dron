/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (V3.20 - BOOT UNSTUCK)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "bmp280.h"
#include "mpu6050.h"
#include "qmc5883l.h"
#include "gps.h"
#include "vl6180x.h"
#include "vl53l5cx_api.h"
#include "esc.h"
#include "sensor_fusion.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float Kp, Ki, Kd;
    float setpoint;
    float integral;
    float last_error;
    float output;
} PID_TypeDef;

#pragma pack(push, 1)
typedef struct {
    uint16_t header;
    int16_t ax, ay, az, gx, gy, gz, mx, my, mz;
    float temp, press, baro_alt;
    uint16_t range1;
    int16_t range2[64];
    float lat, lon, gps_alt;
    uint8_t fix, sats;
    float current, vbat;
    float roll, pitch, yaw, fuse_alt, vvel;
    uint16_t rc[16];
    uint16_t motors[4];
    uint8_t sd_status;
    uint8_t gpio_ints;
    uint8_t i2c_cnt;
    uint8_t i2c_list[15];
    uint8_t sensor_status;
    uint8_t mpu_qmc_id[2];
    uint8_t checksum;
} TelemetryPacket;
#pragma pack(pop)
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi2_tx;

TIM_HandleTypeDef htim2;
DMA_HandleTypeDef hdma_tim2_ch3_up;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;


/* USER CODE BEGIN PV */
static const int IDLE_SPEED = 1050;
BMP280_HandleTypedef bmp280;
float pressure, temperature, humidity;
mpu6050_t mpu6050;
mpu6050_data_t mpu_data;
qmc5883l_t qmc5883l;
qmc5883l_data_t qmc_data;
vl6180x_t tof1;
VL53L5CX_Configuration tof2_config;
VL53L5CX_ResultsData tof2_results;
attitude_t drone_attitude;
altitude_fusion_t drone_altitude;

uint8_t elrs_rx_buf[64];
uint16_t elrs_channels[16] = {1000, 1500, 1500, 1500, 1000, 1000, 1000, 1000, 1000, 1000};
uint8_t elrs_raw_byte;
extern uint8_t gps_rx_byte;

uint8_t i2c_found_count = 0;
uint8_t i2c_found_list[15];
uint8_t sensor_init_status = 0;
uint8_t mpu_id_val = 0, qmc_id_val = 0;
TelemetryPacket tele_packet;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void send_telemetry(void);
void crsf_parse_packet(uint8_t *buffer);
uint32_t ADC_Read_Chan(uint32_t channel);
void I2C_Scan(void);
void quick_beep(uint8_t count);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
PID_TypeDef pid_roll, pid_pitch, pid_yaw;

// Computed CRSF CRC8 (DVB-S2) - no table needed
uint8_t crsf_crc8(uint8_t *ptr, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= ptr[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) crc = (crc << 1) ^ 0xD5;
            else crc <<= 1;
        }
    }
    return crc;
}

void crsf_send_telemetry(void) {
    static uint8_t frame[24];
    gps_t *gps = gps_get_data();
    
    // Visual Debug: Toggle LED on every telemetry send
    HAL_GPIO_TogglePin(GPIOC, STAT_LED_Pin);

    // 1. BATTERY FRAME (Type 0x08)
    frame[0] = 0xC8; // Sync (FC)
    frame[1] = 0x0A; // Length (Type + 8 bytes payload + CRC)
    frame[2] = 0x08; // Type: Battery
    
    uint16_t v = (uint16_t)(tele_packet.vbat * 10.0f);
    uint16_t a = (uint16_t)(tele_packet.current * 10.0f);
    
    frame[3] = (uint8_t)(v >> 8); frame[4] = (uint8_t)(v & 0xFF);
    frame[5] = (uint8_t)(a >> 8); frame[6] = (uint8_t)(a & 0xFF);
    frame[7] = 0; frame[8] = 0; frame[9] = 0; // Fuel
    frame[10] = 100; // Fuel %
    frame[11] = crsf_crc8(&frame[2], 9);
    HAL_UART_Transmit(&huart6, frame, 12, 10);

    // 2. GPS FRAME (Type 0x02)
    frame[0] = 0xC8;
    frame[1] = 0x11; // Length
    frame[2] = 0x02; // Type: GPS
    int32_t lat = (int32_t)(gps->latitude * 1e7);
    int32_t lon = (int32_t)(gps->longitude * 1e7);
    frame[3] = (uint8_t)(lat >> 24); frame[4] = (uint8_t)(lat >> 16);
    frame[5] = (uint8_t)(lat >> 8);  frame[6] = (uint8_t)(lat & 0xFF);
    frame[7] = (uint8_t)(lon >> 24); frame[8] = (uint8_t)(lon >> 16);
    frame[9] = (uint8_t)(lon >> 8);  frame[10] = (uint8_t)(lon & 0xFF);
    frame[11] = 0; frame[12] = 0; // Spd
    frame[13] = 0; frame[14] = 0; // Hdg
    uint16_t alt = (uint16_t)(gps->altitude + 1000.0f);
    frame[15] = (uint8_t)(alt >> 8); frame[16] = (uint8_t)(alt & 0xFF);
    frame[17] = (uint8_t)gps->satellites;
    frame[18] = crsf_crc8(&frame[2], 16);
    HAL_UART_Transmit(&huart6, frame, 19, 10);
}

float PID_Compute(PID_TypeDef *pid, float setpoint, float measured, float dt) {
    float error = setpoint - measured;
    
    // Proportional
    float p_out = pid->Kp * error;
    
    // Integral (with anti-windup)
    pid->integral += error * dt;
    if (pid->integral > 400) pid->integral = 400;
    if (pid->integral < -400) pid->integral = -400;
    float i_out = pid->Ki * pid->integral;
    
    // Derivative
    float derivative = (error - pid->last_error) / dt;
    float d_out = pid->Kd * derivative;
    pid->last_error = error;
    
    float output = p_out + i_out + d_out;
    
    // Constraint
    if (output > 400) output = 400;
    if (output < -400) output = -400;
    
    return output;
}

void quick_beep(uint8_t count) {
    for(uint8_t i=0; i<count; i++) {
        HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin, GPIO_PIN_SET);
        HAL_Delay(35);
        HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin, GPIO_PIN_RESET);
        HAL_Delay(65);
    }
}

void I2C_Scan(void) {
    i2c_found_count = 0;
    for (uint16_t i = 1; i < 128; i++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(i << 1), 1, 1) == HAL_OK) {
            if (i2c_found_count < 15) i2c_found_list[i2c_found_count++] = (uint8_t)i;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART6) {
        static uint8_t p_idx = 0;
        static uint8_t p_len = 0;
        elrs_rx_buf[p_idx++] = elrs_raw_byte;
        if (p_idx == 1 && elrs_rx_buf[0] != 0xC8) p_idx = 0;
        else if (p_idx == 2) p_len = elrs_rx_buf[1];
        else if (p_idx > 2 && p_idx == p_len + 2) {
            if (elrs_rx_buf[2] == 0x16) crsf_parse_packet(&elrs_rx_buf[3]);
            p_idx = 0;
        }
        HAL_UART_Receive_IT(&huart6, &elrs_raw_byte, 1);
    } else if (huart->Instance == USART1) {
        gps_decode(gps_rx_byte);
        HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1); // Re-enable GPS listen
    }
}

uint32_t ADC_Read_Chan(uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 5);
    uint32_t val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

void crsf_parse_packet(uint8_t *buffer) {
    uint16_t c[10];
    c[0] = ((uint16_t)buffer[0] | (uint16_t)buffer[1] << 8) & 0x07FF;
    c[1] = ((uint16_t)buffer[1] >> 3 | (uint16_t)buffer[2] << 5) & 0x07FF;
    c[2] = ((uint16_t)buffer[2] >> 6 | (uint16_t)buffer[3] << 2 | (uint16_t)buffer[4] << 10) & 0x07FF;
    c[3] = ((uint16_t)buffer[4] >> 1 | (uint16_t)buffer[5] << 7) & 0x07FF;
    c[4] = ((uint16_t)buffer[5] >> 4 | (uint16_t)buffer[6] << 4) & 0x07FF;
    c[5] = ((uint16_t)buffer[6] >> 7 | (uint16_t)buffer[7] << 1 | (uint16_t)buffer[8] << 9) & 0x07FF;
    c[6] = ((uint16_t)buffer[8] >> 2 | (uint16_t)buffer[9] << 6) & 0x07FF;
    c[7] = ((uint16_t)buffer[9] >> 5 | (uint16_t)buffer[10] << 3) & 0x07FF;
    c[8] = ((uint16_t)buffer[11] | (uint16_t)buffer[12] << 8) & 0x07FF;
    c[9] = ((uint16_t)buffer[12] >> 3 | (uint16_t)buffer[13] << 5) & 0x07FF;
    for(int i=0; i<10; i++) elrs_channels[i] = (uint16_t)((float)(c[i] - 172) * 1000.0f / 1639.0f + 1000.0f);
}

void send_telemetry(void) {
    tele_packet.header = 0xAA55;
    tele_packet.ax = mpu_data.accel_x; tele_packet.ay = mpu_data.accel_y; tele_packet.az = mpu_data.accel_z;
    tele_packet.gx = mpu_data.gyro_x; tele_packet.gy = mpu_data.gyro_y; tele_packet.gz = mpu_data.gyro_z;
    tele_packet.mx = qmc_data.mag_x; tele_packet.my = qmc_data.mag_y; tele_packet.mz = qmc_data.mag_z;
    tele_packet.temp = temperature; tele_packet.press = pressure;
    tele_packet.baro_alt = 44330.0f * (1.0f - powf(pressure / 101325.0f, 0.1903f));
    tele_packet.range1 = vl6180x_read_range(&tof1);
    for(int i=0; i<64; i++) tele_packet.range2[i] = tof2_results.distance_mm[i];
    gps_t *gps = gps_get_data();
    tele_packet.lat = gps->latitude; tele_packet.lon = gps->longitude; tele_packet.gps_alt = gps->altitude;
    tele_packet.fix = (uint8_t)gps->fix_quality; tele_packet.sats = (uint8_t)gps->satellites;
    tele_packet.vbat = ((float)ADC_Read_Chan(ADC_CHANNEL_8) / 4095.0f) * 3.3f * 4.3f;
    tele_packet.current = ((float)ADC_Read_Chan(ADC_CHANNEL_9) / 4095.0f) * 3.3f / 0.01f;
    tele_packet.roll = drone_attitude.roll; tele_packet.pitch = drone_attitude.pitch; tele_packet.yaw = drone_attitude.yaw;
    tele_packet.fuse_alt = drone_altitude.altitude; tele_packet.vvel = drone_altitude.vertical_velocity;
    for(int i=0; i<16; i++) tele_packet.rc[i] = elrs_channels[i];
    tele_packet.motors[0] = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_1);
    tele_packet.motors[1] = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_2);
    tele_packet.motors[2] = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_3);
    tele_packet.motors[3] = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_4);
    tele_packet.sd_status = (f_mount(&USERFatFS, USERPath, 1) == FR_OK) ? 1 : 0;
    tele_packet.gpio_ints = 0;
    if (HAL_GPIO_ReadPin(GPIOB, TOF1_INT_Pin) == GPIO_PIN_RESET) tele_packet.gpio_ints |= (1 << 0);
    if (HAL_GPIO_ReadPin(GPIOB, TOF2_INT_Pin) == GPIO_PIN_RESET) tele_packet.gpio_ints |= (1 << 1);
    if (HAL_GPIO_ReadPin(GPIOB, IMU_INT_Pin) == GPIO_PIN_RESET) tele_packet.gpio_ints |= (1 << 2);
    tele_packet.i2c_cnt = i2c_found_count;
    memcpy(tele_packet.i2c_list, i2c_found_list, 15);
    tele_packet.sensor_status = sensor_init_status;
    tele_packet.mpu_qmc_id[0] = mpu_id_val; tele_packet.mpu_qmc_id[1] = qmc_id_val;
    uint8_t *ptr = (uint8_t*)&tele_packet; uint8_t crc = 0;
    for(uint16_t i=0; i<sizeof(TelemetryPacket)-1; i++) crc ^= ptr[i];
    tele_packet.checksum = crc;
    HAL_UART_Transmit(&huart2, (uint8_t*)&tele_packet, sizeof(TelemetryPacket), 25);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_FATFS_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  
  // 1. START
  quick_beep(1);

  // 2. ESC / MOTORS INIT
  esc_init(&htim2);
  quick_beep(1); 

  // 3. ISOLATE TOF (Clean start)
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin | TOF2_XSHUT_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);

  // 4. BMP280
  bmp280_init_default_params(&bmp280.params);
  bmp280.addr = 0x76; bmp280.i2c = &hi2c1;
  if (bmp280_init(&bmp280, &bmp280.params)) sensor_init_status |= (1 << 0);

  // 5. MPU6050
  mpu6050.addr = 0x68; mpu6050.i2c = &hi2c1;
  uint8_t m_wake = 0x00;
  HAL_I2C_Mem_Write(&hi2c1, 0x68 << 1, 0x6B, 1, &m_wake, 1, 10);
  if (mpu6050_init(&mpu6050)) {
      sensor_init_status |= (1 << 1);
      HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x75, 1, &mpu_id_val, 1, 10);
  }

  // 6. QMC5883L (Force Wakeup)
  qmc5883l.i2c = &hi2c1; qmc5883l.addr = 0x2C;
  uint8_t qmc_setup[2] = {0x01, 0x1D}; // Register 0x0B=0x01, Register 0x09=0x1D
  HAL_I2C_Mem_Write(&hi2c1, 0x2C << 1, 0x0B, 1, &qmc_setup[0], 1, 10);
  HAL_I2C_Mem_Write(&hi2c1, 0x2C << 1, 0x09, 1, &qmc_setup[1], 1, 10);
  if (qmc5883l_init(&qmc5883l)) {
      sensor_init_status |= (1 << 2);
      HAL_I2C_Mem_Read(&hi2c1, 0x2C << 1, 0x0D, 1, &qmc_id_val, 1, 10);
  }

  // 7. TOF1 (VL6180X) - Sequential Wake & Re-init
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  tof1.i2c = &hi2c1; tof1.addr = 0x29;
  if (vl6180x_set_address(&tof1, 0x30)) {
      tof1.addr = 0x30;
      if (vl6180x_init(&tof1)) {
          sensor_init_status |= (1 << 3);
          // Start continuous range mode
          uint8_t start_ranging = 0x03; 
          HAL_I2C_Mem_Write(&hi2c1, 0x30 << 1, 0x018, 1, &start_ranging, 1, 10);
      }
  }
  
  // 8. TOF2 (VL53L5CX)
  HAL_GPIO_WritePin(GPIOB, TOF2_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  tof2_config.platform.address = 0x52;
  tof2_config.platform.handle = &hi2c1;
  if (vl53l5cx_init(&tof2_config) == 0) {
      vl53l5cx_set_resolution(&tof2_config, VL53L5CX_RESOLUTION_8X8);
      vl53l5cx_start_ranging(&tof2_config);
      sensor_init_status |= (1 << 4);
  }

  gps_init(&huart1);
  sensor_fusion_init(10.0f);
  HAL_UART_Receive_IT(&huart6, &elrs_raw_byte, 1);
  HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1);

  // Initialize PID Controllers with SAFER values (V3.40)
  pid_roll.Kp = 0.8f; pid_roll.Ki = 0.01f; pid_roll.Kd = 0.02f;
  pid_roll.integral = 0; pid_roll.last_error = 0;

  pid_pitch.Kp = 0.8f; pid_pitch.Ki = 0.01f; pid_pitch.Kd = 0.02f;
  pid_pitch.integral = 0; pid_pitch.last_error = 0;

  pid_yaw.Kp = 1.5f; pid_yaw.Ki = 0.01f; pid_yaw.Kd = 0.0f;
  pid_yaw.integral = 0; pid_yaw.last_error = 0;

  quick_beep(2); // READY
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  static uint8_t scan_idx = 1;
  uint32_t last_loop_tick = 0;

  while (1)
  {
    // High-speed 500Hz loop timing (2ms)
    uint32_t current_tick = HAL_GetTick();
    if (current_tick - last_loop_tick < 2) continue; 
    last_loop_tick = current_tick;
    
    float dt = 0.002f; // 500Hz

    // 1. READ SENSORS
    if (sensor_init_status & (1 << 0)) bmp280_read_float(&bmp280, &temperature, &pressure, &humidity);
    if (sensor_init_status & (1 << 1)) mpu6050_read_data(&mpu6050, &mpu_data);
    if (sensor_init_status & (1 << 2)) qmc5883l_read_data(&qmc5883l, &qmc_data);
    
    uint16_t range1 = 0;
    if (sensor_init_status & (1 << 3)) range1 = vl6180x_read_range(&tof1);
    
    /* TOF 8x8 Disabled for now
    if (sensor_init_status & (1 << 4)) {
        uint8_t ready = 0;
        vl53l5cx_check_data_ready(&tof2_config, &ready);
        if (ready) vl53l5cx_get_ranging_data(&tof2_config, &tof2_results);
    }
    */
    
    // 2. FUSION
    sensor_fusion_update_attitude(&mpu_data, &qmc_data, dt);
    float baro = 44330.0f * (1.0f - powf(pressure / 101325.0f, 0.1903f));
    sensor_fusion_update_altitude(baro, (float)range1, (float)mpu_data.accel_z, dt);
    sensor_fusion_get_attitude(&drone_attitude);
    sensor_fusion_get_altitude(&drone_altitude);

    // 3. RC INPUTS
    uint16_t raw_thr   = elrs_channels[2]; 
    float target_roll  = ((float)elrs_channels[0] - 1500.0f) / 16.0f; 
    float target_pitch = ((float)elrs_channels[1] - 1500.0f) / 16.0f;
    float target_yaw   = ((float)elrs_channels[3] - 1500.0f) / 10.0f;
    
    uint16_t arm_sw   = elrs_channels[4]; 
    uint16_t mode_sw  = elrs_channels[5]; 
    uint16_t bz_sw    = elrs_channels[8]; // SE (CH9)

    // 4. FLIGHT LOGIC
    if (arm_sw > 1500) {
        if (mode_sw > 1800) {
            // Calibration Mode
            for(int i=0; i<4; i++) esc_set_motor(i+1, raw_thr);
        } 
        else {
            // STABILIZED FLIGHT
            uint16_t throttle = (raw_thr > IDLE_SPEED) ? raw_thr : IDLE_SPEED;
            
            if (raw_thr > (IDLE_SPEED + 10)) { 
                // Add Altitude Hold contribution if active
                if (mode_sw > 1300 && mode_sw <= 1800) {
                    float alt_error = 1.0f - drone_altitude.altitude; 
                    throttle += (uint16_t)(alt_error * 60.0f);
                }

                float roll_corr  = PID_Compute(&pid_roll,  target_roll,  drone_attitude.roll,  dt);
                float pitch_corr = PID_Compute(&pid_pitch, target_pitch, drone_attitude.pitch, dt);
                float yaw_corr   = PID_Compute(&pid_yaw,   target_yaw,   mpu_data.gyro_z / 131.0f, dt);

                for(int i=0; i<4; i++) {
                    float out = (float)throttle;
                    if (i == 0) out = out - roll_corr + pitch_corr + yaw_corr;
                    if (i == 1) out = out + roll_corr + pitch_corr - yaw_corr;
                    if (i == 2) out = out - roll_corr - pitch_corr - yaw_corr;
                    if (i == 3) out = out + roll_corr - pitch_corr + yaw_corr;
                    
                    if (out < IDLE_SPEED) out = IDLE_SPEED;
                    if (out > 2000) out = 2000;
                    esc_set_motor(i+1, (uint16_t)out);
                }
            } else {
                // FIXED IDLE: Absolute smooth rotation on ground
                for(int i=0; i<4; i++) esc_set_motor(i+1, IDLE_SPEED);
                pid_roll.integral = 0; pid_pitch.integral = 0; pid_yaw.integral = 0;
                pid_roll.last_error = 0; pid_pitch.last_error = 0;
            }
        }
    } 
    else {
        esc_stop_all();
        pid_roll.integral = 0; pid_pitch.integral = 0; pid_yaw.integral = 0;
    }

    // 5. BUZZER (SE / CH9)
    if (bz_sw > 1500) HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin, GPIO_PIN_SET);
    else HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin, GPIO_PIN_RESET);

    // 6. TELEMETRY & SCAN
    send_telemetry();
    
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(scan_idx << 1), 1, 1) == HAL_OK) {
        // Background probe
    }
    if (++scan_idx > 127) scan_idx = 1;

    static uint32_t last_crsf = 0;
    if (current_tick - last_crsf > 100) {
        crsf_send_telemetry();
        last_crsf = current_tick;
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 100;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 20000;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 420000;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STAT_LED_GPIO_Port, STAT_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin|uSD_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin|TOF2_XSHUT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : STAT_LED_Pin */
  GPIO_InitStruct.Pin = STAT_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STAT_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : EN_BUZZER_Pin */
  GPIO_InitStruct.Pin = EN_BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(EN_BUZZER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : uSD_CD_Pin IMU_INT_Pin */
  GPIO_InitStruct.Pin = uSD_CD_Pin|IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : uSD_CS_Pin */
  GPIO_InitStruct.Pin = uSD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(uSD_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TOF1_XSHUT_Pin TOF2_XSHUT_Pin */
  GPIO_InitStruct.Pin = TOF1_XSHUT_Pin|TOF2_XSHUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : TOF1_INT_Pin TOF2_INT_Pin */
  GPIO_InitStruct.Pin = TOF1_INT_Pin|TOF2_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
