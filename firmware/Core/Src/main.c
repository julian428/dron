/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (PINOUT SYNCED)
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "fatfs.h"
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
uint16_t elrs_channels[16] = {1000, 1500, 1500, 1500};
uint8_t elrs_raw_byte;
extern uint8_t gps_rx_byte;

#pragma pack(push, 1)
typedef struct {
    uint16_t header;
    int16_t ax, ay, az, gx, gy, gz, mx, my, mz;
    float temp, press, baro_alt;
    uint8_t range1;
    int16_t range2[64];
    float lat, lon, gps_alt;
    uint8_t fix, sats;
    float current, vbat;
    float roll, pitch, yaw, fuse_alt, vvel;
    uint16_t rc_channels[4];
    uint8_t checksum;
} TelemetryPacket;
#pragma pack(pop)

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
void send_telemetry(void);
void crsf_parse_packet(uint8_t *buffer);
uint32_t ADC_Read_Chan(uint32_t channel);

/* USER CODE BEGIN 0 */
void uart_print(char* str) {
    HAL_UART_Transmit(&huart2, (uint8_t*)str, strlen(str), 100);
}

uint32_t ADC_Read_Chan(uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint32_t val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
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
    }
}

void crsf_parse_packet(uint8_t *buffer) {
    elrs_channels[0] = (((uint16_t)buffer[0]) | ((uint16_t)buffer[1] << 8)) & 0x07FF;
    elrs_channels[1] = (((uint16_t)buffer[1] >> 3) | ((uint16_t)buffer[2] << 5)) & 0x07FF;
    elrs_channels[2] = (((uint16_t)buffer[2] >> 6) | ((uint16_t)buffer[3] << 2) | ((uint16_t)buffer[4] << 10)) & 0x07FF;
    elrs_channels[3] = (((uint16_t)buffer[4] >> 1) | ((uint16_t)buffer[5] << 7)) & 0x07FF;
    for(int i=0; i<4; i++) elrs_channels[i] = (elrs_channels[i] * 1000 / 2047) + 1000;
}

void send_telemetry(void) {
    tele_packet.header = 0xAA55;
    tele_packet.ax = mpu_data.accel_x; tele_packet.ay = mpu_data.accel_y; tele_packet.az = mpu_data.accel_z;
    tele_packet.temp = temperature; tele_packet.press = pressure;
    tele_packet.baro_alt = 44330.0f * (1.0f - powf(pressure / 101325.0f, 0.1903f));
    tele_packet.range1 = vl6180x_read_range(&tof1);
    for(int i=0; i<64; i++) tele_packet.range2[i] = tof2_results.distance_mm[i];
    gps_t *gps = gps_get_data();
    tele_packet.lat = gps->latitude; tele_packet.lon = gps->longitude; tele_packet.gps_alt = gps->altitude;
    tele_packet.fix = (uint8_t)gps->fix_quality; tele_packet.sats = (uint8_t)gps->satellites;
    
    tele_packet.current = ((float)ADC_Read_Chan(ADC_CHANNEL_9) * 3.3f / 4095.0f - 0.1f) * 20.0f;
    if(tele_packet.current < 0) tele_packet.current = 0;
    tele_packet.vbat = ((float)ADC_Read_Chan(ADC_CHANNEL_8) * 3.3f / 4095.0f) * 11.0f;

    tele_packet.roll = drone_attitude.roll; tele_packet.pitch = drone_attitude.pitch; tele_packet.yaw = drone_attitude.yaw;
    tele_packet.fuse_alt = drone_altitude.altitude; tele_packet.vvel = drone_altitude.vertical_velocity;
    for(int i=0; i<4; i++) tele_packet.rc_channels[i] = elrs_channels[i];
    uint8_t *ptr = (uint8_t*)&tele_packet; uint8_t crc = 0;
    for(uint16_t i=0; i<sizeof(TelemetryPacket)-1; i++) crc ^= ptr[i];
    tele_packet.checksum = crc;
    HAL_UART_Transmit(&huart2, (uint8_t*)&tele_packet, sizeof(TelemetryPacket), 20);
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  uart_print("\r\n--- DRON START ---\r\n");

  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */

  // Sensors
  if (HAL_I2C_IsDeviceReady(&hi2c1, BMP280_I2C_ADDRESS_0 << 1, 2, 10) == HAL_OK) {
      bmp280_init_default_params(&bmp280.params);
      bmp280.addr = BMP280_I2C_ADDRESS_0;
      bmp280.i2c = &hi2c1;
      bmp280_init(&bmp280, &bmp280.params);
      uart_print("BMP OK\r\n");
  }
  
  gps_init(&huart1);
  esc_init(&htim2);

  // TOF Reset Sequence
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin | TOF2_XSHUT_Pin, GPIO_PIN_RESET);
  HAL_Delay(50);
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  tof1.i2c = &hi2c1; tof1.addr = 0x29;
  if (vl6180x_init(&tof1)) vl6180x_set_address(&tof1, 0x30);
  
  HAL_GPIO_WritePin(GPIOB, TOF2_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  tof2_config.platform.address = 0x52;
  tof2_config.platform.handle = &hi2c1;
  if (vl53l5cx_init(&tof2_config) == 0) {
      vl53l5cx_set_resolution(&tof2_config, VL53L5CX_RESOLUTION_8X8);
      vl53l5cx_start_ranging(&tof2_config);
      uart_print("TOF Matrix OK\r\n");
  }

  sensor_fusion_init(10.0f);
  HAL_UART_Receive_IT(&huart6, &elrs_raw_byte, 1);

  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t start = HAL_GetTick();
    bmp280_read_float(&bmp280, &temperature, &pressure, &humidity);
    qmc5883l_read_data(&qmc5883l, &qmc_data);
    mpu6050_read_data(&mpu6050, &mpu_data);

    uint8_t ready = 0;
    vl53l5cx_check_data_ready(&tof2_config, &ready);
    if (ready) vl53l5cx_get_ranging_data(&tof2_config, &tof2_results);

    sensor_fusion_update_attitude(&mpu_data, &qmc_data, 0.1f);
    float baro = 44330.0f * (1.0f - powf(pressure / 101325.0f, 0.1903f));
    sensor_fusion_update_altitude(baro, (float)vl6180x_read_range(&tof1), (float)mpu_data.accel_z, 0.1f);
    sensor_fusion_get_attitude(&drone_attitude);
    sensor_fusion_get_altitude(&drone_altitude);

    // Motor Passthrough
    for(int i=1; i<=4; i++) esc_set_motor(i, elrs_channels[0]);

    send_telemetry();
    uint32_t wait = 100 - (HAL_GetTick() - start);
    if (wait > 0 && wait <= 100) HAL_Delay(wait);
    /* USER CODE END WHILE */
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3);
}

static void MX_ADC1_Init(void) {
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
  HAL_ADC_Init(&hadc1);
}

static void MX_I2C1_Init(void) {
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  HAL_I2C_Init(&hi2c1);
}

static void MX_SPI2_Init(void) {
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  HAL_SPI_Init(&hspi2);
}

static void MX_TIM2_Init(void) {
  TIM_OC_InitTypeDef sOC = {0};
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 100;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 20000;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  HAL_TIM_PWM_Init(&htim2);
  sOC.OCMode = TIM_OCMODE_PWM1;
  sOC.Pulse = 0;
  sOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim2, &sOC, TIM_CHANNEL_1);
  HAL_TIM_PWM_ConfigChannel(&htim2, &sOC, TIM_CHANNEL_2);
  HAL_TIM_PWM_ConfigChannel(&htim2, &sOC, TIM_CHANNEL_3);
  HAL_TIM_PWM_ConfigChannel(&htim2, &sOC, TIM_CHANNEL_4);
  HAL_TIM_MspPostInit(&htim2);
}

static void MX_USART1_UART_Init(void) {
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.Mode = UART_MODE_TX_RX;
  HAL_UART_Init(&huart1);
}

static void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.Mode = UART_MODE_TX;
  HAL_UART_Init(&huart2);
}

static void MX_USART6_UART_Init(void) {
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 420000;
  huart6.Init.Mode = UART_MODE_TX_RX;
  HAL_UART_Init(&huart6);
}

static void MX_DMA_Init(void) {
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  
  HAL_GPIO_WritePin(STAT_LED_GPIO_Port, STAT_LED_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, EN_BUZZER_Pin|uSD_CS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, TOF1_XSHUT_Pin|TOF2_XSHUT_Pin, GPIO_PIN_RESET);

  // LED PC15
  GPIO_InitStruct.Pin = STAT_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(STAT_LED_GPIO_Port, &GPIO_InitStruct);

  // Buzzer PA4
  GPIO_InitStruct.Pin = EN_BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  HAL_GPIO_Init(EN_BUZZER_GPIO_Port, &GPIO_InitStruct);

  // uSD CS PA8 with Pull-up
  GPIO_InitStruct.Pin = uSD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(uSD_CS_GPIO_Port, &GPIO_InitStruct);

  // TOF XSHUT PB4, PB5 with Pull-down
  GPIO_InitStruct.Pin = TOF1_XSHUT_Pin|TOF2_XSHUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {}
}
