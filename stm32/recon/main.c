/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define AMG8833_ADDR (0x33 << 1)
#define BME280_ADDR  (0x76 << 1)

#define SOF_BYTE      0x7E
#define EOF_BYTE      0x7E
#define ADDR_MAIN     0xF0
#define ADDR_ME       0x01

#define CMD_CONN_REQ  0x10  // 연결 요청
#define CMD_CONN_ACK  0x11  // 연결 수락
#define CMD_HEARTBEAT 0x20
#define CMD_ENV_DATA  0x40
#define CMD_THERMAL   0x41

#define US_TRIG_PORT GPIOA
#define US_TRIG_PIN  GPIO_PIN_1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// [1] 센서 데이터 저장용 변수
volatile uint32_t air_quality = 0;
volatile float distance = 0.0;
volatile float pixels[768];
volatile float center_temp = 0.0;

// [2] BME280 관련 변수 및 구조체
struct {
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    uint8_t  dig_H1, dig_H3;
    int16_t  dig_H2, dig_H4, dig_H5;
    int8_t   dig_H6;
} bme_calib;

volatile float bme_temp = 0.0f;
volatile float bme_humi = 0.0f;
volatile float bme_press = 0.0f;
int32_t t_fine = 0;

// [3] 샘플링 및 타이머 변수
#define INTERVAL_GAS        10
#define INTERVAL_THERMAL    50
#define INTERVAL_ULTRASONIC 100

uint32_t last_time_gas = 0;
uint32_t last_time_thermal = 0;
uint32_t last_time_ultrasonic = 0;
uint32_t last_time_print = 0;

// [4] 필터 및 통신 버퍼
float mlx_filtered_pixels[768] = {0,};
const float MLX_ALPHA = 0.1f;
int16_t thermal_tx_buffer[768];

float mq_filtered_val = 0.0f;
const float GAS_ALPHA = 0.1f;

const float DIST_ALPHA = 0.3f;

// 초음파 캡처 변수
volatile uint32_t ic_val1 = 0;
volatile uint32_t ic_val2 = 0;
volatile uint32_t ic_difference = 0;
volatile uint8_t is_first_captured = 0;

// 통신 관련
uint8_t rx_data;
uint8_t rx_buffer[30];
uint8_t rx_idx = 0;
uint8_t parsing_state = 0;
// [통신 타이머 변수 추가]
uint32_t last_time_heartbeat_tx = 0; // 내가 하트비트 보낸 시간
uint32_t last_time_packet_rx = 0;    // PC로부터 뭔가 받은 마지막 시간

volatile uint8_t is_connected = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

// 필터 및 기타 함수들
void Filter_MLX90640(volatile float *new_data);
float Filter_MQ135(float raw_val);
void HCSR04_Trigger(void);
float Filter_Ultrasonic(float raw_dist);

// BME280 및 통신 함수
void BME280_Init(void);
void BME280_Read(void);
void Send_HDLC_Packet(uint8_t cmd, uint8_t *data, uint16_t len);

uint32_t Read_MQ135(void);
void Read_Thermal_Pixels(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 1. printf 리타겟팅
#ifdef __GNUC__
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 10);
    return ch;
}

// 2. DWT 딜레이 함수
void DWT_Init(void) {
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}
void DWT_Delay_us(volatile uint32_t microseconds) {
    uint32_t clk_cycle_start = DWT->CYCCNT;
    microseconds *= (HAL_RCC_GetHCLKFreq() / 1000000);
    while ((DWT->CYCCNT - clk_cycle_start) < microseconds);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	//float pixels[64];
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
  MX_ADC1_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init();
  HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);

  // BME280 초기화
  BME280_Init();

  // UART 수신 대기
  HAL_UART_Receive_IT(&huart1, &rx_data, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  uint32_t current_time = HAL_GetTick();

	  // =======================================================
	  // [0] 연결 관리 (핸드쉐이크 & 하트비트)
	  // =======================================================

	  // 1. 연결 끊김 감지 (3초 타임아웃)
	  // 연결된 상태인데, 3초(3000ms) 동안 아무것도 못 받았다면 -> 연결 끊김 처리
	  if (is_connected && (current_time - last_time_packet_rx > 3000)) {
		  is_connected = 0;
	  }

	  // 2. 연결 요청 (끊겨있을 때)
	  if (is_connected == 0)
	  {
		  if (current_time - last_time_print >= 1000) // 1초마다 요청
		  {
			  last_time_print = current_time;
			  uint8_t req_data[1] = {ADDR_ME};
			  Send_HDLC_Packet(CMD_CONN_REQ, req_data, 1);
			  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // LED 깜빡
		  }
		  continue; // 연결 안 되면 아래 센서 로직 실행 X
	  }

		// 3. 하트비트 전송 (1초마다)
		// 연결된 상태라면 주기적으로 "나 살아있음" 전송
		if (current_time - last_time_heartbeat_tx >= 1000)
		{
			last_time_heartbeat_tx = current_time;
			uint8_t dummy[1] = {0x00};
			Send_HDLC_Packet(CMD_HEARTBEAT, dummy, 1);
		}

		// =======================================================
		// [1] 센서 데이터 측정 (기존 코드 유지)
		// =======================================================
		if (current_time - last_time_gas >= INTERVAL_GAS) {
			last_time_gas = current_time;
			uint32_t raw_gas = Read_MQ135();
			air_quality = (uint32_t)Filter_MQ135((float)raw_gas);
		}

		if (current_time - last_time_thermal >= INTERVAL_THERMAL) {
			last_time_thermal = current_time;
			Read_Thermal_Pixels();
			Filter_MLX90640(pixels);
			float sum = mlx_filtered_pixels[367] + mlx_filtered_pixels[368] +
						mlx_filtered_pixels[399] + mlx_filtered_pixels[400];
			center_temp = sum / 4.0f;
		}

		if (current_time - last_time_ultrasonic >= 200) {
			last_time_ultrasonic = current_time;
			HCSR04_Trigger();
		}

		// =======================================================
		// [2] 데이터 전송 (500ms 주기) (기존 코드 유지)
		// =======================================================
		if (current_time - last_time_print >= 500) {
			last_time_print = current_time;
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

			BME280_Read();

			// A. 환경 데이터
			uint8_t env_data[18];
			uint16_t gas_u16 = (uint16_t)air_quality;

			memcpy(&env_data[0], &gas_u16, 2);
			memcpy(&env_data[2], (float*)&distance, 4);
			memcpy(&env_data[6], (float*)&bme_temp, 4);
			memcpy(&env_data[10], (float*)&bme_humi, 4);
			memcpy(&env_data[14], (float*)&bme_press, 4);

			Send_HDLC_Packet(CMD_ENV_DATA, env_data, 18);
			HAL_Delay(50);

			// B. 열화상 데이터
			for(int i=0; i<768; i++) {
				thermal_tx_buffer[i] = (int16_t)(pixels[i] * 100.0f);
			}
			Send_HDLC_Packet(CMD_THERMAL, (uint8_t*)thermal_tx_buffer, 1536);
		}
	}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 96;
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
  sConfig.Channel = ADC_CHANNEL_0;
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
  hi2c1.Init.ClockSpeed = 100000;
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 96-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  huart1.Init.BaudRate = 115200;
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
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// [센서 함수 1] MQ-135 읽기
uint32_t Read_MQ135(void) {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) {
        uint32_t val = HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
        return val;
    }
    HAL_ADC_Stop(&hadc1);
    return 0;
}

// [센서 함수 2] MLX90640 읽기
void Read_Thermal_Pixels(void) {
    uint16_t dev_addr = AMG8833_ADDR;
    uint8_t buffer[1536];
    const float USER_OFFSET = 36.0f;
    const float SENSITIVITY = 0.1f;

    if(HAL_I2C_Mem_Read(&hi2c1, dev_addr, 0x0400, I2C_MEMADD_SIZE_16BIT, buffer, 1536, 500) == HAL_OK) {
        for(int i = 0; i < 768; i++) {
            int16_t raw_val = (buffer[2*i] << 8) | buffer[2*i+1];
            float temp_val = ((float)raw_val * SENSITIVITY) + USER_OFFSET;
            if(temp_val >= -50.0f && temp_val <= 150.0f) {
                pixels[i] = temp_val;
            }
        }
    }
}

// [센서 함수 3] BME280 초기화
void BME280_Init(void) {
    // 1. Reset
    uint8_t cmd_reset[2] = {0xE0, 0xB6};
    HAL_I2C_Master_Transmit(&hi2c1, BME280_ADDR, cmd_reset, 2, 100);
    HAL_Delay(100);

    // 2. 보정값 읽기
    uint8_t calib_data[26], calib_data_h[7], calib_P[18];

    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0x88, 1, calib_data, 6, 100);
    bme_calib.dig_T1 = (calib_data[1] << 8) | calib_data[0];
    bme_calib.dig_T2 = (calib_data[3] << 8) | calib_data[2];
    bme_calib.dig_T3 = (calib_data[5] << 8) | calib_data[4];

    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0x8E, 1, calib_P, 18, 100);
    bme_calib.dig_P1 = (calib_P[1] << 8) | calib_P[0];
    bme_calib.dig_P2 = (calib_P[3] << 8) | calib_P[2];
    bme_calib.dig_P3 = (calib_P[5] << 8) | calib_P[4];
    bme_calib.dig_P4 = (calib_P[7] << 8) | calib_P[6];
    bme_calib.dig_P5 = (calib_P[9] << 8) | calib_P[8];
    bme_calib.dig_P6 = (calib_P[11] << 8) | calib_P[10];
    bme_calib.dig_P7 = (calib_P[13] << 8) | calib_P[12];
    bme_calib.dig_P8 = (calib_P[15] << 8) | calib_P[14];
    bme_calib.dig_P9 = (calib_P[17] << 8) | calib_P[16];

    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0xA1, 1, &bme_calib.dig_H1, 1, 100);
    HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0xE1, 1, calib_data_h, 7, 100);
    bme_calib.dig_H2 = (calib_data_h[1] << 8) | calib_data_h[0];
    bme_calib.dig_H3 = calib_data_h[2];
    bme_calib.dig_H4 = (calib_data_h[3] << 4) | (calib_data_h[4] & 0x0F);
    bme_calib.dig_H5 = (calib_data_h[5] << 4) | (calib_data_h[4] >> 4);
    bme_calib.dig_H6 = calib_data_h[6];

    // 3. 설정 (Normal Mode)
    uint8_t cmd_hum[2] = {0xF2, 0x01};
    HAL_I2C_Master_Transmit(&hi2c1, BME280_ADDR, cmd_hum, 2, 100);
    uint8_t cmd_meas[2] = {0xF4, 0x27};
    HAL_I2C_Master_Transmit(&hi2c1, BME280_ADDR, cmd_meas, 2, 100);
}

// [센서 함수 4] BME280 읽기
void BME280_Read(void) {
    uint8_t raw_data[8];
    if(HAL_I2C_Mem_Read(&hi2c1, BME280_ADDR, 0xF7, 1, raw_data, 8, 100) != HAL_OK) return;

    int32_t adc_P = (raw_data[0] << 12) | (raw_data[1] << 4) | (raw_data[2] >> 4);
    int32_t adc_T = (raw_data[3] << 12) | (raw_data[4] << 4) | (raw_data[5] >> 4);
    int32_t adc_H = (raw_data[6] << 8) | raw_data[7];

    int32_t var1, var2;
    var1 = ((((adc_T >> 3) - ((int32_t)bme_calib.dig_T1 << 1))) * ((int32_t)bme_calib.dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)bme_calib.dig_T1)) * ((adc_T >> 4) - ((int32_t)bme_calib.dig_T1))) >> 12) * ((int32_t)bme_calib.dig_T3)) >> 14;
    t_fine = var1 + var2;
    bme_temp = ((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t var1_p, var2_p, p;
    var1_p = ((int64_t)t_fine) - 128000;
    var2_p = var1_p * var1_p * (int64_t)bme_calib.dig_P6;
    var2_p = var2_p + ((var1_p * (int64_t)bme_calib.dig_P5) << 17);
    var2_p = var2_p + (((int64_t)bme_calib.dig_P4) << 35);
    var1_p = ((var1_p * var1_p * (int64_t)bme_calib.dig_P3) >> 8) + ((var1_p * (int64_t)bme_calib.dig_P2) << 12);
    var1_p = (((((int64_t)1) << 47) + var1_p)) * ((int64_t)bme_calib.dig_P1) >> 33;

    if (var1_p == 0) bme_press = 0.0f;
    else {
        p = 1048576 - adc_P;
        p = (((p << 31) - var2_p) * 3125) / var1_p;
        var1_p = (((int64_t)bme_calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        var2_p = (((int64_t)bme_calib.dig_P8) * p) >> 19;
        p = ((p + var1_p + var2_p) >> 8) + (((int64_t)bme_calib.dig_P7) << 4);
        bme_press = (float)p / 256.0f / 100.0f;
    }

    int32_t v_x1_u32r = (t_fine - ((int32_t)76800));
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)bme_calib.dig_H4) << 20) - (((int32_t)bme_calib.dig_H5) * v_x1_u32r)) +
                 ((int32_t)16384)) >> 15) * (((((((v_x1_u32r * ((int32_t)bme_calib.dig_H6)) >> 10) *
                 (((v_x1_u32r * ((int32_t)bme_calib.dig_H3)) >> 11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) *
                 ((int32_t)bme_calib.dig_H2) + 8192) >> 14));
    v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)bme_calib.dig_H1)) >> 4));
    v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
    v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);
    bme_humi = (uint32_t)(v_x1_u32r >> 12) / 1024.0f;
}

// [필터 함수들]
void Filter_MLX90640(volatile float *new_data) {
    for(int i = 0; i < 768; i++) {
        if(mlx_filtered_pixels[i] == 0.0f) mlx_filtered_pixels[i] = new_data[i];
        else mlx_filtered_pixels[i] = (mlx_filtered_pixels[i] * (1.0f - MLX_ALPHA)) + (new_data[i] * MLX_ALPHA);
    }
}
float Filter_MQ135(float raw_val) {
    if (mq_filtered_val == 0.0f) mq_filtered_val = raw_val;
    else mq_filtered_val = (mq_filtered_val * (1.0f - GAS_ALPHA)) + (raw_val * GAS_ALPHA);
    return mq_filtered_val;
}
float Filter_Ultrasonic(float raw_dist) {
    if (raw_dist < 1.0f || raw_dist > 400.0f) return distance;
    if (distance == 0.0f) distance = raw_dist;
    else distance = (distance * (1.0f - DIST_ALPHA)) + (raw_dist * DIST_ALPHA);
    return distance;
}

// [초음파 트리거 및 캡처]
void HCSR04_Trigger(void) {
    HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_SET);
    for(int i=0; i<100; i++) __NOP();
    HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_RESET);
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        if (is_first_captured == 0) {
            ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            is_first_captured = 1;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
        } else {
            ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            if (ic_val2 > ic_val1) ic_difference = ic_val2 - ic_val1;
            else if (ic_val1 > ic_val2) ic_difference = (0xFFFF - ic_val1) + ic_val2;

            float dist = ic_difference * 0.034f / 2.0f;
            Filter_Ultrasonic(dist);
            is_first_captured = 0;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }
}

// [통신 함수]
void Send_HDLC_Packet(uint8_t cmd, uint8_t *data, uint16_t len) {
    static uint8_t tx_buffer[1600];
    uint16_t idx = 0;
    tx_buffer[idx++] = SOF_BYTE;
    tx_buffer[idx++] = ADDR_MAIN;
    tx_buffer[idx++] = cmd;
    if (len > 255) tx_buffer[idx++] = 0xFF; else tx_buffer[idx++] = (uint8_t)len;
    memcpy(&tx_buffer[idx], data, len);
    idx += len;
    tx_buffer[idx++] = 0x00; tx_buffer[idx++] = 0x00; tx_buffer[idx++] = EOF_BYTE;
    HAL_UART_Transmit(&huart1, tx_buffer, idx, 1000);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if(huart->Instance == USART1) {
        if (rx_data == 0x7E) {
            // (A) 문장의 끝 (해석 시작)
            if (parsing_state == 1) {
                parsing_state = 0;

                // 최소 길이 & 내 주소 확인
                if (rx_idx >= 2 && rx_buffer[0] == ADDR_ME)
                {
                    uint8_t cmd = rx_buffer[1];

                    // [중요] 유효한 패킷을 받으면 수신 시간 갱신 (연결 생존 확인)
                    last_time_packet_rx = HAL_GetTick();

                    // 1. 연결 수락 (ACK)
                    if (cmd == CMD_CONN_ACK) {
                        is_connected = 1;
                    }
                    // 2. 하트비트 수신 (PC가 보낸 0x20)
                    else if (cmd == CMD_HEARTBEAT) {
                        is_connected = 1; // 하트비트가 오면 연결된 것임
                    }
                }
            }
            // (B) 문장의 시작
            else {
                parsing_state = 1; rx_idx = 0;
                memset(rx_buffer, 0, sizeof(rx_buffer));
            }
        }
        else if (parsing_state == 1 && rx_idx < 30) {
            rx_buffer[rx_idx++] = rx_data;
        }
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}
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
