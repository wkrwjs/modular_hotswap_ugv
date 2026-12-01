/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Dual Motor + Laser Control (Handshake Fixed Version)
  * @details        : is_connected flag 기반 통신, UART ORE 에러 핸들링 추가
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MY_MODULE_ID   0x02  // 사격 모듈
#define MAIN_JETSON_ID 0xF0  // 메인 젯슨

#define TIMEOUT_MS     3000  // 타임아웃 3초
#define HEARTBEAT_MS   1000  // 하트비트 1초 전송 주기
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

uint8_t rx_data;
#define SOF_BYTE      0x7E
#define EOF_BYTE      0x7E
#define RX_FRAME_MAX  32

static uint8_t  rx_frame[RX_FRAME_MAX];
static uint16_t rx_len = 0;
static uint16_t rx_expected_len = 0;

volatile uint8_t is_connected = 0;
volatile uint32_t last_rx_time = 0;
uint32_t last_req_tx_time = 0;       // 연결 요청 보낸 시간
uint32_t last_heartbeat_tx_time = 0; // 하트비트 보낸 시간
volatile uint8_t send_feedback_flag = 0;

int16_t angle_pan = 90;   // 좌우 (PA1)
int16_t angle_tilt = 90;  // 상하 (PA2)
uint8_t laser_state = 0;  // 레이저 (PB5) 0:OFF, 1:ON
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void Send_Packet(uint8_t cmd, uint8_t data1, uint8_t data2);
void Update_Pan_Angle(int16_t angle);
void Update_Tilt_Angle(int16_t angle);
void Update_Laser(uint8_t state);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 패킷 전송 함수
void Send_Packet(uint8_t cmd, uint8_t data1, uint8_t data2)
{
    uint8_t tx_buffer[12];
    uint8_t packet_len;

    tx_buffer[0] = 0x7E;            // Start
    tx_buffer[1] = MAIN_JETSON_ID;  // ADDR
    tx_buffer[2] = cmd;             // CMD

    if (cmd == 0x40) // 모터 피드백
    {
        tx_buffer[3] = 0x02;    // LEN = 2
        tx_buffer[4] = data1;   // Pan
        tx_buffer[5] = data2;   // Tilt
        tx_buffer[6] = 0x00;    // CRC
        tx_buffer[7] = 0x00;    // CRC
        tx_buffer[8] = 0x7E;    // End
        packet_len = 9;
    }
    else // 레이저 피드백, 연결 요청, 하트비트
    {
        tx_buffer[3] = 0x01;    // LEN = 1
        tx_buffer[4] = data1;   // Data
        tx_buffer[5] = 0x00;    // CRC
        tx_buffer[6] = 0x00;    // CRC
        tx_buffer[7] = 0x7E;    // End
        packet_len = 8;
    }

    HAL_UART_Transmit(&huart1, tx_buffer, packet_len, 10);
}

// 좌우 모터 구동 - PA1
void Update_Pan_Angle(int16_t angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    angle_pan = angle;
    uint32_t pulse = ((180 - angle_pan) * 10) + 600;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}

// 상하 모터 구동 - PA2
void Update_Tilt_Angle(int16_t angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    angle_tilt = angle;
    uint32_t pulse = (angle_tilt * 10) + 600;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pulse);
}

// 레이저 구동 - PB5
void Update_Laser(uint8_t state)
{
    laser_state = state;
    if (state == 1) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint8_t b = rx_data;

        // 1. 프레임 시작 대기
        if (rx_len == 0)
        {
            if (b == SOF_BYTE)
            {
                rx_frame[0] = b;
                rx_len = 1;
                rx_expected_len = 0;
            }
            HAL_UART_Receive_IT(&huart1, &rx_data, 1);
            return;
        }

        // 2. 데이터 수집 (오버플로우 방지)
        if (rx_len < RX_FRAME_MAX) {
            rx_frame[rx_len++] = b;
        } else {
            rx_len = 0;
            rx_expected_len = 0;
            HAL_UART_Receive_IT(&huart1, &rx_data, 1);
            return;
        }

        // 3. LEN 확인 및 기대 길이 계산
        if (rx_len == 4)
        {
            uint16_t payload_len = rx_frame[3];
            rx_expected_len = 4 + payload_len + 2 + 1; // Hdr(4) + Data + CRC(2) + EOF(1)

            if (rx_expected_len < 7 || rx_expected_len > RX_FRAME_MAX) {
                rx_len = 0;
                rx_expected_len = 0;
            }
            HAL_UART_Receive_IT(&huart1, &rx_data, 1);
            return;
        }

        // 4. 패킷 완성 시 처리
        if (rx_expected_len != 0 && rx_len >= rx_expected_len)
        {
            if (rx_frame[rx_expected_len - 1] == EOF_BYTE)
            {
                uint8_t dest_addr = rx_frame[1];

                if (dest_addr == MY_MODULE_ID)
                {
                    uint8_t cmd = rx_frame[2];

                    last_rx_time = HAL_GetTick();

                    if (cmd == 0x11 || cmd == 0x20) {
                        is_connected = 1;
                    }
                    // 모터 제어 (연결된 상태에서만 처리)
                    else if (cmd == 0x30 && is_connected) {
                        if (rx_frame[3] == 2) {
                            Update_Pan_Angle(rx_frame[4]);
                            Update_Tilt_Angle(rx_frame[5]);
                            send_feedback_flag = 1;
                        }
                    }
                    // 레이저 제어 (연결된 상태에서만 처리)
                    else if (cmd == 0x31 && is_connected) {
                        if (rx_frame[3] == 1) {
                            Update_Laser(rx_frame[4]);
                            send_feedback_flag = 2;
                        }
                    }
                }
            }
            // 처리 완료 후 버퍼 초기화
            rx_len = 0;
            rx_expected_len = 0;
        }

        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1)
  {
      __HAL_UART_CLEAR_OREFLAG(huart);
      __HAL_UART_CLEAR_NEFLAG(huart);
      __HAL_UART_CLEAR_FEFLAG(huart);
      HAL_UART_AbortReceive(huart);
      HAL_UART_Receive_IT(&huart1, &rx_data, 1);
  }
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // Pan
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3); // Tilt
  HAL_UART_Receive_IT(&huart1, &rx_data, 1); // UART 수신 시작

  last_req_tx_time = HAL_GetTick();
  last_rx_time = HAL_GetTick();

  Update_Pan_Angle(90);
  Update_Tilt_Angle(90);
  Update_Laser(0);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t current_time = HAL_GetTick();

    // 1. 연결 끊김 감지
    if (is_connected && (current_time - last_rx_time > TIMEOUT_MS)) {
        is_connected = 0;
        Update_Laser(0);
    }

    // 2. 연결 요청 (IDLE 상태)
    if (!is_connected) {
        if (current_time - last_req_tx_time >= 1000) {
            last_req_tx_time = current_time;
            Send_Packet(0x10, MY_MODULE_ID, 0); // 1초마다 연결 요청
        }
        continue;
    }

    // 3. 하트비트 전송
    if (current_time - last_heartbeat_tx_time >= HEARTBEAT_MS) {
        last_heartbeat_tx_time = current_time;
        Send_Packet(0x20, 0x00, 0);
    }

    // 4. 피드백 패킷 전송
    if (send_feedback_flag == 1) {
        Send_Packet(0x40, (uint8_t)angle_pan, (uint8_t)angle_tilt);
        send_feedback_flag = 0;
    }
    else if (send_feedback_flag == 2) {
        Send_Packet(0x41, laser_state, 0);
        send_feedback_flag = 0;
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

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim2);
}

static void MX_USART1_UART_Init(void)
{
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
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
