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
#include <stdbool.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
	STATE_LOCKED,      // 0: 잠김
	STATE_UNLOCKED,    // 1: 잠금 해제됨
	STATE_WAIT_TAKE,   // 2: 반출 대기
	STATE_WAIT_RETURN, // 3: 반납 대기
	STATE_CALC_WEIGHT  // 4: 무게 계산
} cargo_state_t; // 보급 상태 정의

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAL_MODE 1

#define ZERO_BAND_G   5.0f

//HX711 DT(데이터)
#define HX711_DT_PORT GPIOA
#define HX711_DT_PIN GPIO_PIN_1
//HX711 SCK(클럭)
#define HX711_SCK_PORT GPIOA
#define HX711_SCK_PIN GPIO_PIN_2

#define WEIGHT_AVG_CNT 10

#define SOL_RELAY_PORT GPIOA
#define SOL_RELAY_PIN GPIO_PIN_3

//7seg
#define SEG_SDI_PORT GPIOB
#define SEG_SDI_PIN GPIO_PIN_5
#define SEG_SCLK_PORT GPIOB
#define SEG_SCLK_PIN GPIO_PIN_3
#define SEG_LOAD_PORT GPIOB
#define SEG_LOAD_PIN GPIO_PIN_4

//keypad
//Rows(output)
#define KP_R1_PORT GPIOB
#define KP_R1_PIN  GPIO_PIN_0
#define KP_R2_PORT GPIOB
#define KP_R2_PIN  GPIO_PIN_1
#define KP_R3_PORT GPIOB
#define KP_R3_PIN  GPIO_PIN_2
#define KP_R4_PORT GPIOB
#define KP_R4_PIN  GPIO_PIN_10
//Cols(input)
#define KP_C1_PORT GPIOB
#define KP_C1_PIN  GPIO_PIN_12
#define KP_C2_PORT GPIOB
#define KP_C2_PIN  GPIO_PIN_13
#define KP_C3_PORT GPIOB
#define KP_C3_PIN  GPIO_PIN_14
#define KP_C4_PORT GPIOB
#define KP_C4_PIN  GPIO_PIN_15

#define PIN_LEN 4

// ====== RS232 Protocol (Cargo Module) ======
#define SOF                 0x7E
#define EOF_FLAG            0x7E
#define MY_ADDR             0x03
#define MAIN_ADDR           0xF0

// CMD
#define CMD_CONN_REQ        0x10
#define CMD_CONN_ACK        0x11
#define CMD_HEARTBEAT       0x20
#define CMD_CTRL_CMD        0x30
#define CMD_WEIGHT          0x40
#define CMD_LOCKSTATE       0x41
#define CMD_IRSTATE         0x42

// 0x41 GUI 표시용 상태값(표 기준)
#define GUI_LOCK_LOCK      0x00   // LOCK(기본/강제잠금)
#define GUI_LOCK_WAIT_PW   0x01   // WAIT_PW(입력활성)
#define GUI_LOCK_UNLOCK    0x02   // UNLOCK(잠금해제)

#define CMD_PW_CHANGE       0x31
#define CMD_PW_CHANGE_RSP   0x43

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

// 현재 보급 모듈 상태
cargo_state_t state = STATE_LOCKED;

// 입력 트리거 변수 (센서/통신)
bool unlock_cmd = false; // 잠금 해제 명령
bool ir_detected = false; // 물자 반출 감지
bool return_done = false; // 보급 종료 판단

bool ir_curr = false; // 현재 IR 상태
bool ir_prev = false; // 이전 IR 상태
bool ir_event = false; // IR 상태가 바뀌는 순간

// 무게 관련 변수
int weight_before = 0;
int weight_after = 0;
int weight_diff = 0;

// 2중 잠금
volatile bool auth_enable = false; // GUI에서 허용 버튼
static uint8_t pin_buf[PIN_LEN] = {0,0,0,0};
static uint8_t pin_len = 0;

// 비밀번호
static uint8_t PIN_CODE[PIN_LEN] = {1,2,3,4};

static uint8_t seg_digits[4] = {0xFF,0xFF,0xFF,0xFF};

// keypad
static uint8_t last_key = 0xFF;
static uint32_t key_last_tick = 0;

#define PIN_ERR_MS 1000
#define PIN_OK_MS  1000
#define OK_BLINK_MS 200

typedef enum { FB_NONE, FB_ERR, FB_OK } fb_state_t;
static fb_state_t fb_state = FB_NONE;
static uint32_t fb_until = 0;
static uint32_t fb_next_toggle = 0;
static bool fb_visible = true;

static uint32_t ir_on_tick = 0;
static uint32_t ir_off_tick = 0;
static bool ir_on_latched = false;

static volatile uint8_t rx_byte;
static volatile bool uart_rx_started = false;
static volatile bool is_connected = false;

// 파서 상태
typedef enum { RX_WAIT_SOF, RX_ADDR, RX_CMD, RX_LEN, RX_DATA, RX_CRC1, RX_CRC2, RX_WAIT_EOF } rx_state_t;
static rx_state_t rx_state = RX_WAIT_SOF;
static uint8_t rx_addr, rx_cmd, rx_len;
static uint8_t rx_data[255];
static uint8_t rx_idx;

static int32_t hx_offset = 0;
static float   hx_scale  = 1.0f;

static uint8_t sol_locked = 1; // 1=잠김, 0=열림

// ====== 연결/하트비트 관리용 ======
static volatile bool rx_frame_event = false; // 유효 프레임 1개라도 수신했음을 ISR에서 알림
static uint32_t last_rx_tick = 0;            // 마지막 유효 프레임 수신 시간 (ms)

static uint32_t conn_tick = 0;               // CONN_REQ 주기 타이머
static uint8_t  conn_fail_cnt = 0;           // 연속 실패 카운트(3회)

static uint32_t hb_tick = 0;                 // HEARTBEAT 주기 타이머

static volatile bool pending_hb_reply = false;

static volatile uint32_t last_rx_byte_tick = 0;

static volatile bool force_unlock_cmd = false; // 0x30 data=0x02 관리자 강제 열림

static volatile bool pending_pw_rsp = false;
static volatile uint8_t pending_pw_status = 0x01; // 0=성공, 1=실패

static volatile bool pending_status_refresh = false;
static uint8_t gui_lock_prev = 0xFF;

// ===== BUZZER pattern player =====
typedef struct {
  uint16_t on_ms;
  uint16_t off_ms;
  uint8_t  repeat;   // 몇 번 반복
} buz_step_t;

static volatile bool buz_playing = false;
static bool buz_is_on = false;
static uint32_t buz_next_tick = 0;

static const buz_step_t *buz_pat = NULL;
static uint8_t buz_pat_len = 0;
static uint8_t buz_i = 0;
static uint8_t buz_rep_left = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static bool DecodePin4(const uint8_t *in, uint8_t len, uint8_t out4[4]);

static void Buzzer_Play(const buz_step_t *pat, uint8_t pat_len);
static void Buzzer_Update(void);
extern const buz_step_t BUZ_KEY[];
extern const uint8_t BUZ_KEY_LEN;

extern const buz_step_t BUZ_OK[];
extern const uint8_t BUZ_OK_LEN;

extern const buz_step_t BUZ_ERR[];
extern const uint8_t BUZ_ERR_LEN;

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
bool IR_IsDetected(void)
{
	return (HAL_GPIO_ReadPin(IR_IN_GPIO_Port, IR_IN_Pin)==GPIO_PIN_RESET);
}

//SCK 제어 함수
static inline void HX711_SCK_HIGH(void)
{
	HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_SET);
}
static inline void HX711_SCK_LOW(void)
{
	HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, GPIO_PIN_RESET);
}

// DT 읽기 함수
static inline uint8_t HX711_DT_READ(void)
{
	return HAL_GPIO_ReadPin(HX711_DT_PORT, HX711_DT_PIN);
}

// HX711 Raw 값 읽기
int32_t HX711_ReadRaw(void)
{
	int32_t value = 0;

	// 데이터가 준비될 때까지 대기 (ADC 변환이 끝나기까지 대기)
	uint32_t t0 = HAL_GetTick();
	while(HX711_DT_READ()){
	  if(HAL_GetTick() - t0 > 20){
	    return 0x7FFFFFFF; // timeout 에러
	  }
	}

	for(int i=0; i<24; i++)
	{
		HX711_SCK_HIGH();
		value = value << 1;
		HX711_SCK_LOW();

		if(HX711_DT_READ())
			value++; // HX711이 내놓은 비트가 1이면 참이므로 맨 마지막 비트 (LSB)자리에 1을 써놓는다
	}

	HX711_SCK_HIGH();
	HX711_SCK_LOW();

	if(value & 0x800000)
		value |= 0xFF000000; // signed 값 만들기

	return value;
}

// 평균 (로드셀 흔들림)
int32_t HX711_ReadAverage(uint8_t samples)
{
	 int64_t sum = 0;
	    uint8_t ok = 0;

	    for(uint8_t i = 0; i < samples; i++)
	    {
	        int32_t r = HX711_ReadRaw();

	        // timeout이면 버림
	        if(r == 0x7FFFFFFF) continue;

	        sum += r;
	        ok++;
	        HAL_Delay(1);
	    }

	    // 전부 timeout이면 에러값 리턴
	    if(ok == 0) return 0x7FFFFFFF;

	    return (int32_t)(sum / ok);
}

// 솔레노이드 잠금 함수
static inline void Solenoid_Lock(void)
{
	HAL_GPIO_WritePin(SOL_CTRL_GPIO_Port, SOL_CTRL_Pin, GPIO_PIN_SET);
	    sol_locked = 1;
}

//솔레노이드 해제 함수
static inline void Solenoid_Unlock(void)
{
	HAL_GPIO_WritePin(SOL_CTRL_GPIO_Port, SOL_CTRL_Pin, GPIO_PIN_RESET);
	    sol_locked = 0;
}

// ===== TM74HC595(7seg) bit-bang =====
static inline void SEG_SDI_H(void){ HAL_GPIO_WritePin(SEG_SDI_PORT, SEG_SDI_PIN, GPIO_PIN_SET); }
static inline void SEG_SDI_L(void){ HAL_GPIO_WritePin(SEG_SDI_PORT, SEG_SDI_PIN, GPIO_PIN_RESET); }
static inline void SEG_SCLK_H(void){ HAL_GPIO_WritePin(SEG_SCLK_PORT, SEG_SCLK_PIN, GPIO_PIN_SET); }
static inline void SEG_SCLK_L(void){ HAL_GPIO_WritePin(SEG_SCLK_PORT, SEG_SCLK_PIN, GPIO_PIN_RESET); }
static inline void SEG_LOAD_H(void){ HAL_GPIO_WritePin(SEG_LOAD_PORT, SEG_LOAD_PIN, GPIO_PIN_SET); }
static inline void SEG_LOAD_L(void){ HAL_GPIO_WritePin(SEG_LOAD_PORT, SEG_LOAD_PIN, GPIO_PIN_RESET); }

#define SEG_ACTIVE_LOW 1

static inline uint8_t SEG_FIX_POL(uint8_t x){
#if SEG_ACTIVE_LOW
  return (uint8_t)~x;
#else
  return x;
#endif
}

static void shiftOut8_MSB(uint8_t data)
{
	for(int i=0; i<8; i++)
	{
		if(data & 0x80) SEG_SDI_H(); else SEG_SDI_L();
		SEG_SCLK_H();
		SEG_SCLK_L();
		data <<= 1;
	}
}

// 7seg 숫자 패천
static const uint8_t SEG_FONT[11] = {
    0x3F, //0
    0x06, //1
    0x5B, //2
    0x4F, //3
    0x66, //4
    0x6D, //5
    0x7D, //6
    0x07, //7
    0x7F, //8
    0x6F, //9
    0x40  //'-' (10)
};


static uint8_t SEG_Encode(uint8_t v)
{

  if(v == 0xFF) return 0x00;     // blank
  if(v <= 9)    return SEG_FONT[v];
  if(v == 10)   return SEG_FONT[10];
  return 0x00;
}

static void SEG_Update(void)
{
  uint8_t p0 = SEG_FIX_POL(SEG_Encode(seg_digits[0]));
  uint8_t p1 = SEG_FIX_POL(SEG_Encode(seg_digits[1]));
  uint8_t p2 = SEG_FIX_POL(SEG_Encode(seg_digits[2]));
  uint8_t p3 = SEG_FIX_POL(SEG_Encode(seg_digits[3]));

  SEG_LOAD_L();
   shiftOut8_MSB(p3);
   shiftOut8_MSB(p2);
   shiftOut8_MSB(p1);
   shiftOut8_MSB(p0);
   SEG_LOAD_H();
 }

// 테스트용: 1234 표시
static void SEG_Test1234(void)
{
  seg_digits[0]=1;
  seg_digits[1]=2;
  seg_digits[2]=3;
  seg_digits[3]=4;
  SEG_Update();
}


static void SEG_ShowLocked(void)
{
  seg_digits[0]=10; seg_digits[1]=10; seg_digits[2]=10; seg_digits[3]=10; // ----
}

static void SEG_ShowPinBuf(const uint8_t *buf, uint8_t len)
{
  // 1 -> 12 -> 123 -> 1234 (왼쪽부터 채움)
  seg_digits[0]=0xFF; seg_digits[1]=0xFF; seg_digits[2]=0xFF; seg_digits[3]=0xFF;
  if(len > 4) len = 4;

    for(uint8_t i=0; i<len; i++){
      seg_digits[i] = buf[i];
    }

}

static void PIN_Reset(void)
{
  memset(pin_buf, 0, sizeof(pin_buf));
  pin_len = 0;
}

// Keypad 4x4 scan
static inline void KP_AllRows_High(void)
{
  HAL_GPIO_WritePin(KP_R1_PORT, KP_R1_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(KP_R2_PORT, KP_R2_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(KP_R3_PORT, KP_R3_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(KP_R4_PORT, KP_R4_PIN, GPIO_PIN_SET);
}

static inline void KP_SetRowLow(uint8_t r)
{
  KP_AllRows_High();
  switch(r){
    case 0: HAL_GPIO_WritePin(KP_R1_PORT, KP_R1_PIN, GPIO_PIN_RESET); break;
    case 1: HAL_GPIO_WritePin(KP_R2_PORT, KP_R2_PIN, GPIO_PIN_RESET); break;
    case 2: HAL_GPIO_WritePin(KP_R3_PORT, KP_R3_PIN, GPIO_PIN_RESET); break;
    case 3: HAL_GPIO_WritePin(KP_R4_PORT, KP_R4_PIN, GPIO_PIN_RESET); break;
  }
}

static inline bool KP_ReadCol(uint8_t c)
{
  GPIO_PinState st = GPIO_PIN_SET;
  switch(c){
    case 0: st = HAL_GPIO_ReadPin(KP_C1_PORT, KP_C1_PIN); break;
    case 1: st = HAL_GPIO_ReadPin(KP_C2_PORT, KP_C2_PIN); break;
    case 2: st = HAL_GPIO_ReadPin(KP_C3_PORT, KP_C3_PIN); break;
    case 3: st = HAL_GPIO_ReadPin(KP_C4_PORT, KP_C4_PIN); break;
  }
  return (st == GPIO_PIN_RESET); // 눌림이면 true
}

// 키맵(일반 4x4)
// [1][2][3][A]
// [4][5][6][B]
// [7][8][9][C]
// [*][0][#][D]
static const uint8_t KEYMAP[4][4] = {
  { '1','2','3','A' },
  { '4','5','6','B' },
  { '7','8','9','C' },
  { '*','0','#','D' }
};

// 디바운스 포함: "새로 눌린 키"만 리턴, 없으면 0xFF
static uint8_t Keypad_GetKeyEvent(void)
{
  // 너무 자주 스캔하면 튄다 → 10ms 간격
  if(HAL_GetTick() - key_last_tick < 30) return 0xFF;
  key_last_tick = HAL_GetTick();

  uint8_t key = 0xFF;

  for(uint8_t r=0;r<4;r++){
      KP_SetRowLow(r);
      // 아주 짧게 안정화
      for(volatile int d=0; d<5000; d++);

      for(uint8_t c=0;c<4;c++){
        if(KP_ReadCol(c)){
          key = KEYMAP[r][c];
          break;
        }
      }
      if(key != 0xFF) break;
    }

    KP_AllRows_High();

    // edge detect: 눌렸다가 떼는 동안 한 번만 인정
      if(key != 0xFF){
        if(last_key == 0xFF){
          last_key = key;
          return key; // 새로 눌림 이벤트
        }else{
          return 0xFF; // 계속 누르고 있는 중
        }
      }else{
        last_key = 0xFF; // 아무 키도 안 눌림(다음 누름 이벤트 허용)
        return 0xFF;
      }
    }

// PIN 입력/검증 로직
// - auth_enable == 0 : 입력 무시, ---- 표시
// - auth_enable == 1 : 숫자 입력 누적, 4자리면 비교
//   * '*' : 입력 리셋
//   * '#' : 강제 엔터(4자리 미만이면 무시)
static void Auth_Process(void)
{
  if(!auth_enable){
    // GUI 허용이 없으면 키 입력 받지 않음
	unlock_cmd = false;
    PIN_Reset();
    SEG_ShowLocked();
    SEG_Update();
    return;
  }
  if(fb_state != FB_NONE){
      uint32_t now = HAL_GetTick();

      if(fb_state == FB_ERR){
        // 틀림: ---- 고정
        SEG_ShowLocked();
        SEG_Update();
      }else if(fb_state == FB_OK){
        // 맞음: 1234 띠리링으로 깜빡
        if(now >= fb_next_toggle){
          fb_next_toggle = now + OK_BLINK_MS;
          fb_visible = !fb_visible;
        }

        if(fb_visible){
          SEG_ShowPinBuf(pin_buf, pin_len);  // 1234 그대로
        }else{
          // blank
          seg_digits[0]=0xFF; seg_digits[1]=0xFF; seg_digits[2]=0xFF; seg_digits[3]=0xFF;
        }
        SEG_Update();
      }

      // 시간 끝나면 리셋 후 정상 입력으로 복귀
      if(now >= fb_until){
        fb_state = FB_NONE;
        PIN_Reset();
      }
      return;
    }

  // 허용 상태면 현재 입력 표시
  SEG_ShowPinBuf(pin_buf, pin_len);
  SEG_Update();

    uint8_t k = Keypad_GetKeyEvent();
    if(k == 0xFF) return;
    // 숫자 키면 "삑"
    if(k >= '0' && k <= '9'){
      if(!buz_playing){
    	  Buzzer_Play(BUZ_KEY, BUZ_KEY_LEN);
    }
    }
    if(k >= '0' && k <= '9'){
      if(pin_len < PIN_LEN){
        pin_buf[pin_len] = (uint8_t)(k - '0');
        pin_len++;
      }

      SEG_ShowPinBuf(pin_buf, pin_len);
      SEG_Update();

      // 4자리 다 찼으면 자동 비교
          if(pin_len == PIN_LEN){
            if(memcmp(pin_buf, PIN_CODE, PIN_LEN) == 0){
              // PIN OK → unlock_cmd 발생 (상태머신이 unlock 처리)
              unlock_cmd = true;
              Buzzer_Play(BUZ_OK, BUZ_OK_LEN);
              fb_state = FB_OK;
              fb_visible = true;
              fb_until = HAL_GetTick() + PIN_OK_MS;
              fb_next_toggle = HAL_GetTick() + OK_BLINK_MS;
            }else{
              // PIN NG → 잠깐 표시 유지 후 리셋 (여기서는 즉시 리셋)
            	Buzzer_Play(BUZ_ERR, BUZ_ERR_LEN);
            	fb_state = FB_ERR;
            	 fb_until = HAL_GetTick() + PIN_ERR_MS;
            }
          }
        }
        else if(k == '*'){
          PIN_Reset();
          SEG_ShowPinBuf(pin_buf, pin_len);
          SEG_Update();
        }
        else if(k == '#'){
            if(pin_len == PIN_LEN){
              if(memcmp(pin_buf, PIN_CODE, PIN_LEN) == 0){
                unlock_cmd = true;

                fb_state = FB_OK;
                fb_visible = true;
                fb_until = HAL_GetTick() + PIN_OK_MS;
                fb_next_toggle = HAL_GetTick() + OK_BLINK_MS;

             }else{
                fb_state = FB_ERR;
                fb_until = HAL_GetTick() + PIN_ERR_MS;
            }
          }
        }
    // A/B/C/D는 지금은 미사용
    }

// 송신 함수
static void UART_SendFrame(uint8_t dest_addr, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t buf[1 + 1 + 1 + 1 + 255 + 2 + 1];
    uint16_t i = 0;

    buf[i++] = SOF;
    buf[i++] = dest_addr;
    buf[i++] = cmd;
    buf[i++] = len;

    for(uint8_t k=0; k<len; k++) buf[i++] = data[k];

    buf[i++] = 0x00; // CRC L
    buf[i++] = 0x00; // CRC H
    buf[i++] = EOF_FLAG;

    HAL_UART_Transmit(&huart1, buf, i, 100);
}

static void TX_PWChangeRsp(uint8_t status)
{
  UART_SendFrame(MAIN_ADDR, CMD_PW_CHANGE_RSP, &status, 1);
}

static bool IsValidPin4(const uint8_t *d)
{
  for(int i=0;i<4;i++){
    if(d[i] > 9) return false;
  }
  return true;
}

// 프레임 수신 완료 처리 함수
static void OnFrame(uint8_t addr, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    // 목적지가 나(MY_ADDR)인 프레임만 처리
    if(addr != MY_ADDR) return;

    rx_frame_event = true;

    if(cmd == CMD_CONN_ACK && len == 1 && data[0] == MAIN_ADDR){
        is_connected = true;
        conn_fail_cnt = 0;
        return;
    }

    if(cmd == CMD_HEARTBEAT && len == 1){
    //	pending_hb_reply = true;
        return;
    }

    if(cmd == CMD_CTRL_CMD && len == 1){

        switch(data[0])
        {
        case 0x00: // CMD_LOCK_FORCE
            auth_enable = false;
            unlock_cmd  = false;
            force_unlock_cmd = false;
            PIN_Reset();
            fb_state = FB_NONE;

            state = STATE_LOCKED;
            Solenoid_Lock();
            pending_status_refresh = true;
            break;

        case 0x01: // CMD_ENABLE_INPUT  -> WAIT_PW
            // 물리적으로는 잠금 유지 (솔레노이드 잠긴 채), 입력만 허용
        	if(state != STATE_LOCKED){
        	        // 잠김 상태 아니면 무시 (또는 GUI에 현재 상태만 갱신)
        	        pending_status_refresh = true;
        	        break;
        	    }
        	        auth_enable = true;
        	        pending_status_refresh = true;
            // state는 LOCKED를 유지해야 "WAIT_PW"로 계산됨
        	 	unlock_cmd = false;
                force_unlock_cmd = false;
                PIN_Reset();
                fb_state = FB_NONE;

            pending_status_refresh = true;
            break;

        case 0x02: // CMD_UNLOCK_FORCE -> 관리자 강제 OPEN
            // 비번 과정 스킵하고 열기 트리거
            force_unlock_cmd = true;// 메인 루프에서 안전하게 state 전이
            pending_status_refresh = true;
            break;
        }
        return;
    }

    // 비밀번호 변경
    if(cmd == CMD_PW_CHANGE)
       {
    		uint8_t st = 0x01; // FAIL 기본
    		 uint8_t newpin[4];

    		 if(state == STATE_LOCKED)
    		    {
    			 	 if(DecodePin4(data, len, newpin))
    			        {
    			            memcpy(PIN_CODE, newpin, 4);

    		            // 입력중이던 상태 정리
    		            unlock_cmd = false;
    		            PIN_Reset();
    		            fb_state = FB_NONE;

    		            st = 0x00; // SUCCESS
    		        }
    		    }

    		  // ISR에서는 TX 금지 -> pending만 세팅
    		    pending_pw_status = st;
    		    pending_pw_rsp = true;
                   return;
               }
}

// UART RX 인터럽트 (HAL 콜백)
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	last_rx_byte_tick = HAL_GetTick();

    if(huart->Instance != USART1) return;

    uint8_t b = rx_byte;

    switch(rx_state)
    {
    case RX_WAIT_SOF:
        if(b == SOF) rx_state = RX_ADDR;
        break;

    case RX_ADDR:
        rx_addr = b;
        rx_state = RX_CMD;
        break;

    case RX_CMD:
        rx_cmd = b;
        rx_state = RX_LEN;
        break;

    case RX_LEN:
        rx_len = b;
        rx_idx = 0;

        if(rx_len > sizeof(rx_data)){
               rx_state = RX_WAIT_SOF;
               break;
           }

        if(rx_len == 0) rx_state = RX_CRC1;
        else rx_state = RX_DATA;
        break;

    case RX_DATA:
    	if(rx_idx < sizeof(rx_data)){
    	        rx_data[rx_idx++] = b;
    	}else{
    	      rx_state = RX_WAIT_SOF;
    	      break;
    	}
    	if(rx_idx >= rx_len) rx_state = RX_CRC1;
    	break;

    case RX_CRC1:
        rx_state = RX_CRC2; // CRC 무시
        break;

    case RX_CRC2:
        rx_state = RX_WAIT_EOF;
        break;

    case RX_WAIT_EOF:
        if(b == EOF_FLAG){
            OnFrame(rx_addr, rx_cmd, rx_data, rx_len);
        }
        rx_state = RX_WAIT_SOF;
        break;
    }

    // 다음 1바이트 계속 수신
    HAL_UART_Receive_IT(&huart1, (uint8_t*)&rx_byte, 1);
    uart_rx_started = true;

}

// error callback
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance != USART1) return;

    // 에러 상황에서 수신이 멈출 수 있으니 파서/상태 리셋 권장
    rx_state = RX_WAIT_SOF;

    // 오버런 플래그 클리어 (가장 흔함)
    __HAL_UART_CLEAR_OREFLAG(huart);

    // 필요하면 FE/NE/PE도 클리어 (칩/HAL 버전에 따라 매크로가 없을 수 있음)
    // __HAL_UART_CLEAR_FEFLAG(huart);
    // __HAL_UART_CLEAR_NEFLAG(huart);
    // __HAL_UART_CLEAR_PEFLAG(huart);

    // 수신 재시작
    HAL_UART_Receive_IT(&huart1, (uint8_t*)&rx_byte, 1);
}


// ====== 센서/상태 송신 도우미 ======

// 0x41 잠금상태 전송 (0=잠김, 1=열림)
static void TX_LockState(uint8_t lock_state)
{
    uint8_t d = lock_state;
    UART_SendFrame(MAIN_ADDR, CMD_LOCKSTATE, &d, 1);
}

// 0x42 IR 상태 전송 (0=있음, 1=없음)
static void TX_IRState(uint8_t ir_state)
{
    uint8_t d = ir_state;
    UART_SendFrame(MAIN_ADDR, CMD_IRSTATE, &d, 1);
}

// 0x40 무게 전송 (g 단위, 0~5000), 2바이트 Big-endian
static void TX_Weight_g(uint16_t w_g)
{
    uint8_t d[2];
    d[0] = (uint8_t)((w_g >> 8) & 0xFF); // MSB
    d[1] = (uint8_t)( w_g       & 0xFF); // LSB
    UART_SendFrame(MAIN_ADDR, CMD_WEIGHT, d, 2);
}

static int32_t HX711_ReadGram(void)
{
    int32_t raw = HX711_ReadAverage(WEIGHT_AVG_CNT);
    if(raw == 0x7FFFFFFF) return 0;

    int32_t diff = raw - hx_offset;
    float g = (float)diff / hx_scale;

    #if CAL_MODE
        if(g < 0) g = 0;
        if(g > 20000) g = 20000;
    #else
        if(g < 0) g = 0;
        if(g < ZERO_BAND_G) g = 0;
        if(g > 5000) g = 5000;
    #endif

    return (int32_t)(g + 0.5f);
}

static int32_t HX711_ReadGram_KeepLast(void)
{
    static int32_t last = 0;

    int32_t raw  = HX711_ReadAverage(WEIGHT_AVG_CNT);
    if(raw == 0x7FFFFFFF) return last;
    int32_t diff = raw - hx_offset;
    float g = (float)diff / hx_scale;

    if(g < -100 || g > 6000) return last;

    if(g < 0) g = 0;
    if(g < ZERO_BAND_G) g = 0;
    if(g > 5000) g = 5000;

    last = (int32_t)(g + 0.5f);
    return last;
}

// GUI에 보낼 잠금상태를 3단계로 계산
static uint8_t GetGuiLockState(void)
{
    // 1. 완전 잠금 (허용 버튼 전)
    if(state == STATE_LOCKED && !auth_enable){
        return GUI_LOCK_LOCK;
    }

    // 2. 허용 버튼 받아서 비번 입력
    if(state == STATE_LOCKED && auth_enable){
        return GUI_LOCK_WAIT_PW;
    }

    // 3. 그 외 (실제로 열려서 반출/반납/계산 단계 포함) = Unlock 상태로 GUI 표기
    //    (STATE_UNLOCKED, WAIT_TAKE, WAIT_RETURN, CALC_WEIGHT 모두 포함)
    return GUI_LOCK_UNLOCK;
}


static bool DecodePin4(const uint8_t *in, uint8_t len, uint8_t out4[4])
{
    if(len != 4) return false;

    for(int i=0;i<4;i++){
        uint8_t b = in[i];

        if(b <= 9){
            out4[i] = b;                 // 0~9 숫자형
        }else if(b >= '0' && b <= '9'){
            out4[i] = (uint8_t)(b - '0'); // ASCII '0'~'9'
        }else{
            return false;
        }
    }
    return true;
}

// === BUZZER GPIO ===
static inline void Buzzer_On(void){
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}
static inline void Buzzer_Off(void){
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

// 패턴 재생 시작
static void Buzzer_Play(const buz_step_t *pat, uint8_t pat_len)
{
  if(pat == NULL || pat_len == 0) return;

  buz_pat = pat;
  buz_pat_len = pat_len;
  buz_i = 0;
  buz_rep_left = pat[0].repeat;
  buz_playing = true;

  // 첫 스텝 ON부터 시작
  buz_is_on = true;
  Buzzer_On();
  buz_next_tick = HAL_GetTick() + pat[0].on_ms;
}

// 패턴 즉시 중지
static void Buzzer_Stop(void)
{
  buz_playing = false;
  buz_is_on = false;
  Buzzer_Off();
}

// 메인루프에서 주기적으로 호출해야 함
static void Buzzer_Update(void)
{
  if(!buz_playing) return;

  uint32_t now = HAL_GetTick();
  if((int32_t)(now - buz_next_tick) < 0) return;

  const buz_step_t *st = &buz_pat[buz_i];

  if(buz_is_on){
    // ON 끝 -> OFF로
    buz_is_on = false;
    Buzzer_Off();
    buz_next_tick = now + st->off_ms;
  }else{
    // OFF 끝 -> 반복/다음 스텝/끝
    if(buz_rep_left > 1){
      buz_rep_left--;
      buz_is_on = true;
      Buzzer_On();
      buz_next_tick = now + st->on_ms;
    }else{
      // 현재 스텝 반복 끝 -> 다음 스텝
      buz_i++;
      if(buz_i >= buz_pat_len){
        // 패턴 끝
        Buzzer_Stop();
        return;
      }
      buz_rep_left = buz_pat[buz_i].repeat;

      buz_is_on = true;
      Buzzer_On();
      buz_next_tick = now + buz_pat[buz_i].on_ms;
    }
  }
}

const buz_step_t BUZ_KEY[] = { {30, 0, 1} };
const uint8_t BUZ_KEY_LEN = sizeof(BUZ_KEY)/sizeof(BUZ_KEY[0]);

const buz_step_t BUZ_OK[] = { {250, 0, 1} };
const uint8_t BUZ_OK_LEN = sizeof(BUZ_OK)/sizeof(BUZ_OK[0]);

const buz_step_t BUZ_ERR[] = {
  {80, 60, 4},
  {300, 0, 1}
};
const uint8_t BUZ_ERR_LEN = sizeof(BUZ_ERR)/sizeof(BUZ_ERR[0]);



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
  MX_USART1_UART_Init();
  HAL_UART_Receive_IT(&huart1, (uint8_t*)&rx_byte, 1);
  /* USER CODE BEGIN 2 */

  	KP_AllRows_High();
    SEG_ShowLocked();
    Solenoid_Lock();

    gui_lock_prev = 0xFF;
    TX_LockState(GetGuiLockState());

    // HX711 영점/스케일 초기값
    HAL_Delay(3000);
    hx_offset = HX711_ReadAverage(200);
    if(hx_offset == 0x7FFFFFFF) hx_offset = 0;
    hx_scale = 348.0f;

    // ====== 통신 타이머 초기화 ======
    uint32_t now0 = HAL_GetTick();
    last_rx_tick = now0;
    conn_tick    = now0;
    hb_tick      = now0;
    conn_fail_cnt = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
	  //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10, GPIO_PIN_SET);

	  // ===== 송신 처리 =====
	  if(pending_hb_reply){
	      pending_hb_reply = false;
	      uint8_t d = 0x00;
	      UART_SendFrame(MAIN_ADDR, CMD_HEARTBEAT, &d, 1);
	  }

	  // PW_CHANGE 응답은 메인루프에서 송신
	  if(pending_pw_rsp){
	      pending_pw_rsp = false;
	      TX_PWChangeRsp(pending_pw_status);
	  }

	  // (A) 수신 프레임 이벤트 처리: 마지막 수신 시간 갱신
	  uint32_t now = HAL_GetTick();
	  if(rx_frame_event){
	      rx_frame_event = false;
	      last_rx_tick = now;
	  }

	  // (B) 연결 절차: CONN_REQ (1초 주기, 3회 실패 시 DISCONNECTED 판정)
	  if(!is_connected){
	      if(now - conn_tick >= 1000){
	          conn_tick = now;

	          // 표: DATA = STM 자신의 ADDR
	          uint8_t d = MY_ADDR;
	          UART_SendFrame(MAIN_ADDR, CMD_CONN_REQ, &d, 1);

	          // 연속 실패 카운트 (ACK 오기 전까지 증가)
	          if(conn_fail_cnt < 3) conn_fail_cnt++;

	          // 3회 연속 실패 -> DISCONNECTED 판정 (표 규칙)
	          if(conn_fail_cnt >= 3){
	              // 연결 안 됨 상태 유지 + (선택) 기능 제한
	              // 통신 관점에서만 최소 조치: 인증 off
	              auth_enable = false;
	              unlock_cmd = false;
	              PIN_Reset();
	              fb_state = FB_NONE;

	              // 계속 재시도하고 싶으면 conn_fail_cnt를 0으로 되돌려 반복 시도
	              conn_fail_cnt = 0;
	          }
	      }
	  }
	  else
	  {
	      conn_fail_cnt = 0;

	      // (C) HEARTBEAT 3초 주기 송신
	      if(now - hb_tick >= 3000){
	          hb_tick = now;
	          uint8_t d = 0x00;
	          UART_SendFrame(MAIN_ADDR, CMD_HEARTBEAT, &d, 1);
	      }

	      // (D) 끊김 판정: 마지막 수신 이후 9초 이상이면 DISCONNECTED
	      uint32_t alive_tick = last_rx_tick;
	      if(last_rx_byte_tick > alive_tick) alive_tick = last_rx_byte_tick;

	      if(now - alive_tick >= 9000){
	          is_connected = false;

	          // 끊기면 인증/트리거 정리
	          auth_enable = false;
	          unlock_cmd = false;
	          PIN_Reset();
	          fb_state = FB_NONE;

	          // 재연결 준비
	          conn_tick = now;
	          hb_tick = now;
	          conn_fail_cnt = 0;
	      }
	  }

	  // 키패드 입력/표시/비번검증 → unlock_cmd를 세팅하는 역할
	  Auth_Process();
	  ir_curr = IR_IsDetected();

	  // IR 상태 변경 시 0x42 전송
	  static bool ir_prev_local = false;   // 함수 밖 전역으로 두려면 PV에 둬도 됨
	  if(ir_curr != ir_prev_local){
	      // 표: 0=있음, 1=없음 (가정: 감지되면 '있음')
	      TX_IRState(ir_curr ? 0 : 1);
	      ir_prev_local = ir_curr;
	  }


	  // 무게 주기 전송(현재 무게), 200ms
	  static uint32_t w_tick = 0;
	  static uint16_t w_prev = 0xFFFF;   // 이전 전송값(처음엔 무조건 전송)
	  const uint16_t W_SEND_PERIOD_MS = 200;  // 5Hz
	  const uint16_t W_DELTA_TH = 1;          // 5g 이상 변할 때만 전송(스팸 방지)

	  if(is_connected && (now - w_tick >= W_SEND_PERIOD_MS))
	  {
	      w_tick = now;

	      // 상태 제한 걸고 싶으면 여기서 조건 추가 가능
	      // 예) 문 열려있을 때만 보내고 싶다: if(state != STATE_LOCKED) { ... }
	      // 예) 항상 현재무게 보내고 싶다: 그냥 그대로 둬

	      uint16_t g = (uint16_t)HX711_ReadGram_KeepLast();

	      // 변화가 거의 없으면 전송 안 함 (GUI/통신 부담 줄이기)
	      if(w_prev == 0xFFFF){
	          TX_Weight_g(g);
	          w_prev = g;
	      }else{
	          uint16_t diff = (g > w_prev) ? (g - w_prev) : (w_prev - g);
	          if(diff >= W_DELTA_TH){
	              TX_Weight_g(g);
	              w_prev = g;
	          }
	      }
	  }

	  switch(state)
	  {
	  case STATE_LOCKED: // 기본 잠금 상태
		  // ir_event = false; // 남아 있는 이벤트 제거해줌
		  Solenoid_Lock();
	  	// 관리자 강제 언락 우선 처리
	  	if(force_unlock_cmd){
	  	        weight_before = HX711_ReadGram();
	  	        state = STATE_UNLOCKED;
	  	        force_unlock_cmd = false;
	  	        unlock_cmd = false;
	  	        break;
	  	    }

		  if(unlock_cmd)
	  	  {
	  		  	 weight_before = HX711_ReadGram(); // 기준 무게 (처음에 물건이 모두 올라가있는 상태)
	  		  	 state = STATE_UNLOCKED;
	  		  	// 한번 열었으면 unlock_cmd는 내려줘야 계속 열림 반복 안 함
	  		  	 unlock_cmd = false;
	  		  	 break;
	  	  } break;
	  case STATE_UNLOCKED: //잠금 해제됨 -> 반출 대기
		  Solenoid_Unlock();
		  ir_on_latched = false;
		  ir_on_tick = 0;
		  ir_off_tick = 0;
		  state = STATE_WAIT_TAKE;
		  break;
	  case STATE_WAIT_TAKE: // 물자 반출 감지 대기
		  if(ir_curr){ // 감지됨
		      if(!ir_on_latched){
		        ir_on_latched = true;
		        ir_on_tick = HAL_GetTick();
		      }else{
		        if(HAL_GetTick() - ir_on_tick >= 30){ // 30ms
		          ir_off_tick = 0;      // return 타이머 초기화
		          state = STATE_WAIT_RETURN;
		        }
		      }
		    }else{
		      ir_on_latched = false; // 감지 풀리면 다시 대기
		    }break;
	  case STATE_WAIT_RETURN: // 문 닫힘/보급 종료 대기
		  if(!ir_curr){ // 미감지 상태
		      if(ir_off_tick == 0) ir_off_tick = HAL_GetTick();
		      if(HAL_GetTick() - ir_off_tick >= 500){ // 0.5초
		        ir_off_tick = 0;
		        state = STATE_CALC_WEIGHT;
		      }
		    }else{
		      ir_off_tick = 0; // 다시 감지되면 타이머 리셋
		    }
		  break;
	  case STATE_CALC_WEIGHT: // 무게 계산
		  Solenoid_Lock();
		  weight_after = HX711_ReadGram();
		  weight_diff  = weight_before - weight_after;

		  auth_enable = false;    // 키패드 입력 차단
		  unlock_cmd = false;     // unlock 명령 제거
		  PIN_Reset();            // PIN 입력 버퍼 초기화
		  fb_state = FB_NONE;

		  state = STATE_LOCKED; //다시 기본 상태인 잠금 상태로 복귀
		  break;
	  default:
		  state = STATE_LOCKED;
		  break;
	  }

	  if(pending_status_refresh){
		      pending_status_refresh = false;
		      gui_lock_prev = 0xFF;     // 다음 비교에서 무조건 전송되게 강제
		  }

		  // 잠금상태 변경 시 0x41 전송
		  uint8_t gui_lock_now = GetGuiLockState();

		  if(gui_lock_now != gui_lock_prev){
		      TX_LockState(gui_lock_now);
		      gui_lock_prev = gui_lock_now;
		  }
		  Buzzer_Update();
	  HAL_Delay(1);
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
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, SCK_Pin|SOL_CTRL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10
                          |GPIO_PIN_3|LOAD_Pin|GPIO_PIN_5|BUZZER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : IR_IN_Pin */
  GPIO_InitStruct.Pin = IR_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IR_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DT_Pin */
  GPIO_InitStruct.Pin = DT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SCK_Pin SOL_CTRL_Pin */
  GPIO_InitStruct.Pin = SCK_Pin|SOL_CTRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 PB10
                           BUZZER_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10
                          |BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 LOAD_Pin PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|LOAD_Pin|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);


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
