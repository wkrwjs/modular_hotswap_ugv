import cv2
import asyncio
import json
import serial
import struct
import os
import time
import uvicorn
import smbus2
import numpy as np
import threading
from contextlib import asynccontextmanager
from fastapi import FastAPI, WebSocket, Request
from fastapi.responses import StreamingResponse, HTMLResponse
from fastapi.templating import Jinja2Templates
from fastapi.middleware.cors import CORSMiddleware
from ultralytics import YOLO

# ========================================================
# 통신 프로토콜 상수 정의 [cite: 1, 2]
# ========================================================
SOF = 0x7E
EOF = 0x7E
ADDR_MAIN   = 0xF0  # Jetson Main
ADDR_RECON  = 0x01  # 정찰 모듈
ADDR_FIRE   = 0x02  # 사격 모듈
ADDR_SUPPLY = 0x03  # 보급 모듈

CONFIG_FILE = "calibration_config.json"

# 기본 설정값
DEFAULT_CONFIG = {
    "pan_center": 90,
    "tilt_center": 90,
    "pan_range": 96.0,
    "tilt_range": 64.0
}

# ========================================================
# 카메라 제어 초기 상태 설정 (프로그램 시작 시 적용)
# ========================================================
CAMERA_INITIAL_FOCUS = 2050 #1950      # 초기 포커스 값 (0 ~ 2100)
CAMERA_INITIAL_ZOOM = 1600 #1800       # 초기 줌 값 (0 ~ 2100)
CAMERA_INITIAL_MODE = 1       # 초기 모드 (0: Fixed, 1: Adjust)
# ========================================================
# 참고:
# - FOCUS/ZOOM 범위: 0 (최소) ~ 2100 (최대)
# - MODE: 0 = Fixed (고정), 1 = Adjust (조정 가능)
# - 예시: CAMERA_INITIAL_FOCUS = 1050  # 중간 포커스
# ========================================================

# 설정 불러오기
def load_config():
    if not os.path.exists(CONFIG_FILE):
        return DEFAULT_CONFIG.copy()
    try:
        with open(CONFIG_FILE, "r") as f:
            return json.load(f)
    except:
        return DEFAULT_CONFIG.copy()

# 설정 저장하기
def save_config(config_data):
    try:
        with open(CONFIG_FILE, "w") as f:
            json.dump(config_data, f, indent=4)
    except Exception as e:
        print(f"⚠️ 설정 저장 실패: {e}")

# 전역 변수
camera = None
ser = None
ser_esp32 = None  # [추가] ESP32 차량 구동부 시리얼
mpu6050 = None  # MPU6050 센서
connected_module = None  # 현재 연결된 모듈 ID (0x01, 0x02, 0x03)
is_stm32_connected = False
websocket_clients = []  # 연결된 WebSocket 클라이언트 리스트
last_heartbeat_time = None  # 마지막 하트비트 수신 시간 (초 단위, None=미연결)
should_clear_serial_buffer = False  # 시리얼 버퍼 클리어 플래그

# [추가] 차량 제어 설정
ESP32_PORT = '/dev/ttyACM0'  # ESP32 포트 (환경에 맞게 수정)
ESP32_BAUD = 115200
MAX_VEHICLE_SPEED = 100  # 전진/후진 최대 속도
TURN_VEHICLE_SPEED = 90  # 회전 속도

# AI 인식 관련 변수
global_frame = None  # 현재 프레임 캐싱
last_detections = []  # 마지막 검출 결과 캐싱
ai_detection_enabled = True  # AI 인식 기능 활성화 여부

# HSV 범위 조정용 (피아식별)
hsv_blue_lower = [100, 100, 80]
hsv_blue_upper = [130, 255, 255]
hsv_yellow_lower = [19, 227, 139]
hsv_yellow_upper = [31, 255, 255]

# ========================================================
# Focuser 모터 제어 클래스 (포커스/줌)
# ========================================================
class Focuser:
    bus = None
    CHIP_I2C_ADDR = 0x0C
    BUSY_REG_ADDR = 0x04
    OPT_FOCUS = 0x1001
    OPT_ZOOM  = 0x1002
    OPT_MODE  = 0x1006
    
    opts = {
        OPT_FOCUS : { "REG_ADDR": 0x01, "MIN_VALUE": 0, "MAX_VALUE": 2100, "RESET_ADDR": 0x0B },
        OPT_ZOOM  : { "REG_ADDR": 0x00, "MIN_VALUE": 0, "MAX_VALUE": 2100, "RESET_ADDR": 0x0A },
        OPT_MODE  : { "REG_ADDR": 0x30, "MIN_VALUE": 0x00, "MAX_VALUE": 0x01, "RESET_ADDR": None }
    }

    def __init__(self, bus_num):
        try:
            self.bus = smbus2.SMBus(bus_num)
            print(f"✅ Focuser I2C 버스 {bus_num} 연결 성공")
        except Exception as e:
            print(f"⚠️ Focuser I2C 연결 실패: {e}")
            self.bus = None

    def read(self, chip_addr, reg_addr):
        if not self.bus: return 0
        try:
            value = self.bus.read_word_data(chip_addr, reg_addr)
            # 바이트 스왑 (I2C word data 엔디안 변환)
            value = ((value & 0x00FF) << 8) | ((value & 0xFF00) >> 8)
            return value
        except: return 0

    def write(self, chip_addr, reg_addr, value):
        if not self.bus: return
        try:
            # 음수 방지
            if value < 0: value = 0
            # 바이트 스왑 (I2C word data 엔디안 변환)
            value = ((value & 0x00FF) << 8) | ((value & 0xFF00) >> 8)
            self.bus.write_word_data(chip_addr, reg_addr, value)
        except: pass

    def isBusy(self):
        return self.read(self.CHIP_I2C_ADDR, self.BUSY_REG_ADDR) != 0

    def waitingForFree(self):
        # 모터가 움직이는 동안 대기 (타임아웃 안전장치)
        count = 0
        while self.isBusy() and count < 200:
            count += 1
            time.sleep(0.005)

    def reset(self, opt):
        self.waitingForFree()
        info = self.opts.get(opt)
        if not info: return
        self.write(self.CHIP_I2C_ADDR, info["RESET_ADDR"], 0x0000)
        self.waitingForFree()
        self.set(opt, 0)

    def get(self, opt):
        self.waitingForFree()
        info = self.opts.get(opt)
        if not info: return 0
        return self.read(self.CHIP_I2C_ADDR, info["REG_ADDR"])

    def set(self, opt, value):
        self.waitingForFree()
        info = self.opts.get(opt)
        if not info: return
        if value > info["MAX_VALUE"]: value = info["MAX_VALUE"]
        elif value < info["MIN_VALUE"]: value = info["MIN_VALUE"]
        self.write(self.CHIP_I2C_ADDR, info["REG_ADDR"], value)
        self.waitingForFree()

# YOLO 모델 로드 (전역에서 직접 로드 - vision_main_v14.py 방식)
print("🤖 [INIT] YOLO 모델 로드 시작...")
try:
    yolo_model = YOLO("yolov8n.pt")
    print("✅ YOLO 모델 로드 완료")
except Exception as e:
    print(f"⚠️ YOLO 모델 로드 실패: {e}")
    yolo_model = None

# 포커스/줌 제어 관련 변수
I2C_BUS_NUM = 7
ptz = Focuser(I2C_BUS_NUM)
is_autofocusing = False
current_focus_val = 0
current_zoom_val = 0
use_full_roi = True  # 전체 화면 사용 여부
autofocus_state = "Ready"

# 모터 초기화 (상단 설정값으로 초기 상태 지정)
if ptz.bus:
    print("🚀 Focuser 모터 초기화...")
    # 먼저 모드 설정
    ptz.set(Focuser.OPT_MODE, CAMERA_INITIAL_MODE)
    time.sleep(0.3)
    
    # 초기값이 0이 아니면 바로 이동 (reset 불필요)
    # 초기값이 0이면 reset 사용
    if CAMERA_INITIAL_FOCUS == 0 and CAMERA_INITIAL_ZOOM == 0:
        print("  → 0위치로 리셋...")
        ptz.reset(Focuser.OPT_FOCUS)
        ptz.reset(Focuser.OPT_ZOOM)
        time.sleep(1.5)
        current_focus_val = 0
        current_zoom_val = 0
    else:
        print(f"  → 목표 위치로 이동 (Focus: {CAMERA_INITIAL_FOCUS}, Zoom: {CAMERA_INITIAL_ZOOM})")
        ptz.set(Focuser.OPT_FOCUS, CAMERA_INITIAL_FOCUS)
        time.sleep(0.5)
        ptz.set(Focuser.OPT_ZOOM, CAMERA_INITIAL_ZOOM)
        time.sleep(0.5)
        current_focus_val = CAMERA_INITIAL_FOCUS
        current_zoom_val = CAMERA_INITIAL_ZOOM
    
    print(f"✅ Focuser 초기화 완료 (Focus: {current_focus_val}, Zoom: {current_zoom_val}, Mode: {CAMERA_INITIAL_MODE})")
    time.sleep(0.5)

# 센서 데이터 상태 (전역)
sensor_data = {
    "gas": 0,           # 정찰: 가스 센서 (ppm)
    "dist": 0.0,        # 정찰: 거리 센서 (cm)
    "temp": 0.0,        # 정찰: 온도 (°C)
    "humi": 0.0,        # 정찰: 습도 (%)
    "press": 0.0,       # 정찰: 기압 (hPa)
    "thermal": None,    # 정찰: 열화상 데이터 (768개 픽셀)
    "weight": 0,        # 보급: 무게
    "lock_state": 0,    # 보급: 잠금상태 (0:Lock, 1:Unlock)
    "ir_state": 0,      # 보급: 물품감지
    "pan_angle": 90,    # 사격: 현재 Pan
    "tilt_angle": 90,   # 사격: 현재 Tilt
    "accel_x": 0.0,     # 가속도 X (g)
    "accel_y": 0.0,     # 가속도 Y (g)
    "accel_z": 0.0,     # 가속도 Z (g)
    "gyro_x": 0.0,      # 자이로 X (°/s)
    "gyro_y": 0.0,      # 자이로 Y (°/s)
    "gyro_z": 0.0       # 자이로 Z (°/s)
}

# ========================================================
# MPU6050 센서 클래스
# ========================================================
class MPU6050:
    def __init__(self, bus_num=1, address=0x68):
        self.bus = smbus2.SMBus(bus_num)
        self.address = address
        
        try:
            # Who Am I 확인
            who_am_i = self.bus.read_byte_data(self.address, 0x75)
            if who_am_i != 0x68:
                print(f"⚠️ MPU6050 ID 불일치: {hex(who_am_i)}")
            
            # Power Management: 슬립 모드 해제
            self.bus.write_byte_data(self.address, 0x6B, 0x00)
            
            # 가속도계 설정 (±2g)
            self.bus.write_byte_data(self.address, 0x1C, 0x00)
            
            # 자이로스코프 설정 (±250 °/s)
            self.bus.write_byte_data(self.address, 0x1B, 0x00)
            
            print("✅ MPU6050 초기화 완료")
        except Exception as e:
            print(f"⚠️ MPU6050 초기화 실패: {e}")
            raise

    def read_raw_data(self, addr):
        high = self.bus.read_byte_data(self.address, addr)
        low = self.bus.read_byte_data(self.address, addr + 1)
        value = (high << 8) + low
        if value > 32768:
            value = value - 65536
        return value

    def get_motion_data(self):
        # 가속도 (LSB Sensitivity: 16384 LSB/g)
        acc_x = self.read_raw_data(0x3B) / 16384.0
        acc_y = self.read_raw_data(0x3D) / 16384.0
        acc_z = self.read_raw_data(0x3F) / 16384.0
        
        # 자이로 (LSB Sensitivity: 131 LSB/°/s)
        gyro_x = self.read_raw_data(0x43) / 131.0
        gyro_y = self.read_raw_data(0x45) / 131.0
        gyro_z = self.read_raw_data(0x47) / 131.0
        
        return {
            'accel': (acc_x, acc_y, acc_z),
            'gyro': (gyro_x, gyro_y, gyro_z)
        }

# ========================================================
# 오토포커스 알고리즘
# ========================================================
def calculate_sharpness(frame, full_roi=True):
    """프레임의 선명도 계산 (라플라시안 분산)"""
    if frame is None: return 0
    
    if full_roi:
        # 전체 화면 (속도를 위해 리사이즈)
        small = cv2.resize(frame, (320, 180))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    else:
        # 중앙 ROI (25%)
        h, w = frame.shape[:2]
        roi = frame[h//4:h*3//4, w//4:w*3//4]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        
    return cv2.Laplacian(gray, cv2.CV_64F).var()

def move_and_wait(target_val):
    """스마트 이동 함수: 이동 거리에 따라 대기 시간 조절"""
    global current_focus_val
    
    distance = abs(target_val - current_focus_val)
    ptz.set(Focuser.OPT_FOCUS, target_val)
    current_focus_val = target_val
    
    # 스마트 대기 시간 계산
    if distance > 500:
        sleep_time = 0.3
    elif distance > 200:
        sleep_time = 0.2
    elif distance > 50:
        sleep_time = 0.15
    else:
        sleep_time = 0.1
        
    time.sleep(sleep_time)

def run_autofocus():
    """오토포커스 실행 (별도 스레드에서 실행)"""
    global is_autofocusing, global_frame, ptz, current_focus_val, autofocus_state, use_full_roi
    if ptz.bus is None:
        print("⚠️ Focuser가 연결되지 않음")
        return
    
    print("\n⚡ [Smart AF] 오토포커스 시작")
    is_autofocusing = True
    
    # 1. 0점으로 확실하게 리셋
    autofocus_state = "Resetting..."
    ptz.set(Focuser.OPT_FOCUS, 0)
    current_focus_val = 0
    time.sleep(0.5)
    
    max_score = 0
    best_focus = 0
    
    # 2. 거친 스캔 (Coarse Scan)
    autofocus_state = "Coarse Scan..."
    scan_points = range(0, 2101, 200)
    
    for val in scan_points:
        if not is_autofocusing: return
        
        move_and_wait(val)
        score = calculate_sharpness(global_frame, use_full_roi)
        
        if score > max_score:
            max_score = score
            best_focus = val
            
    print(f"👉 1차 피크: {best_focus} (점수: {max_score:.1f})")
    
    # 3. 백래시 보정 이동
    autofocus_state = "Backlash Corr..."
    start_fine = max(0, best_focus - 300)
    end_fine = min(2100, best_focus + 300)
    correction_point = max(0, start_fine - 100)
    move_and_wait(correction_point)
    
    # 4. 정밀 스캔 (Fine Scan)
    autofocus_state = "Fine Scan..."
    max_score = 0
    real_best_focus = best_focus

    for val in range(start_fine, end_fine + 1, 30):
        if not is_autofocusing: return
        
        move_and_wait(val)
        score = calculate_sharpness(global_frame, use_full_roi)
        
        if score > max_score:
            max_score = score
            real_best_focus = val

    # 5. 최종 적용
    print(f"✅ 최종 완료: {real_best_focus} (점수: {max_score:.1f})")
    autofocus_state = "Locked"
    
    if real_best_focus < current_focus_val:
        move_and_wait(max(0, real_best_focus - 100))
        
    move_and_wait(real_best_focus)
    is_autofocusing = False

def manual_focus(step):
    """수동 포커스 조절"""
    global current_focus_val
    if ptz.bus is None: return
    target = current_focus_val + step
    target = max(0, min(2100, target))
    ptz.set(Focuser.OPT_FOCUS, target)
    current_focus_val = target

def manual_zoom(step):
    """수동 줌 조절"""
    global current_zoom_val
    if ptz.bus is None: return
    target = current_zoom_val + step
    target = max(0, min(2100, target))
    ptz.set(Focuser.OPT_ZOOM, target)
    current_zoom_val = target

# ========================================================
# 피아식별 색상 감지 (컨투어 기반)
# ========================================================
def detect_armband_color(frame, x1, y1, x2, y2):
    """
    사람 바운딩 박스에서 팔 영역의 띠 색상을 감지
    파란색 = 아군, 노란색 = 적군
    컨투어 기반으로 가로로 긴 직사각형만 인식
    """
    global hsv_blue_lower, hsv_blue_upper, hsv_yellow_lower, hsv_yellow_upper
    
    # 팔 영역 추정: 바운딩 박스 좌우 측면 중앙 부분
    h = y2 - y1
    w = x2 - x1
    
    # 좌측 팔 영역 (왼쪽 1/4, 중앙 높이의 30-60%)
    left_arm = frame[y1 + int(h*0.3):y1 + int(h*0.6), x1:x1 + int(w*0.25)]
    # 우측 팔 영역 (오른쪽 1/4, 중앙 높이의 30-60%)
    right_arm = frame[y1 + int(h*0.3):y1 + int(h*0.6), x2 - int(w*0.25):x2]
    
    def count_armband_contours(arm_region, lower_hsv, upper_hsv):
        """컨투어를 찾아서 띠 모양 중 가장 큰 것만 반환 (노이즈 제거)"""
        if arm_region.size == 0:
            return 0
            
        # BGR -> HSV 변환
        hsv = cv2.cvtColor(arm_region, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(lower_hsv), np.array(upper_hsv))
        
        # 노이즈 제거 (모폴로지 연산 강화)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))  # 커널 크기 증가
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)  # Opening으로 노이즈 제거
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # Closing으로 구멍 메우기
        
        # 컨투어 찾기
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        max_valid_area = 0
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 60:  # 최소 면적 증가로 노이즈 필터링 강화
                continue
            
            # 바운딩 박스 계산
            x, y, w, h = cv2.boundingRect(contour)
            
            # 종횡비(Aspect Ratio) 계산
            aspect_ratio = float(w) / h if h > 0 else 0
            
            # 띠 형태 조건 완화: 
            # 1) 가로로 긴 형태 (AR > 1.2) 또는
            # 2) 세로로 긴 형태 (AR < 0.8, 팔이 세로일 때) 또는
            # 3) 정사각형에 가까운 형태 (0.8 <= AR <= 1.5, 약간 변형된 경우)
            if (aspect_ratio > 1.2 or aspect_ratio < 0.8 or 
                (0.8 <= aspect_ratio <= 1.5 and area > 80)):
                # 가장 큰 유효 컨투어만 저장 (노이즈 무시)
                max_valid_area = max(max_valid_area, area)
        
        return max_valid_area
    
    # 파란색 띠 감지 (양쪽 팔 모두 검사하여 최댓값 사용)
    blue_left = count_armband_contours(left_arm, hsv_blue_lower, hsv_blue_upper)
    blue_right = count_armband_contours(right_arm, hsv_blue_lower, hsv_blue_upper)
    blue_score = max(blue_left, blue_right)
    
    # 노란색 띠 감지 (양쪽 팔 모두 검사하여 최댓값 사용)
    yellow_left = count_armband_contours(left_arm, hsv_yellow_lower, hsv_yellow_upper)
    yellow_right = count_armband_contours(right_arm, hsv_yellow_lower, hsv_yellow_upper)
    yellow_score = max(yellow_left, yellow_right)
    
    # 임계값: 최소 면적 (노이즈 방지)
    threshold = 150
    
    # 확실한 판정을 위해 점수 차이도 검증 (30% 이상 차이 필요)
    min_diff_ratio = 0.3  # 30% 이상 차이
    
    if blue_score > threshold and yellow_score > threshold:
        # 두 색상 모두 임계값 이상일 때: 점수 차이가 충분히 커야 판정
        diff = abs(blue_score - yellow_score)
        max_score = max(blue_score, yellow_score)
        
        if diff / max_score >= min_diff_ratio:
            if blue_score > yellow_score:
                return "FRIEND"  # 파란색 - 아군
            else:
                return "ENEMY"  # 노란색 - 적군
        else:
            return "UNKNOWN"  # 차이가 작아 불명확
    
    elif blue_score > threshold:
        return "FRIEND"  # 파란색만 인식
    elif yellow_score > threshold:
        return "ENEMY"  # 노란색만 인식
    else:
        return "UNKNOWN"  # 둘 다 임계값 미만

# ========================================================
# 하트비트 타임아웃 체크 태스크
# ========================================================
async def heartbeat_timeout_checker():
    """3초 이상 하트비트가 없으면 모듈 연결 해제 및 IDLE 모드 전환"""
    global connected_module, is_stm32_connected, last_heartbeat_time, should_clear_serial_buffer
    
    print("[HEARTBEAT] 타임아웃 체크 시작...")
    HEARTBEAT_TIMEOUT = 4.0  # 4초
    
    while True:
        try:
            await asyncio.sleep(1.0)  # 1초마다 체크
            
            # 모듈이 연결되어 있고 last_heartbeat_time이 유효할 때만 체크
            if connected_module and is_stm32_connected and last_heartbeat_time is not None:
                elapsed = time.time() - last_heartbeat_time
                
                # 3초 초과 시 타임아웃
                if elapsed > HEARTBEAT_TIMEOUT:
                    module_name = {0x01:"정찰", 0x02:"사격", 0x03:"보급"}.get(connected_module, "알수없음")
                    print(f"⚠️ [HEARTBEAT] 타임아웃! {module_name} 모듈 연결 해제됨 ({elapsed:.1f}초 경과)")
                    await broadcast_log(f"하트비트 타임아웃 - {module_name} 모듈 연결 해제", "ERR")
                    
                    # 모듈 연결 해제
                    connected_module = None
                    is_stm32_connected = False
                    last_heartbeat_time = None
                    
                    # [추가] 시리얼 버퍼 클리어 플래그 설정
                    should_clear_serial_buffer = True
                    print(f"🔄 [HEARTBEAT] 시리얼 버퍼 클리어 예약")
                    
                    # [추가] 웹소켓 클라이언트에게 IDLE 모드 전환 메시지 전송
                    idle_msg = json.dumps({
                        "module_id": None,
                        "data": {}
                    })
                    await broadcast_message(idle_msg)
                    await broadcast_log("대기 모드로 전환됨", "SYS")
                    
        except Exception as e:
            print(f"⚠️ [HEARTBEAT] 타임아웃 체크 오류: {e}")
            await asyncio.sleep(1)

# ========================================================
# MPU6050 데이터 수집 태스크
# ========================================================
async def mpu6050_reader_task():
    """MPU6050 센서 데이터를 주기적으로 읽어 sensor_data 업데이트"""
    global mpu6050, sensor_data
    
    if mpu6050 is None:
        return
    
    print("[MPU6050] 데이터 수집 시작...")
    
    while True:
        try:
            data = mpu6050.get_motion_data()
            
            sensor_data["accel_x"] = round(data['accel'][0], 2)
            sensor_data["accel_y"] = round(data['accel'][1], 2)
            sensor_data["accel_z"] = round(data['accel'][2], 2)
            sensor_data["gyro_x"] = round(data['gyro'][0], 2)
            sensor_data["gyro_y"] = round(data['gyro'][1], 2)
            sensor_data["gyro_z"] = round(data['gyro'][2], 2)
            
            await asyncio.sleep(0.1)  # 10Hz
            
        except Exception as e:
            print(f"⚠️ [MPU6050] 읽기 오류: {e}")
            await asyncio.sleep(1)

# ========================================================
# STM32 통신 함수
# ========================================================

def parse_packet_description(packet_bytes):
    """패킷 바이트 배열을 분석하여 의미 있는 설명 반환"""
    if len(packet_bytes) < 7:
        return "불완전한 패킷"
    
    addr = packet_bytes[1]
    cmd = packet_bytes[2]
    data_len = packet_bytes[3]
    data = packet_bytes[4:4+data_len] if data_len > 0 else []
    
    # 주소 해석
    addr_map = {
        0xF0: "Jetson",
        0x01: "정찰 모듈",
        0x02: "사격 모듈",
        0x03: "보급 모듈"
    }
    addr_name = addr_map.get(addr, f"Unknown(0x{addr:02X})")
    
    # 명령어 해석
    if cmd == 0x10:
        module_name = addr_map.get(data[0], f"0x{data[0]:02X}") if data else "Unknown"
        return f"연결 요청 ({module_name})"
    elif cmd == 0x11:
        return f"연결 ACK → {addr_name}"
    elif cmd == 0x20:
        return f"하트비트 → {addr_name}"
    elif cmd == 0x30:
        if addr == 0x02 and len(data) >= 2:  # 사격 모듈 - 모터 제어
            return f"모터 제어 → Pan:{data[0]}° Tilt:{data[1]}°"
        elif addr == 0x03 and len(data) >= 1:  # 보급 모듈 - 잠금 제어
            cmd_map = {0x00: "강제 잠금", 0x01: "입력 활성화", 0x02: "강제 해제"}
            cmd_name = cmd_map.get(data[0], f"Unknown(0x{data[0]:02X})")
            return f"보급함 {cmd_name}"
        else:
            return f"제어 명령 → {addr_name}"
    elif cmd == 0x31:
        if addr == 0x02 and len(data) >= 1:  # 사격 모듈
            fire_state = "개시" if data[0] == 0x01 else "중지"
            return f"사격 {fire_state}"
        elif addr == 0x03 and len(data) >= 4:  # 보급 모듈 - 비밀번호 변경
            # password_pc.py 방식: 4자리 PIN을 각 자리 숫자로 전송 [1,2,3,4]
            pin4 = ''.join(str(d) for d in data[:4])
            return f"비밀번호 변경 → {pin4}"
        return "제어 명령"
    elif cmd == 0x40:
        if addr == 0xF0:  # Jetson으로 수신
            if connected_module == 0x01:  # 정찰 모듈
                return "환경 센서 데이터 (가스+거리+온도)"
            elif connected_module == 0x02:  # 사격 모듈
                return "모터 피드백 데이터"
            return "센서 데이터 수신"
        return f"센서 피드백 ← {addr_name}"
    elif cmd == 0x41:
        if addr == 0xF0 and connected_module == 0x01:
            return "열화상 데이터 (24x32 픽셀)"
        return f"열화상/상태 ← {addr_name}"
    elif cmd == 0x42:
        return f"추가 센서 데이터 ← {addr_name}"
    elif cmd == 0x43:
        if addr == 0xF0 and connected_module == 0x03 and len(data) >= 1:  # 보급 모듈 비밀번호 변경 응답
            # password_pc.py 방식: 1바이트 상태값 (0=SUCCESS, 1=FAIL)
            status = data[0]
            status_name = "SUCCESS" if status == 0 else "FAIL" if status == 1 else f"UNKNOWN({status})"
            return f"비밀번호 변경 응답 ← {status_name}"
        return f"비밀번호 변경 응답 ← {addr_name}"
    else:
        return f"CMD 0x{cmd:02X} → {addr_name}"

async def broadcast_log(message, log_type="SYS"):
    """연결된 모든 WebSocket 클라이언트에 로그 메시지 전송"""
    if not websocket_clients:
        return
    
    log_msg = json.dumps({
        "type": "log",
        "message": message,
        "log_type": log_type
    })
    
    disconnected = []
    for client in websocket_clients:
        try:
            await client.send_text(log_msg)
        except:
            disconnected.append(client)
    
    # 연결 끊긴 클라이언트 제거
    for client in disconnected:
        if client in websocket_clients:
            websocket_clients.remove(client)

async def broadcast_message(message):
    """연결된 모든 WebSocket 클라이언트에 일반 메시지 전송"""
    if not websocket_clients:
        return
    
    disconnected = []
    for client in websocket_clients:
        try:
            await client.send_text(message)
        except:
            disconnected.append(client)
    
    # 연결 끊긴 클라이언트 제거
    for client in disconnected:
        if client in websocket_clients:
            websocket_clients.remove(client)

def create_packet(dest_addr, cmd, data_bytes=[]):
    """
    통신 인터페이스 정의에 따른 패킷 생성 
    구조: SOF(1) ADDR(1) CMD(1) LEN(1) DATA(N) CRC(2) EOF(1)
    """
    length = len(data_bytes)
    # CRC는 0x0000으로 고정 (명세서 참조)
    packet = bytearray([SOF, dest_addr, cmd, length])
    
    if length > 0:
        packet.extend(data_bytes)
    
    packet.extend([0x00, 0x00]) # CRC 2bytes
    packet.append(EOF)
    
    return packet

# ========================================================
# ESP32 차량 제어 함수
# ========================================================
def send_vehicle_command(lx=0, ly=0, rx=0):
    """
    ESP32로 차량 제어 명령 전송
    lx: 좌우 이동 (-100 ~ 100)
    ly: 전후 이동 (-100 ~ 100)
    rx: 회전 (-100 ~ 100)
    """
    global ser_esp32
    if ser_esp32 and ser_esp32.is_open:
        try:
            cmd = f"{lx},{ly},{rx}\n"
            ser_esp32.write(cmd.encode())
            return True
        except Exception as e:
            print(f"⚠️ ESP32 전송 실패: {e}")
            return False
    return False

def stop_vehicle():
    """차량 즉시 정지"""
    return send_vehicle_command(0, 0, 0)

async def stm32_receiver_task():
    """STM32 데이터 수신 및 프로토콜 파싱"""
    global is_stm32_connected, connected_module, ser, sensor_data, last_heartbeat_time, should_clear_serial_buffer
    
    print("[STM32] 수신 스레드 시작...")
    buffer = bytearray()
    reconnect_attempts = 0
    
    while ser and ser.is_open:
        try:
            # [추가] 버퍼 클리어 요청 확인
            if should_clear_serial_buffer:
                # 시리얼 입력 버퍼 클리어
                if ser.in_waiting > 0:
                    discarded = ser.read(ser.in_waiting)
                    print(f"🗑️ [STM32] 시리얼 버퍼 클리어: {len(discarded)} bytes 제거")
                
                # 로컬 파싱 버퍼 클리어
                buffer.clear()
                reconnect_attempts = 0
                
                # 플래그 리셋
                should_clear_serial_buffer = False
                print(f"✅ [STM32] 버퍼 클리어 완료 - 새 연결 대기")
                await broadcast_log("시리얼 버퍼 초기화 완료", "SYS")
            
            if ser.in_waiting > 0:
                # 데이터 읽기 시도
                try:
                    data_chunk = ser.read(ser.in_waiting)
                    if data_chunk:
                        buffer.extend(data_chunk)
                        reconnect_attempts = 0  # 성공 시 재연결 카운터 리셋
                        # [최적화] 청크 단위 raw 로그는 출력하지 않음 (패킷 단위로만 로그)
                    else:
                        # in_waiting > 0 이지만 데이터가 없는 경우
                        print(f"⚠️ [STM32] 포트 상태 불일치 감지 (시도 {reconnect_attempts + 1}/5)")
                        reconnect_attempts += 1
                        if reconnect_attempts >= 5:
                            print(f"❌ [STM32] 포트 연결 불안정 - 재연결 필요")
                            is_stm32_connected = False
                            connected_module = None
                            await asyncio.sleep(1)
                            reconnect_attempts = 0
                            continue
                        await asyncio.sleep(0.01)
                        continue
                except serial.SerialException as se:
                    print(f"❌ [STM32] 시리얼 읽기 오류: {se}")
                    is_stm32_connected = False
                    connected_module = None
                    await asyncio.sleep(0.5)
                    continue
                
                # 최소 패킷 길이 확인 (Header 4 + CRC 2 + EOF 1 = 7 bytes, Data가 0일 때)
                while len(buffer) >= 7:
                    # 1. SOF 확인
                    if buffer[0] != SOF:
                        buffer.pop(0)
                        continue
                    
                    # 2. LEN 파싱 (Index 3) - 0xFF이면 1536 bytes (열화상 데이터)
                    len_field = buffer[3]
                    payload_len = 1536 if len_field == 0xFF else len_field
                    packet_len = 4 + payload_len + 2 + 1 # Header + Data + CRC + EOF
                    
                    # 버퍼에 전체 패킷이 다 들어왔는지 확인
                    if len(buffer) < packet_len:
                        break # 데이터가 더 들어올 때까지 대기
                    
                    # 3. EOF 확인
                    if buffer[packet_len - 1] != EOF:
                        buffer.pop(0) # 잘못된 패킷이므로 1바이트 버리고 재검사
                        continue
                    
                    # 4. 패킷 추출 및 버퍼 정리
                    packet = buffer[:packet_len]
                    del buffer[:packet_len]
                    
                    # 5. 주소 확인 (Jetson으로 온 패킷만 처리)
                    addr = packet[1]
                    if addr != ADDR_MAIN:
                        continue
                    
                    # 6. 데이터 파싱
                    cmd = packet[2]
                    data = packet[4 : 4 + payload_len]
                    
                    # [디버깅] 완전한 패킷 수신 시 로그 출력
                    # 열화상 패킷(1536바이트)은 너무 길어서 요약 출력
                    if cmd == 0x41 and payload_len == 1536:
                        print(f"[RX] 열화상 패킷 수신 완료 (1543 bytes)")
                        await broadcast_log(f"열화상 데이터 (24x32 픽셀)", "RX")
                    else:
                        hex_str = ' '.join([f'{b:02X}' for b in packet])
                        desc = parse_packet_description(packet)
                        print(f"[RX] {hex_str} → {desc}")
                        await broadcast_log(f"{hex_str} → {desc}", "RX")
                    
                    # --- 명령어 처리 핸들러 ---
                    
                    # [공통] 연결 요청 (CONN_REQ, 0x10) [cite: 3]
                    if cmd == 0x10:
                        # Data에 모듈의 자신의 ID가 담겨옴
                        if len(data) >= 1:
                            module_id = data[0]
                            connected_module = module_id
                            is_stm32_connected = True
                            
                            # [추가] 연결 시 하트비트 타이머 초기화
                            last_heartbeat_time = time.time()
                            
                            module_name = {0x01:"정찰", 0x02:"사격", 0x03:"보급"}.get(module_id, "알수없음")
                            print(f"📡 [CONN] {module_name} 모듈 연결 요청 감지 (ID: 0x{module_id:02X})")
                            
                            # ACK 전송 (CMD 0x11, Data: 내 주소 0xF0)
                            ack_pkt = create_packet(module_id, 0x11, [ADDR_MAIN])
                            ser.write(ack_pkt)
                            # TX 로그
                            hex_str = ' '.join([f'{b:02X}' for b in ack_pkt])
                            desc = parse_packet_description(ack_pkt)
                            print(f"[TX] {hex_str} → {desc}")
                            print(f"✅ [CONN] ACK 전송 완료")
                            await broadcast_log(f"{hex_str} → {desc}", "TX")

                    # [공통] 하트비트 (0x20) - CMD 0x20으로 응답
                    elif cmd == 0x20:
                        # [수정] 하트비트 수신 시간 업데이트 (항상 업데이트)
                        last_heartbeat_time = time.time()
                        
                        if connected_module:
                            # 하트비트 응답 (LEN=1, DATA=0x00)
                            hb_pkt = create_packet(connected_module, 0x20, [0x00])
                            ser.write(hb_pkt)
                            # TX 로그 표시
                            hex_str = ' '.join([f'{b:02X}' for b in hb_pkt])
                            desc = parse_packet_description(hb_pkt)
                            print(f"[TX] {hex_str} → {desc}")
                            await broadcast_log(f"{hex_str} → {desc}", "TX")

                    # === 모듈별 데이터 처리 ===
                    
                    # 1. 정찰 모듈 (ID: 0x01) 
                    elif connected_module == ADDR_RECON:
                        if cmd == 0x40:  # 환경 센서 데이터
                            # rs232_test.py 기준: 가스(H:2) + 거리(f:4) + 온도(f:4) + 습도(f:4) + 기압(f:4) = 18 bytes
                            if len(data) == 18:
                                # Little Endian 기준: unsigned short + 4개의 float
                                vals = struct.unpack('<Hffff', data)
                                gas = vals[0]      # ADC 값
                                dist = vals[1]     # 거리 (cm)
                                temp = vals[2]     # 온도 (°C)
                                humi = vals[3]     # 습도 (%)
                                press = vals[4]    # 기압 (hPa)
                                
                                # 가스 상태 판별
                                gas_status = "🟢 좋음" if gas < 150 else ("🟡 보통" if gas < 400 else "🔴 나쁨")
                                
                                sensor_data["gas"] = gas
                                sensor_data["dist"] = dist
                                sensor_data["temp"] = temp
                                sensor_data["humi"] = humi
                                sensor_data["press"] = press
                                
                                print(f" -> [Recon/환경센서]")
                                print(f"    💨 가스: {gas} (ADC) -> {gas_status}")
                                print(f"    📏 거리: {dist:.2f} cm")
                                print(f"    🌡️  온도: {temp:.2f} °C")
                                print(f"    💧 습도: {humi:.2f} %")
                                print(f"    🌀 기압: {press:.2f} hPa")
                            
                            elif len(data) == 2: # 로드셀 무게 (보급모듈 0x40 호환)
                                weight = int.from_bytes(data, byteorder='big')
                                print(f" -> [보급모듈] 무게: {weight}g")
                            
                            elif len(data) == 4: # 초음파/적외선 중앙값
                                val = struct.unpack('<f', data)[0]
                                print(f" -> [센서] 값: {val:.2f}")
                        
                        elif cmd == 0x41:  # 열화상 데이터
                            # rs232_test.py 기준: 768개의 short (2 bytes * 768 = 1536 bytes)
                            # 32x24 픽셀, 100배 스케일 (100.0으로 나눔)
                            if len(data) == 1536:
                                raw_pixels = struct.unpack('<768h', data)  # Little Endian signed short
                                temps = [x / 100.0 for x in raw_pixels]    # 온도 변환
                                
                                min_temp = min(temps)
                                max_temp = max(temps)
                                avg_temp = sum(temps) / len(temps)
                                
                                sensor_data["thermal"] = temps
                                
                                print(f" -> [Recon/열화상] 32x24 픽셀")
                                print(f"    📊 Min: {min_temp:.1f}°C, Max: {max_temp:.1f}°C, Avg: {avg_temp:.1f}°C")
                                
                                # 간단한 히트맵 미리보기 (8x6 다운샘플링)
                                print(f"    🔥 히트맵 미리보기 (8x6):")
                                for y in range(0, 24, 4):
                                    row = "       "
                                    for x in range(0, 32, 4):
                                        idx = y * 32 + x
                                        temp = temps[idx]
                                        if temp >= 30.0:
                                            row += "🔴"
                                        elif temp >= 25.0:
                                            row += "🟡"
                                        else:
                                            row += "🔵"
                                    print(row)
                            
                            # 보급 모듈 상태 (CMD: 0x41 호환, 길이 1바이트)
                            elif len(data) == 1:
                                status = data[0]
                                status_map = {0x00: "잠금", 0x01: "비밀번호 대기", 0x02: "잠금 해제"}
                                print(f" -> [보급모듈] 잠금 상태: {status_map.get(status, '알 수 없음')}")
                        
                        elif cmd == 0x42:  # 추가 센서 (사용 시 구현)
                            # 향후 확장을 위한 예약
                            pass

                    # 2. 사격 모듈 (ID: 0x02) 
                    elif connected_module == ADDR_FIRE:
                        if cmd == 0x40: # 모터 피드백 (Pan, Tilt)
                            if len(data) >= 2:
                                sensor_data["pan_angle"] = data[0]
                                sensor_data["tilt_angle"] = data[1]
                                print(f"[Motor] Feedback: P{data[0]} / T{data[1]}")

                    # 3. 보급 모듈 (ID: 0x03) [cite: 5]
                    elif connected_module == ADDR_SUPPLY:
                        if cmd == 0x40: # 로드셀 (무게) - Big Endian 명시됨
                            sensor_data["weight"] = int.from_bytes(data, 'big')
                        elif cmd == 0x41: # 잠금장치 상태
                            sensor_data["lock_state"] = data[0]
                        elif cmd == 0x42: # 물품 적재 상태
                            sensor_data["ir_state"] = data[0]
                        elif cmd == 0x43: # 비밀번호 변경 응답
                            if len(data) >= 1:
                                # password_pc.py 방식: 1바이트 상태값 (0=SUCCESS, 1=FAIL)
                                status = data[0]
                                if status == 0:
                                    msg = "✅ 비밀번호 변경 성공"
                                    print(f"[Supply] {msg}")
                                    await broadcast_log(msg, "SYS")
                                elif status == 1:
                                    msg = "❌ 비밀번호 변경 실패"
                                    print(f"[Supply] {msg}")
                                    await broadcast_log(msg, "ERR")
                                else:
                                    print(f"[Supply] 비밀번호 변경 응답: 알 수 없는 상태({status})")

            await asyncio.sleep(0.001)
            
        except serial.SerialException as se:
            print(f"❌ [STM32] 시리얼 포트 예외: {se}")
            print(f"⚠️ [STM32] 디바이스 연결 해제 또는 포트 충돌 감지")
            is_stm32_connected = False
            connected_module = None
            await asyncio.sleep(1)
        except OSError as oe:
            print(f"❌ [STM32] 시스템 오류: {oe}")
            is_stm32_connected = False
            connected_module = None
            await asyncio.sleep(1)
        except Exception as e:
            print(f"⚠️ [STM32] 수신 오류: {e}")
            await asyncio.sleep(0.1)

# === 앱 수명주기 관리 ===
@asynccontextmanager
async def lifespan(app: FastAPI):
    global camera, ser, ser_esp32, mpu6050
    
    # 카메라 연결
    print("📷 [STARTUP] 카메라 연결 중...")
    camera = cv2.VideoCapture(gstreamer_pipeline(flip_method=0), cv2.CAP_GSTREAMER)
    
    # MPU6050 센서 연결
    print("📊 [STARTUP] MPU6050 센서 연결 중...")
    try:
        mpu6050 = MPU6050(bus_num=1)
        asyncio.create_task(mpu6050_reader_task())
    except Exception as e:
        print(f"⚠️ MPU6050 센서 에러: {e}")
        mpu6050 = None
    
    # STM32 시리얼 연결
    print("📡 [STARTUP] STM32 RS232 연결 중 (/dev/ttyUSB0)...")
    try:
        ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.05)
        asyncio.create_task(stm32_receiver_task())
        asyncio.create_task(heartbeat_timeout_checker())  # [추가] 하트비트 타임아웃 체크
        print("✅ STM32 포트 개방 성공")
    except Exception as e:
        print(f"⚠️ 시리얼 포트 에러: {e}")
        ser = None
    
    # [추가] ESP32 차량 제어 시리얼 연결
    print("🚗 [STARTUP] ESP32 차량 제어 연결 중...")
    try:
        ser_esp32 = serial.Serial(ESP32_PORT, ESP32_BAUD, timeout=0.01)
        print("✅ ESP32 연결 완료")
    except serial.SerialException as e:
        print(f"⚠️ ESP32 연결 실패 (차량 제어 불가): {e}")
        ser_esp32 = None
    
    yield
    
    # 종료 처리
    print("⏹️ [SHUTDOWN] 시스템 종료 중...")
    
    # [추가] 차량 정지
    if ser_esp32 and ser_esp32.is_open:
        stop_vehicle()
        time.sleep(0.1)
    
    if camera and camera.isOpened(): camera.release()
    if ser and ser.is_open: ser.close()
    if ser_esp32 and ser_esp32.is_open: ser_esp32.close()
    print("👋 서버 종료 완료")

app = FastAPI(lifespan=lifespan)
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
templates = Jinja2Templates(directory="templates")

# GStreamer 파이프라인 (Full HD 출력) - 최적화 버전
def gstreamer_pipeline(sensor_id=0, capture_width=1920, capture_height=1080, display_width=1920, display_height=1080, framerate=30, flip_method=0):
    return (
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, format=(string)NV12, framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=(string)BGR ! "
        "appsink drop=true max-buffers=1"  # [최적화] 버퍼 1개만 유지, 오래된 프레임 자동 폐기
        % (sensor_id, capture_width, capture_height, framerate, flip_method, display_width, display_height)
    )

# --- WebSocket 제어 ---
@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    global connected_module, sensor_data, websocket_clients, ai_detection_enabled
    
    # 클라이언트 등록
    websocket_clients.append(websocket)
    print(f"📱 WebSocket 클라이언트 연결됨 (총 {len(websocket_clients)}개)")
    
    # [수정] 파일에서 설정 로드
    config = load_config()
    PAN_CENTER = config["pan_center"]
    TILT_CENTER = config["tilt_center"]
    PAN_RANGE = config["pan_range"]
    TILT_RANGE = config["tilt_range"]

    print(f"📂 설정 로드 완료: {config}")
    
    target_pan = PAN_CENTER
    target_tilt = TILT_CENTER
    prev_pan = target_pan  # 이전 값 저장 (변경 감지용)
    prev_tilt = target_tilt
    
    try:
        while True:
            try:
                data = await asyncio.wait_for(websocket.receive_text(), timeout=0.05)
                command = json.loads(data)

                # AI 인식 토글
                # AI 인식 토글
                if 'action' in command and command['action'] == 'toggle_ai':
                    ai_detection_enabled = not ai_detection_enabled
                    
                    # AI OFF 시 기존 감지 결과 삭제
                    if not ai_detection_enabled:
                        last_detections.clear()
                    
                    await websocket.send_text(json.dumps({
                        "type": "ai_status",
                        "enabled": ai_detection_enabled
                    }))
                    await broadcast_log(f"🤖 AI 인식: {'활성화' if ai_detection_enabled else '비활성화'}")
                    continue
                
                # [수정] 설정 업데이트 및 파일 저장
                if 'action' in command and command['action'] == 'update_config':
                    updated = False
                    if 'pan_range' in command:
                        PAN_RANGE = float(command['pan_range'])
                        config["pan_range"] = PAN_RANGE
                        updated = True
                    if 'tilt_range' in command:
                        TILT_RANGE = float(command['tilt_range'])
                        config["tilt_range"] = TILT_RANGE
                        updated = True
                    if 'pan_center' in command:
                        PAN_CENTER = float(command['pan_center'])
                        config["pan_center"] = PAN_CENTER
                        updated = True
                    if 'tilt_center' in command:
                        TILT_CENTER = float(command['tilt_center'])
                        config["tilt_center"] = TILT_CENTER
                        updated = True
                    
                    if updated:
                        save_config(config)
                        print(f"💾 설정 저장 완료: {config}")
                    
                    continue
                
                # STM32 제어 로직
                if ser and ser.is_open and connected_module:
                    
                    # === [사격 모듈 제어] 0x02 ===
                    if connected_module == ADDR_FIRE:
                        updated = False
                        
                        # 1. 시선 추적 (좌표 기반) - 96포인트 캘리브레이션 적용
                        if 'gaze_x' in command:
                            gx = command['gaze_x'] # 0.0 ~ 1.0
                            gy = command['gaze_y'] 

                            # 화면 중앙(0.5) 기준 오차 계산 (-0.5 ~ +0.5)
                            offset_x = gx - 0.5
                            offset_y = gy - 0.5

                            # 선형 회귀 공식 적용 (y = ax + b)
                            target_pan = PAN_CENTER + (offset_x * PAN_RANGE)
                            
                            # Tilt 방향에 따라 부호 확인 필요 (보통 위쪽이 -)
                            target_tilt = TILT_CENTER + (offset_y * TILT_RANGE)

                            updated = True
                            
                        # 2. 키보드 수동 제어 (WASD 및 IJKL)
                        elif 'motor_cmd' in command:
                            cmd_key = command['motor_cmd']
                            
                            # 이동 단위 결정
                            if cmd_key in ['left', 'right', 'up', 'down']:
                                step = 10
                            else:
                                step = 1
                            
                            # Pan 제어
                            if cmd_key in ['left', 'pan_left_fine']: target_pan -= step
                            elif cmd_key in ['right', 'pan_right_fine']: target_pan += step
                            
                            # Tilt 제어
                            if cmd_key in ['up', 'tilt_up_fine']: target_tilt += step
                            elif cmd_key in ['down', 'tilt_down_fine']: target_tilt -= step
                            
                            updated = True
                        
                        # 3. 공통: 값 제한 및 전송 (이 부분이 가장 중요합니다!)
                        if updated:
                            # [핵심] 여기서 범위를 0~180으로 강제합니다. (음수 방지)
                            target_pan = max(0, min(180, target_pan))
                            target_tilt = max(0, min(180, target_tilt))
                            
                            # [핵심] 실수(float)를 정수(int)로 변환
                            send_pan = int(round(target_pan))
                            send_tilt = int(round(target_tilt))

                            # 값이 변했을 때만 전송
                            if send_pan != int(prev_pan) or send_tilt != int(prev_tilt):
                                # 이제 send_pan은 무조건 0~180 사이의 정수이므로 에러가 나지 않습니다.
                                payload = [send_pan, send_tilt]
                                motor_pkt = create_packet(ADDR_FIRE, 0x30, payload)
                                ser.write(motor_pkt)
                                
                                # TX 로그
                                hex_str = ' '.join([f'{b:02X}' for b in motor_pkt])
                                desc = parse_packet_description(motor_pkt)
                                print(f"[TX] {hex_str} -> {desc}")
                                await broadcast_log(f"{hex_str} -> {desc}", "TX")
                                
                                # 이전 값 업데이트
                                prev_pan = target_pan
                                prev_tilt = target_tilt
                                
                                # 로컬 상태 업데이트
                                sensor_data["pan_angle"] = send_pan
                                sensor_data["tilt_angle"] = send_tilt
                        
                        # 사격 개시/중지 명령 처리 (CMD 0x31)
                        if 'action' in command:
                            action = command['action']
                            
                            # [추가됨] 사격 개시: 켜기 -> 2초 대기 -> 끄기
                            if action == 'fire':
                                # 1. 별도의 비동기 함수로 정의 (조종 멈춤 방지)
                                async def fire_sequence():
                                    # (1) 레이저 ON 전송
                                    on_pkt = create_packet(ADDR_FIRE, 0x31, [0x01])
                                    ser.write(on_pkt)
                                    print(f"레이저 ON")
                                    await broadcast_log("사격 개시 (레이저 ON)", "TX")
                                    
                                    # (2) 2초 대기
                                    await asyncio.sleep(2.0)
                                    
                                    # (3) 레이저 OFF 전송
                                    off_pkt = create_packet(ADDR_FIRE, 0x31, [0x00])
                                    ser.write(off_pkt)
                                    print(f"레이저 OFF (자동 종료)")
                                    await broadcast_log("사격 종료 (자동 OFF)", "TX")

                                # 2. 태스크 생성하여 실행
                                asyncio.create_task(fire_sequence())
                            elif action == 'fire_stop':
                                val = 0x00  # 꺼짐 (사격 중지)
                                fire_pkt = create_packet(ADDR_FIRE, 0x31, [val])
                                ser.write(fire_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in fire_pkt])
                                desc = parse_packet_description(fire_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"{hex_str} → {desc}", "TX")
                            
                            # [추가] 캘리브레이션용 레이저 제어 (자동 OFF 없음)
                            elif action == 'laser_on':
                                val = 0x01  # 켜짐 (캘리브레이션용)
                                fire_pkt = create_packet(ADDR_FIRE, 0x31, [val])
                                ser.write(fire_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in fire_pkt])
                                desc = parse_packet_description(fire_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"레이저 ON (캘리브레이션)", "TX")
                            elif action == 'laser_off':
                                val = 0x00  # 꺼짐 (캘리브레이션용)
                                fire_pkt = create_packet(ADDR_FIRE, 0x31, [val])
                                ser.write(fire_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in fire_pkt])
                                desc = parse_packet_description(fire_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"레이저 OFF (캘리브레이션)", "TX")
                            
                    # === [보급 모듈 제어] 0x03 ===
                    elif connected_module == ADDR_SUPPLY:
                        # 'action' 필드 확인 (웹에서 sendCommand로 전송)
                        if 'action' in command:
                            action = command['action']
                            if action == 'lock_force':
                                val = 0x00  # CMD_LOCK_FORCE - 강제 잠금
                                supply_pkt = create_packet(ADDR_SUPPLY, 0x30, [val])
                                ser.write(supply_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in supply_pkt])
                                desc = parse_packet_description(supply_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"{hex_str} → {desc}", "TX")
                            elif action == 'enable_input':
                                val = 0x01  # CMD_ENABLE_INPUT - 입력 활성화
                                supply_pkt = create_packet(ADDR_SUPPLY, 0x30, [val])
                                ser.write(supply_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in supply_pkt])
                                desc = parse_packet_description(supply_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"{hex_str} → {desc}", "TX")
                            elif action == 'unlock_force':
                                val = 0x02  # CMD_UNLOCK_FORCE - 관리자용 강제 해제
                                supply_pkt = create_packet(ADDR_SUPPLY, 0x30, [val])
                                ser.write(supply_pkt)
                                hex_str = ' '.join([f'{b:02X}' for b in supply_pkt])
                                desc = parse_packet_description(supply_pkt)
                                print(f"[TX] {hex_str} → {desc}")
                                await broadcast_log(f"{hex_str} → {desc}", "TX")
                            elif action == 'change_password':
                                # 비밀번호 변경 (4자리 숫자, 0000~9999)
                                if 'password' in command:
                                    try:
                                        pin4 = str(command['password']).zfill(4)  # 4자리로 만들기
                                        if pin4.isdigit() and len(pin4) == 4:
                                            # password_pc.py 방식: 각 자리 숫자를 배열로 전송 [1,2,3,4]
                                            pw_bytes = [int(ch) for ch in pin4]
                                            supply_pkt = create_packet(ADDR_SUPPLY, 0x31, pw_bytes)
                                            ser.write(supply_pkt)
                                            hex_str = ' '.join([f'{b:02X}' for b in supply_pkt])
                                            desc = parse_packet_description(supply_pkt)
                                            print(f"[TX] {hex_str} → {desc}")
                                            await broadcast_log(f"비밀번호 변경 요청: {pin4}", "TX")
                                        else:
                                            await broadcast_log(f"비밀번호는 4자리 숫자여야 합니다", "ERR")
                                    except ValueError:
                                        await broadcast_log(f"올바른 숫자를 입력하세요", "ERR")
                
                # ========================================
                # [추가] ESP32 차량 제어
                # ========================================
                if 'vehicle_cmd' in command:
                    cmd_key = command['vehicle_cmd']
                    lx, ly, rx = 0, 0, 0
                    
                    # 키 매핑 (modulev5.py 방식)
                    if cmd_key == 'forward':      # W
                        ly = MAX_VEHICLE_SPEED
                    elif cmd_key == 'backward':   # S
                        ly = -MAX_VEHICLE_SPEED
                    elif cmd_key == 'left':       # A
                        lx = -MAX_VEHICLE_SPEED
                    elif cmd_key == 'right':      # D
                        lx = MAX_VEHICLE_SPEED
                    elif cmd_key == 'rotate_left':  # Q
                        rx = -TURN_VEHICLE_SPEED
                    elif cmd_key == 'rotate_right': # E
                        rx = TURN_VEHICLE_SPEED
                    elif cmd_key == 'stop':       # 정지
                        lx, ly, rx = 0, 0, 0
                    
                    # ESP32로 전송
                    if send_vehicle_command(lx, ly, rx):
                        # 성공 시 웹에 피드백 (선택적)
                        pass
                    else:
                        await broadcast_log("차량 제어 실패 (ESP32 미연결)", "ERR")
                            
            except asyncio.TimeoutError:
                pass
            
            # 2. 현재 상태 웹으로 전송
            status = {
                "module_id": connected_module,
                "data": sensor_data.copy()  # 모든 센서 데이터 전송
            }
            await websocket.send_text(json.dumps(status))
            
    except Exception as e:
        print(f"WS Disconnected: {e}")
    finally:
        # 클라이언트 제거
        if websocket in websocket_clients:
            websocket_clients.remove(websocket)
        print(f"📱 WebSocket 클라이언트 연결 해제됨 (남은 개수: {len(websocket_clients)}개)")

# --- 영상 스트리밍 ---
async def generate_frames():
    global global_frame, last_detections, yolo_model, ai_detection_enabled
    
    frame_count = 0
    detection_interval = 10  # YOLO 추론 주기 (매 10프레임마다 = 3fps 추론, 최대 성능 최적화)
    mode_cache = 1  # 포커스 모드 캐시 (I2C 통신 최소화)
    mode_update_counter = 0  # 모드 업데이트 카운터
    frame_height = 1080  # 프레임 높이 캐시
    
    while True:
        if camera is None or not camera.isOpened(): break
        success, frame = camera.read()
        if not success:
            await asyncio.sleep(0.01)
            continue
        
        # [최적화] 오토포커스 중이거나 AI ON 시에만 프레임 복사 (메모리 및 CPU 절약)
        if is_autofocusing or ai_detection_enabled:
            global_frame = frame
        
        frame_count += 1
        
        # [최적화] 프레임 크기는 한 번만 구하기
        if frame_count == 1:
            frame_height = frame.shape[0]
        
        # YOLO 추론 및 피아식별 (주기적으로, AI 인식이 활성화된 경우에만)
        if ai_detection_enabled and yolo_model is not None and frame_count % detection_interval == 0:
            try:
                # 추론 속도 향상을 위해 해상도 축소 (imgsz=640) + 높은 신뢰도 (conf=0.6)
                results = yolo_model(frame, conf=0.6, verbose=False, imgsz=640)
                last_detections = []
                
                for result in results:
                    boxes = result.boxes
                    for box in boxes:
                        cls = int(box.cls[0])
                        conf = float(box.conf[0])
                        
                        # 사람(class 0)만 감지 (높은 신뢰도로 필터링)
                        if cls == 0 and conf > 0.6:
                            x1, y1, x2, y2 = map(int, box.xyxy[0])
                            
                            # 피아식별
                            color_result = detect_armband_color(frame, x1, y1, x2, y2)
                            
                            last_detections.append({
                                'bbox': (x1, y1, x2, y2),
                                'conf': conf,
                                'color': color_result
                            })
            except Exception as e:
                print(f"⚠️ YOLO 추론 오류: {e}")
                import traceback
                traceback.print_exc()
        
        # [최적화] AI ON 시에만 검출 결과 시각화
        if ai_detection_enabled and last_detections:
            for det in last_detections:
                x1, y1, x2, y2 = det['bbox']
                conf = det['conf']
                color_result = det['color']
                
                # 피아식별 결과에 따른 색상
                if color_result == "FRIEND":
                    box_color = (255, 0, 0)  # 파란색
                    label_text = "FRIEND"
                elif color_result == "ENEMY":
                    box_color = (0, 255, 255)  # 노란색
                    label_text = "ENEMY"
                else:
                    box_color = (128, 128, 128)  # 회색
                    label_text = "UNKNOWN"
                
                # 바운딩 박스 그리기
                cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 2)
                
                # 라벨 그리기 (크고 선명하게, 바운딩 박스와 동일한 색상)
                label = f"{label_text} {conf:.2f}"
                label_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 1.0, 2)[0]
                
                # 배경 박스 그리기 (가독성 향상)
                cv2.rectangle(frame, (x1, y1 - label_size[1] - 10), 
                             (x1 + label_size[0] + 5, y1), (0, 0, 0), -1)
                
                # 텍스트 그리기 (크기 1.0, 두께 2, 바운딩 박스와 동일한 색상)
                cv2.putText(frame, label, (x1 + 2, y1 - 5), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1.0, box_color, 2)
        
        # [최적화] 텍스트 오버레이 간소화
        # AI 상태만 항상 표시
        if ai_detection_enabled:
            cv2.putText(frame, f"AI: ON ({len(last_detections)})", (10, frame_height - 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        
        # [최적화] 포커스/줌 정보는 AI OFF 시에만 간략히 표시 (카메라 제어 시 유용)
        if not ai_detection_enabled and ptz.bus:
            # I2C 통신 최소화: 30프레임마다 한 번만 모드 업데이트
            mode_update_counter += 1
            if mode_update_counter >= 30:
                mode_cache = ptz.get(Focuser.OPT_MODE)
                mode_update_counter = 0
            
            info_text = f"F:{current_focus_val} Z:{current_zoom_val} M:{'A' if mode_cache else 'F'}"
            cv2.putText(frame, info_text, (10, frame_height - 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        
        # [최적화] 오토포커스 상태는 실행 중일 때만 표시
        if is_autofocusing:
            cv2.putText(frame, f"[AF] {autofocus_state}", (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)
        
        # [최적화] JPEG 인코딩 (품질 60 + 최적화 플래그)
        encode_params = [
            cv2.IMWRITE_JPEG_QUALITY, 60,
            cv2.IMWRITE_JPEG_OPTIMIZE, 1,  # 인코딩 최적화
            cv2.IMWRITE_JPEG_PROGRESSIVE, 0  # Progressive 비활성화 (속도 우선)
        ]
        _, buffer = cv2.imencode('.jpg', frame, encode_params)
        yield (b'--frame\r\n' b'Content-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n')
        
        # [최적화] AI OFF 시 더 빠른 프레임 전송
        await asyncio.sleep(0.001 if not ai_detection_enabled else 0.005)

@app.get("/video_feed")
async def video_feed():
    return StreamingResponse(generate_frames(), media_type="multipart/x-mixed-replace; boundary=frame")

async def generate_debug_frames():
    """HSV 필터링 디버그 영상 생성 (컨투어 표시) - 최적화 버전"""
    global global_frame, hsv_blue_lower, hsv_blue_upper, hsv_yellow_lower, hsv_yellow_upper
    
    # [최적화] 커널 미리 생성 (재사용)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    
    while True:
        if global_frame is None:
            await asyncio.sleep(0.1)
            continue
        
        # [최적화] 원본 프레임 직접 사용 (복사 제거)
        frame = global_frame
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        
        # 파란색/노란색 마스크
        blue_mask = cv2.inRange(hsv, np.array(hsv_blue_lower), np.array(hsv_blue_upper))
        yellow_mask = cv2.inRange(hsv, np.array(hsv_yellow_lower), np.array(hsv_yellow_upper))
        
        # [최적화] 노이즈 제거 간소화 (한 번만 수행)
        blue_mask_clean = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, kernel)
        yellow_mask_clean = cv2.morphologyEx(yellow_mask, cv2.MORPH_CLOSE, kernel)
        
        # [최적화] 간단한 오버레이 방식 (배경 어둡게 + 마스크 영역만 밝게)
        result = cv2.addWeighted(frame, 0.3, frame, 0, 0)  # 30% 밝기
        result[blue_mask_clean > 0] = frame[blue_mask_clean > 0]
        result[yellow_mask_clean > 0] = frame[yellow_mask_clean > 0]
        
        # 파란색 컨투어 찾기 및 바운딩 박스 그리기 (간소화)
        blue_contours, _ = cv2.findContours(blue_mask_clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in blue_contours:
            if cv2.contourArea(contour) < 50:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            ar = float(w) / h if h > 0 else 0
            if ar > 2.0:
                cv2.rectangle(result, (x, y), (x+w, y+h), (255, 0, 0), 1)
        
        # 노란색 컨투어 찾기 및 바운딩 박스 그리기 (간소화)
        yellow_contours, _ = cv2.findContours(yellow_mask_clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in yellow_contours:
            if cv2.contourArea(contour) < 50:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            ar = float(w) / h if h > 0 else 0
            if ar > 2.0:
                cv2.rectangle(result, (x, y), (x+w, y+h), (0, 255, 255), 1)
        
        # [최적화] HSV 값 표시 간소화
        cv2.putText(result, f"B: H{hsv_blue_lower[0]}-{hsv_blue_upper[0]} S{hsv_blue_lower[1]}-{hsv_blue_upper[1]}", 
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (100, 200, 255), 1)
        cv2.putText(result, f"Y: H{hsv_yellow_lower[0]}-{hsv_yellow_upper[0]} S{hsv_yellow_lower[1]}-{hsv_yellow_upper[1]}", 
                    (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (100, 255, 255), 1)
        
        # [최적화] JPEG 인코딩 (품질 50 + 최적화 플래그)
        encode_params = [
            cv2.IMWRITE_JPEG_QUALITY, 50,
            cv2.IMWRITE_JPEG_OPTIMIZE, 1
        ]
        _, buffer = cv2.imencode('.jpg', result, encode_params)
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n')
        
        await asyncio.sleep(0.1)  # 10fps (디버그 뷰 낮은 프레임레이트)

@app.get("/debug_feed")
async def debug_feed():
    return StreamingResponse(generate_debug_frames(), media_type="multipart/x-mixed-replace; boundary=frame")

@app.get("/set_hsv/{color}/{param}/{index}/{value}")
async def set_hsv(color: str, param: str, index: int, value: int):
    global hsv_blue_lower, hsv_blue_upper, hsv_yellow_lower, hsv_yellow_upper
    
    if color == "blue":
        if param == "lower":
            hsv_blue_lower[index] = value
        else:
            hsv_blue_upper[index] = value
    elif color == "yellow":
        if param == "lower":
            hsv_yellow_lower[index] = value
        else:
            hsv_yellow_upper[index] = value
    
    return {"ok": True}

@app.get("/trigger_autofocus")
async def trigger_af():
    if not is_autofocusing:
        threading.Thread(target=run_autofocus).start()
    return {"message": "Started"}

@app.get("/toggle_roi")
async def toggle_roi():
    global use_full_roi
    use_full_roi = not use_full_roi
    return {"use_full_roi": use_full_roi}

@app.get("/toggle_mode")
async def toggle_mode():
    if ptz.bus:
        current = ptz.get(Focuser.OPT_MODE)
        new_mode = 1 if current == 0 else 0
        ptz.set(Focuser.OPT_MODE, new_mode)
        return {"mode": "Adjust" if new_mode == 1 else "Fixed", "value": new_mode}
    return {"mode": "N/A", "value": -1}

@app.get("/get_mode")
async def get_mode():
    """현재 포커스 모드 조회"""
    if ptz.bus:
        mode = ptz.get(Focuser.OPT_MODE)
        return {"mode": "Adjust" if mode == 1 else "Fixed", "value": mode}
    return {"mode": "N/A", "value": -1}

@app.get("/camera_status")
async def camera_status():
    """카메라 제어 시스템 상태 확인 (디버깅용)"""
    return {
        "i2c_connected": ptz.bus is not None,
        "is_autofocusing": is_autofocusing,
        "focus_value": current_focus_val,
        "zoom_value": current_zoom_val,
        "use_full_roi": use_full_roi,
        "autofocus_state": autofocus_state,
        "mode": ptz.get(Focuser.OPT_MODE) if ptz.bus else -1
    }

@app.get("/emergency_reset")
async def emergency_reset():
    """긴급 리셋 - 오토포커스 강제 종료 및 제어 복구"""
    global is_autofocusing, autofocus_state
    is_autofocusing = False
    autofocus_state = "Reset"
    if ptz.bus:
        ptz.set(Focuser.OPT_MODE, 1)  # Adjust 모드로 강제 변경
    return {
        "status": "Reset complete",
        "is_autofocusing": is_autofocusing,
        "mode": "Adjust",
        "message": "카메라 제어가 리셋되었습니다. 버튼 조작이 가능합니다."
    }

@app.get("/manual_focus/{step}")
async def set_manual_focus(step: int):
    """수동 포커스 조절 엔드포인트"""
    if ptz.bus is None:
        return {"error": "I2C not connected", "val": 0}
    if is_autofocusing:
        return {"error": "Autofocus in progress", "val": current_focus_val}
    manual_focus(step)
    return {"val": current_focus_val, "step": step, "status": "OK"}

@app.get("/manual_zoom/{step}")
async def set_manual_zoom(step: int):
    """수동 줌 조절 엔드포인트"""
    if ptz.bus is None:
        return {"error": "I2C not connected", "val": 0}
    if is_autofocusing:
        return {"error": "Autofocus in progress", "val": current_zoom_val}
    manual_zoom(step)
    return {"val": current_zoom_val, "step": step, "status": "OK"}

@app.get("/", response_class=HTMLResponse)
async def read_root(request: Request):
    return templates.TemplateResponse("index.html", {"request": request})

@app.get("/camera_control", response_class=HTMLResponse)
async def camera_control(request: Request):
    """카메라 제어 패널 페이지"""
    return templates.TemplateResponse("camera_control.html", {"request": request})

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)