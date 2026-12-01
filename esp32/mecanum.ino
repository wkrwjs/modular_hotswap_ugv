/**
 * 젯슨 나노(Serial) + 블루투스 게임패드(BLE) 하이브리드 제어
 * 수정 사항: begin() 반환값 오류 해결
 */
#include <Arduino.h>
#include <EMotionPI.h>
#include <BLEControlStick.h>

BLEControlStick _joy;
EMotionPI emo;

// 4개 모터 객체
EMO_DCMotor *enMotor1 = emo.getMotor(M1);
EMO_DCMotor *enMotor2 = emo.getMotor(M2);
EMO_DCMotor *enMotor3 = emo.getMotor(M3);
EMO_DCMotor *enMotor4 = emo.getMotor(M4);

// 4개 서보 객체
EMO_Servo* servo1 = emo.getServo(S1);
EMO_Servo* servo2 = emo.getServo(S2);
EMO_Servo* servo3 = emo.getServo(S3);
EMO_Servo* servo4 = emo.getServo(S4);

// 제어 변수
int serial_lx = 0, serial_ly = 0, serial_rx = 0; // 젯슨 입력값
int pad_lx = 0, pad_ly = 0, pad_rx = 0;          // 게임패드 입력값
unsigned long last_serial_time = 0;              // 젯슨 타임아웃용
String serialBuffer = "";

/* 게임패드 콜백 클래스 */
class StickCB : public StickCallback {
public:
  StickCB() {}
  void onConnect() { Serial.println("Gamepad Connected"); }
  void onDisconnect() { Serial.println("Gamepad Disconnected"); }
  void onStickChanged(const ButtonEvent &event) { }
  void onButton(const ButtonEvent &event) { }
  void onButtonChanged(const ButtonEvent &event) { }
  void onButtonPressed(const ButtonEvent& event) override {
    if (event & BTN_A) Serial.println("A Pressed");
  }
  void onButtonReleased(const ButtonEvent& event) override { }
};

// ==========================================
// 유틸리티 함수
// ==========================================

// 모든 모터 정지
void stop_all() {
  enMotor1->brake(100); enMotor2->brake(100);
  enMotor3->brake(100); enMotor4->brake(100);
}

// 개별 모터 구동
void runMotor(EMO_DCMotor *motor, int speed) {
  if (speed > 0) {
    motor->run(FORWARD); motor->setSpeed(speed);
  } else if (speed < 0) {
    motor->run(BACKWARD); motor->setSpeed(abs(speed));
  } else {
    motor->setSpeed(0);
  }
}

// 메카넘 휠 운동학 공식 (벡터 제어)
void moveMecanum(int lx, int ly, int rx) {
  int speed1 = ly + lx + rx; 
  int speed2 = ly - lx + rx; 
  int speed3 = ly + lx - rx; 
  int speed4 = ly - lx - rx; 

  speed1 = constrain(speed1, -100, 100);
  speed2 = constrain(speed2, -100, 100);
  speed3 = constrain(speed3, -100, 100);
  speed4 = constrain(speed4, -100, 100);

  runMotor(enMotor1, speed1);
  runMotor(enMotor2, speed2);
  runMotor(enMotor3, speed3);
  runMotor(enMotor4, speed4);
}

// 조이스틱 값 매핑 (0~255 -> -100~100)
int mapJoystick(int value) {
  if (value > 115 && value < 140) return 0; // 데드존 (중앙)
  return map(value, 0, 255, -100, 100);
}

// ==========================================
// Setup
// ==========================================
void setup() {
  Serial.begin(115200); 

  // 블루투스 게임패드 초기화
  _joy.setStickCallback(new StickCB());
  
  // [수정] 반환값 체크(if문) 제거 -> 그냥 실행
  _joy.begin(); 
  
  // 서보 초기 위치
  servo1->write(90); servo2->write(90);
  servo3->write(90); servo4->write(90);
  
  Serial.println("System Ready: Serial(Jetson) + BLE(Gamepad)");
}

// ==========================================
// Loop
// ==========================================
void loop() {
  // 1. 게임패드 상태 업데이트
  _joy.update();

  // 2. 젯슨 나노 데이터 수신 (Serial)
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      int firstComma = serialBuffer.indexOf(',');
      int secondComma = serialBuffer.indexOf(',', firstComma + 1);
      
      if (firstComma > 0 && secondComma > 0) {
        serial_lx = serialBuffer.substring(0, firstComma).toInt();
        serial_ly = serialBuffer.substring(firstComma + 1, secondComma).toInt();
        serial_rx = serialBuffer.substring(secondComma + 1).toInt();
        last_serial_time = millis();
      }
      serialBuffer = "";
    } else {
      serialBuffer += c;
    }
  }

  // 3. 서보 제어
  if (_joy.Button(BTN_DPAD_UP)) { if(servo1->read() < 175) servo1->write(servo1->read() + 1); }
  else if (_joy.Button(BTN_DPAD_DOWN)) { if(servo1->read() > 5) servo1->write(servo1->read() - 1); }
  
  if (_joy.Button(BTN_DPAD_LEFT)) { if(servo2->read() < 175) servo2->write(servo2->read() + 1); }
  else if (_joy.Button(BTN_DPAD_RIGHT)) { if(servo2->read() > 5) servo2->write(servo2->read() - 1); }

  if (_joy.Button(BTN_Y)) { if(servo3->read() < 175) servo3->write(servo3->read() + 1); }
  else if (_joy.Button(BTN_A)) { if(servo3->read() > 5) servo3->write(servo3->read() - 1); }

  if (_joy.Button(BTN_X)) { if(servo4->read() < 175) servo4->write(servo4->read() + 1); }
  else if (_joy.Button(BTN_B)) { if(servo4->read() > 5) servo4->write(servo4->read() - 1); }

  // 4. 주행 제어 값 계산
  pad_lx = mapJoystick(_joy.Analog(BPSS_LX));
  pad_ly = -mapJoystick(_joy.Analog(BPSS_LY)); 
  pad_rx = mapJoystick(_joy.Analog(BPSS_RX));

  // 긴급 정지
  if (_joy.Button(BTN_R2) || _joy.Button(BTN_L2)) {
    stop_all();
    serial_lx = 0; serial_ly = 0; serial_rx = 0;
    return;
  }

  // 젯슨 타임아웃
  if (millis() - last_serial_time > 200) {
    serial_lx = 0; serial_ly = 0; serial_rx = 0;
  }

  // 최종 합산
  int final_lx = serial_lx + pad_lx;
  int final_ly = serial_ly + pad_ly;
  int final_rx = serial_rx + pad_rx;

  // 모터 구동
  if (final_lx == 0 && final_ly == 0 && final_rx == 0) {
    stop_all();
  } else {
    moveMecanum(final_lx, final_ly, final_rx);
  }
  
  delay(5);
}