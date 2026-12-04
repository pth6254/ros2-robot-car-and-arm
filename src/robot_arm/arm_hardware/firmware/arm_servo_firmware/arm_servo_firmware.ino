/*
 * 4축 로봇암 서보 펌웨어 (Arduino Uno + SG90 x4)
 *
 * ROS 2 쪽 짝: arm_hardware/ArduinoServoSystem (ros2_control hardware interface, sim_mode:=real)
 * 관절 이름은 arm_description/urdf/arm.urdf.xacro 와 같다.
 *
 * ---------------------------------------------------------------- 배선
 *   관절             Uno 핀   채널   arm_params.yaml (servo.<관절>.channel)
 *   base_yaw         D3       a      0
 *   shoulder_pitch   D4       b      1
 *   elbow_pitch      D5       c      2
 *   wrist_pitch      D6       d      3
 *
 *   SG90 선: 주황 = 신호(위 핀), 빨강 = +5V, 갈색 = GND
 *   서보 4개를 Uno 5V 핀(USB 전원)으로 돌리면 동시에 움직일 때 전압이 떨어져 리셋될 수 있다.
 *   외부 5V(2A 이상)를 서보에 주고, 외부 전원 GND 를 Uno GND 와 반드시 연결할 것.
 *
 * ---------------------------------------------------------------- 시리얼 프로토콜 (115200 8N1)
 *   PC -> Uno  명령 : "a90.0b7.3c28.2d90.0e"   채널 문자 뒤에 서보 각도 [deg, 0~180]
 *                     일부 채널만 보내도 된다. 'e' 또는 줄바꿈이 명령의 끝.
 *   Uno -> PC  상태 : "s90.0,7.3,28.2,90.0\n"  채널 a,b,c,d 순서의 현재 서보 각도, 20 Hz
 *              시작 : "Robot Arm Ready ..."    (상태 줄이 아니므로 PC 는 무시한다)
 *
 *   관절각 <-> 서보각 변환(방향, 영점 offset)은 PC(arm_params.yaml 의 servo:)가 한다.
 *   펌웨어는 서보 각도만 다룬다.
 *
 *   이전 펌웨어(ros_control.ino, 삭제됨 - git 기록에 남아 있음)와 프로토콜과 EEPROM 형식이 같다.
 *   기존 디지털 트윈(robot_arm 패키지)도 이 펌웨어로 그대로 동작한다.
 *
 * ---------------------------------------------------------------- 동작
 *   - 서보는 목표로 한 번에 점프하지 않고 MAX_SPEED_DEG_S 이하로 따라간다.
 *     ROS 쪽이 이미 속도/가속도를 제한하므로(기본 30%) 이 값은 마지막 안전 상한이다.
 *   - SG90 에는 위치 센서가 없다. 보고하는 상태는 "지금 서보에 내보내는 각도"다.
 *   - 마지막 자세를 EEPROM 에 저장하고, 부팅하면 그 자세로 서보를 켠다
 *     (부팅/리셋 때 팔이 90도로 튀지 않게).
 *
 * 이 스케치는 수업 예제 ros_control.ino (이전 경로 robot_arm/arduino/ros_control) 를 바탕으로 다시 작성했다.
 * 원본 저작권 표기:
 *
 * MIT License
 * Copyright (c) 2024 JD edu. http://jdedu.kr author: conner.jeong@gmail.com
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <EEPROM.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------- 관절 표
struct JointConfig {
  const char *name;   // URDF 관절 이름 (디버그 출력용)
  uint8_t pin;        // 서보 신호 핀
  char channel;       // 프로토콜 채널 문자
};

const uint8_t NUM_JOINTS = 4;
const JointConfig JOINTS[NUM_JOINTS] = {
  {"base_yaw",       3, 'a'},
  {"shoulder_pitch", 4, 'b'},
  {"elbow_pitch",    5, 'c'},
  {"wrist_pitch",    6, 'd'},
};

// ---------------------------------------------------------------- 설정
const long          BAUDRATE         = 115200;
const float         SERVO_MIN_DEG    = 0.0;
const float         SERVO_MAX_DEG    = 180.0;
const float         HOME_DEG         = 90.0;    // EEPROM 에 저장된 자세가 없을 때
const float         MAX_SPEED_DEG_S  = 120.0;   // 안전 상한 (SG90 무부하 최대 약 600 deg/s)
const unsigned long UPDATE_PERIOD_MS = 10;      // 서보 갱신 100 Hz
const unsigned long STATE_PERIOD_MS  = 50;      // 상태 보고 20 Hz
const unsigned long SAVE_DELAY_MS    = 1000;    // 멈춘 뒤 이만큼 지나면 자세 저장

// SG90 펄스 폭: Servo 라이브러리 기본 범위 (0도 = 544us, 180도 = 2400us)
const int PULSE_MIN_US = 544;
const int PULSE_MAX_US = 2400;

// EEPROM: [0] MAGIC, [1..8] 채널 a~d 각도 (uint16, 0.1도 단위). 이전 펌웨어와 같은 형식.
const uint8_t EEPROM_MAGIC = 0xA7;
const int     EEPROM_ADDR  = 0;

// ---------------------------------------------------------------- 상태
Servo servos[NUM_JOINTS];
float currentDeg[NUM_JOINTS];
float targetDeg[NUM_JOINTS];

char    rxBuf[64];
uint8_t rxLen = 0;

unsigned long lastUpdateMs = 0;
unsigned long lastStateMs  = 0;
unsigned long lastMoveMs   = 0;
bool          poseDirty    = false;

// ---------------------------------------------------------------- 보조 함수
float clampDeg(float deg) {
  if (deg < SERVO_MIN_DEG) return SERVO_MIN_DEG;
  if (deg > SERVO_MAX_DEG) return SERVO_MAX_DEG;
  return deg;
}

// 0~180도 -> 펄스 폭. 1도보다 세밀하게(약 0.1도 단위) 움직인다.
int degToUs(float deg) {
  return PULSE_MIN_US + (int)(clampDeg(deg) * (PULSE_MAX_US - PULSE_MIN_US) / 180.0 + 0.5);
}

int jointIndexOf(char channel) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (JOINTS[i].channel == channel) return i;
  }
  return -1;
}

// ---------------------------------------------------------------- EEPROM
bool loadPose() {
  if (EEPROM.read(EEPROM_ADDR) != EEPROM_MAGIC) {
    for (uint8_t i = 0; i < NUM_JOINTS; i++) currentDeg[i] = HOME_DEG;
    return false;
  }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint16_t tenths;
    EEPROM.get(EEPROM_ADDR + 1 + i * 2, tenths);
    currentDeg[i] = clampDeg(tenths / 10.0);
  }
  return true;
}

void savePose() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint16_t tenths = (uint16_t)(currentDeg[i] * 10.0 + 0.5);
    EEPROM.put(EEPROM_ADDR + 1 + i * 2, tenths);   // 값이 같은 바이트는 쓰지 않는다
  }
  EEPROM.update(EEPROM_ADDR, EEPROM_MAGIC);
}

// ---------------------------------------------------------------- 명령 수신
// "a90.0b7.3e" : 채널 문자 다음의 숫자를 그 관절의 목표 각도로. 숫자가 없거나 깨진 채널은 무시.
void parseCommand(char *cmd) {
  char *p = cmd;
  while (*p != '\0') {
    int j = jointIndexOf(*p);
    if (j < 0) {
      p++;
      continue;
    }
    char *start = p + 1;
    if (*start < '0' || *start > '9') {   // 음수, 빈 값 거부
      p = start;
      continue;
    }
    char *end;
    double value = strtod(start, &end);
    targetDeg[j] = clampDeg((float)value);
    p = end;
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'e' || c == '\n' || c == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        parseCommand(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;   // 끝 표시 없이 너무 긴 데이터는 버린다
    }
  }
}

// ---------------------------------------------------------------- 서보 구동
void stepServos(float dt) {
  float maxStep = MAX_SPEED_DEG_S * dt;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    float diff = targetDeg[i] - currentDeg[i];
    if (diff == 0) continue;
    if (diff > maxStep)       diff = maxStep;
    else if (diff < -maxStep) diff = -maxStep;
    currentDeg[i] += diff;
    servos[i].writeMicroseconds(degToUs(currentDeg[i]));
    lastMoveMs = millis();
    poseDirty  = true;
  }
}

void sendState() {
  Serial.print('s');
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(currentDeg[i], 1);
  }
  Serial.println();
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(BAUDRATE);

  bool restored = loadPose();
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    targetDeg[i] = currentDeg[i];
    // attach 전에 펄스 폭을 정하면 첫 펄스부터 저장된 자세 -> 서보가 튀지 않는다
    servos[i].writeMicroseconds(degToUs(currentDeg[i]));
    servos[i].attach(JOINTS[i].pin, PULSE_MIN_US, PULSE_MAX_US);
  }

  Serial.println(F("Robot Arm Ready. cmd: a90b90c90d90e / state: s<a>,<b>,<c>,<d>"));
  Serial.print(F("joints:"));
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    Serial.print(' ');
    Serial.print(JOINTS[i].channel);
    Serial.print('=');
    Serial.print(JOINTS[i].name);
    Serial.print("(D");
    Serial.print(JOINTS[i].pin);
    Serial.print(')');
  }
  Serial.println();
  Serial.println(restored ? F("pose restored from EEPROM") : F("no saved pose -> 90,90,90,90"));

  lastUpdateMs = lastStateMs = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();
  if (now - lastUpdateMs >= UPDATE_PERIOD_MS) {
    float dt = (now - lastUpdateMs) / 1000.0;
    lastUpdateMs = now;
    stepServos(dt);
  }
  if (now - lastStateMs >= STATE_PERIOD_MS) {
    lastStateMs = now;
    sendState();
  }
  if (poseDirty && now - lastMoveMs >= SAVE_DELAY_MS) {
    savePose();
    poseDirty = false;
  }
}
