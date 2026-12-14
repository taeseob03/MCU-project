// ── DC 모터 (TB6612FNG + GA12-N20) : 차량 윈치 ────────
// VM -> 어댑터 +5V,  VCC -> UNO 5V,  GND -> 공통 GND
// PWMA -> D5,  AIN1 -> D7,  AIN2 -> D8,  STBY -> UNO 5V (항상 동작)
// AO1, AO2 -> 모터
//
// 11차시와 다른 점
//   PWMA : D9(Timer1, 20kHz) -> D5(Timer0)   D9 와 Timer1 은 서보가 쓴다
//   AIN1/AIN2 : A4/A5 -> D7/D8               A4, A5 는 신호등 LED
//   STBY : A0 -> 5V 고정                      A0 는 릴레이. 핀이 모자란다
//     TB6612 입력 핀은 칩 안에 200k 풀다운이 있어서 UNO 부팅 중에는
//     AIN1 = AIN2 = L (정지) 로 읽힌다 -> STBY 를 늦게 켜지 않아도 모터가 안 움직인다
//
// 속도 PWM : Timer0 은 millis() 가 쓰므로 주기(분주, 모드)는 건드리지 않는다.
//   아두이노가 이미 Timer0 을 Fast PWM (TOP = 255, 분주 64, 약 976Hz) 으로 설정해 두었다.
//   우리는 D5 = OC0B 출력만 켜고 (COM0B1, 6차시 Table 16-6 비반전), 듀티는 OCR0B 로 정한다.
//   듀티 (%) = (OCR0B + 1) / 256 x 100   (11차시 set_duty 와 같은 계산, TOP 만 255)
#include "winch.h"
#include "sonar.h"

const int PWMA_PIN = 5; // 속도   : D5 (PD5, OC0B)
const int AIN1_PIN = 7; // 방향 1 : D7 (PD7)
const int AIN2_PIN = 8; // 방향 2 : D8 (PB0)

// percent : 1 ~ 100
void set_duty(int percent) {
  if (percent < 1) { percent = 1; }
  if (percent > 100) { percent = 100; }
  OCR0B = (long)percent * 256 / 100 - 1; // 100% -> 255
}

void motor_forward(int percent) { // 정회전 : AIN1 H, AIN2 L (11차시 실습 3)
  set_duty(percent);
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(AIN1_PIN, HIGH);
}

void motor_reverse(int percent) { // 역회전 : AIN1 L, AIN2 H
  set_duty(percent);
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, HIGH);
}

void motor_brake() { // 브레이크 : AIN1 H, AIN2 H -> 모터 양 끝을 GND 쪽으로 단락, 빨리 멈춤 (실습 2)
  digitalWrite(AIN1_PIN, HIGH);
  digitalWrite(AIN2_PIN, HIGH);
}

void motor_stop() { // 정지 : AIN1 L, AIN2 L -> 관성으로 멈춤
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  set_duty(100); // 정지 모드는 PWMA 가 H 여야 한다 (11차시 실습 3)
}

void motor_begin() {
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  motor_stop();
  TCCR0A = TCCR0A | (1 << COM0B1); // OC0B(D5) 로 PWM 출력 켜기. 모드, 분주는 그대로
}

// ── 윈치 : 차량을 끌어오고 / 되돌린다 ─────────────────
// 줄을 고리로 걸어서 정회전 = 차가 위병소로, 역회전 = 차가 출발점으로.
// 실제 방향이 반대면 전원을 끄고 모터 선 2 개를 맞바꾼다 (11차시와 같음).
//
// 끌어올 때 : 초음파 거리로 멈춘다 -> 줄이 조금 미끄러져도 정지선(8cm)에서 선다.
// 되돌릴 때 : 시간으로 멈춘다 -> 앞으로 돈 만큼만 거꾸로 돈다.
//   차가 멀어지면 초음파가 차를 놓치고 뒷벽을 재기도 해서 거리로는 정확히 못 멈춘다.
//   winch_travel = 출발점에서 얼마나 왔는지 (보통 속도 WINCH_SPEED 로 돈 ms 로 환산)
//     정회전 동안 + (돈 시간 x 속도 / 보통 속도),  역회전 동안 같은 식으로 -
//     -> 수하 · 조준사격으로 중간에 서도, 돌진형(70%)으로 빨리 와도 온 만큼만 돌아간다
// 방향을 바꿀 때는 먼저 멈추고 잠깐 쉰 뒤 바꾼다 (11차시 주의사항 : 정회전 -> 정지 -> 역회전)
const unsigned long WINCH_PAUSE_MS = 300;     // 방향 바꾸기 전 쉬는 시간
const unsigned long WINCH_TIMEOUT_MS = 15000; // 이 시간 안에 못 가면 멈춘다 (줄 걸림, 모터 막힘 보호)

byte winch_state = WINCH_IDLE;
byte winch_next = WINCH_IDLE; // WAIT 가 끝나면 시작할 동작
int winch_speed = 100;        // 속도 (%)
unsigned long winch_ms = 0;   // 지금 상태를 시작한 시각
long winch_travel = 0;        // 출발점에서 온 정도 (보통 속도로 돈 ms). 켤 때 차는 출발점에 있다고 본다

// 지금 동작으로 움직인 양 (보통 속도 ms 로 환산)
long winch_moved() {
  return (long)(millis() - winch_ms) * winch_speed / WINCH_SPEED;
}

// 움직이던 중에 멈출 때 : 움직인 양을 winch_travel 에 반영
void winch_account() {
  if (winch_state == WINCH_APPROACH) {
    winch_travel = winch_travel + winch_moved();
  } else if (winch_state == WINCH_RETURN) {
    winch_travel = winch_travel - winch_moved();
    if (winch_travel < 0) {
      winch_travel = 0;
    }
  }
}

// 명령 : 위병소로 끌어오기 / 출발점으로 되돌리기. 일단 멈추고 WINCH_PAUSE_MS 뒤에 출발
void winch_start(byte dir, int percent) {
  winch_account();
  motor_stop();
  winch_next = dir;
  winch_speed = percent;
  winch_state = WINCH_WAIT;
  winch_ms = millis();
}
void winch_approach(int percent) { winch_start(WINCH_APPROACH, percent); }
void winch_return(int percent) { winch_start(WINCH_RETURN, percent); }

// 명령 : 즉시 정지 (정지선 도착, 수하 정지, 조준사격, 근무 종료)
void winch_brake() {
  winch_account();
  motor_brake();
  winch_state = WINCH_IDLE;
}

// 출발점에서 떨어져 있는가 (근무를 다시 시작할 때 먼저 되돌릴지 판단)
bool winch_away() {
  return winch_travel > 0;
}

// loop 에서 계속 부른다
void winch_update() {
  if (winch_state == WINCH_IDLE) {
    return;
  }

  if (winch_state == WINCH_WAIT) {
    if (millis() - winch_ms < WINCH_PAUSE_MS) {
      return;
    }
    winch_state = winch_next;
    winch_ms = millis();
    if (winch_state == WINCH_APPROACH) {
      motor_forward(winch_speed);
    } else {
      motor_reverse(winch_speed);
    }
    return;
  }

  // 너무 오래 돌면 멈춘다
  if (millis() - winch_ms > WINCH_TIMEOUT_MS) {
    winch_brake();
    Serial.println(F("[winch] timeout"));
    return;
  }

  // 되돌리기 : 온 만큼 거꾸로 돌았으면 멈춘다 (브레이크로 바로 세워 덜 미끄러지게)
  if (winch_state == WINCH_RETURN) {
    if (winch_moved() >= winch_travel) {
      winch_brake(); // winch_account 가 winch_travel 을 0 으로
      Serial.println(F("[winch] home"));
    }
    return;
  }

  // 끌어오기 : car_distance (초음파 최근 3개 중앙값) 가 정지선 이하면 멈춘다. -1 (못 잼) 이면 판단하지 않는다
  if (car_distance >= 0 && car_distance <= WINCH_STOP_CM) {
    winch_brake();
    Serial.println(F("[winch] arrived"));
  }
}
