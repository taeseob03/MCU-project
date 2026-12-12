/*
  위병소 근무 시뮬레이터 - 마이크로컨트롤러응용 기말 프로젝트
*/

// ── 헤더 ─────────────────────────────────────────────
#include <Arduino.h>       // 아두이노 기본 (pinMode, digitalWrite, millis, tone ...)
#include <avr/interrupt.h> // ISR(), 인터럽트 벡터 (INT0, INT1, PCINT0, TIMER1_OVF)

#include <Adafruit_NeoPixel.h> // NeoPixel 링 (HP 16칸)
#include <DHT.h>               // DHT22 온습도 + computeHeatIndex()

#include <stdarg.h> // va_list : 4차시 Printf
#include <stdio.h>  // vsnprintf : 4차시 Printf, 패킷 만들기
#include <string.h> // strlen, strcmp, strtok : UART 패킷 처리
#include <stdlib.h> // atoi, strtol : 패킷 숫자 필드 변환

// ── 스위치 핀 ─────────────────────────────────────────
// 모두 내부 풀업 + Active Low : 안 누르면 HIGH, 누르면 LOW
const int SW1_PIN = 2;  // 차단기 개방/차단  PD2  INT0
const int SW2_PIN = 3;  // 무전 송신(PTT)    PD3  INT1
const int SW3_PIN = 11; // 수하·검문         PB3  PCINT3
const int SW4_PIN = 13; // 사격              PB5  PCINT5

// ── 스위치 인터럽트 (6차시 강의 자료 방식) ────────────
// ISR 은 깃발(sw_event)만 세우고, 처리는 loop 에서 한다.
//   sw_event  bit0 = SW1, bit1 = SW2, bit2 = SW3, bit3 = SW4
volatile byte sw_event = 0;
volatile unsigned long last_press = 0; // 마지막으로 스위치가 움직인 시각 (채터링 무시용)
volatile byte prev_pb = 0x28;          // PB3, PB5 의 직전 값 (처음엔 둘 다 안 눌림 = 1)

// SW1 (D2 = PD2) 핀이 바뀌었다
ISR(INT0_vect) {
  if (millis() - last_press < 200) {
    return;
  } // 채터링 무시
  last_press = millis();

  if (!(PIND & (1 << PD2))) {
    sw_event = sw_event | 0x01;
  } // LOW = 눌림 -> SW1
}

// SW2 (D3 = PD3) 핀이 바뀌었다
ISR(INT1_vect) {
  if (millis() - last_press < 200) {
    return;
  } // 채터링 무시
  last_press = millis();

  if (!(PIND & (1 << PD3))) {
    sw_event = sw_event | 0x02;
  } // LOW = 눌림 -> SW2
}

// SW3 (D11 = PB3), SW4 (D13 = PB5) 중 하나가 바뀌었다
ISR(PCINT0_vect) {
  byte now = PINB & 0x28;     // PB3, PB5 만 남긴다
  byte fell = prev_pb & ~now; // 1 -> 0 으로 떨어진 비트 = 눌린 것
  prev_pb = now;

  if (millis() - last_press < 200) {
    return;
  } // 채터링 무시
  last_press = millis();

  if (fell & 0x08) {
    sw_event = sw_event | 0x04;
  } // PB3 -> SW3
  if (fell & 0x20) {
    sw_event = sw_event | 0x08;
  } // PB5 -> SW4
}

// ── 스위치 초기화 ─────────────────────────────────────
void sw_begin() {
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(SW3_PIN, INPUT_PULLUP);
  pinMode(SW4_PIN, INPUT_PULLUP);

  noInterrupts();

  // INT0, INT1 : 핀이 바뀔 때마다 (ISCn1:0 = 01)
  //   PCINT 처럼 뗄 때도 ISR 이 불려야 last_press 가 갱신되어
  //   뗄 때 튀는 것을 눌림으로 착각하지 않는다
  EICRA = (1 << ISC00) | (1 << ISC10);
  EIFR = (1 << INTF0) | (1 << INTF1); // 남아 있던 플래그 지우기 (1 을 써야 지워짐)
  EIMSK = (1 << INT0) | (1 << INT1);  // INT0, INT1 켜기

  // PCINT 그룹 0 (D8~D13) 중 PCINT3(D11), PCINT5(D13) 만 켠다
  PCMSK0 = PCMSK0 | (1 << PCINT3) | (1 << PCINT5);
  PCIFR = (1 << PCIF0);
  PCICR = PCICR | (1 << PCIE0);

  interrupts();
}

// ── 가변저항 : 무전 채널 다이얼 ───────────────────────
// 5V -> 가변저항 -> GND, 가운데 다리(와이퍼) -> A1
// ADC 0 ~ 1023 을 128 씩 8 칸으로 나눠 CH1 ~ CH8 (5차시 실습 2 와 같은 계산)
//   0 ~ 127 -> CH1,  128 ~ 255 -> CH2,  ...  896 ~ 1023 -> CH8
const int POT_PIN = A1;
const int CH_WIDTH = 128;                 // 채널 한 칸의 ADC 폭
const int CH_MAX = 8;                     // 채널 개수
const int CH_MARGIN = 20;                 // 히스테리시스 여유 : 경계를 이만큼 넘어야 채널이 바뀐다
const unsigned long POT_INTERVAL_MS = 20; // 가변저항 읽는 간격

int radio_ch = 1;              // 지금 무전 채널 (1 ~ 8)
unsigned long pot_read_ms = 0; // 마지막으로 가변저항을 읽은 시각

// 8 번 읽어서 평균 (10차시 실습 3 의 read_pot 과 같음)
int read_pot() {
  int sum = 0; // 1023 x 8 = 8184 라서 int 로 충분
  for (int i = 0; i < 8; i++) {
    sum = sum + analogRead(POT_PIN);
  }
  return (sum + 4) / 8; // + 4 는 반올림
}

// 히스테리시스로 채널을 정한다. 채널이 바뀌었으면 true
//   기준이 하나면 경계(예 : 384) 근처에서 CH3, CH4 가 계속 바뀐다.
//   그래서 올라갈 때와 내려갈 때 기준을 다르게 둔다 (12차시 실습 3 과 같은 원리)
//     CH3 -> CH4 : 384 + 20 = 404 이상이 되어야
//     CH4 -> CH3 : 384 - 20 = 364 아래로 내려가야
//     그 사이에서는 지금 채널 유지
bool update_channel(int adc) {
  // 여유만큼 빼고 계산한 채널이 지금보다 크면 -> 위쪽 경계를 확실히 넘은 것
  int up_ch = (adc - CH_MARGIN) / CH_WIDTH + 1;
  // 여유만큼 더하고 계산한 채널이 지금보다 작으면 -> 아래쪽 경계를 확실히 넘은 것
  int down_ch = (adc + CH_MARGIN) / CH_WIDTH + 1;

  if (up_ch > CH_MAX) {
    up_ch = CH_MAX;
  }

  if (up_ch > radio_ch) {
    radio_ch = up_ch;
    return true;
  }
  if (down_ch < radio_ch) {
    radio_ch = down_ch;
    return true;
  }
  return false; // 여유 범위 안 -> 그대로
}

// loop 에서 계속 부른다. POT_INTERVAL_MS 마다 한 번 읽고, 채널이 바뀌면 true
bool pot_update() {
  if (millis() - pot_read_ms < POT_INTERVAL_MS) {
    return false;
  }
  pot_read_ms = millis();

  return update_channel(read_pot());
}

void setup() {
  Serial.begin(9600);
  sw_begin();

  // 켜자마자 다이얼 위치의 채널로 시작 (처음엔 히스테리시스 없이 바로 계산)
  radio_ch = read_pot() / CH_WIDTH + 1;
}

void loop() {
  if (pot_update()) {
    // 나중에 : 부저 "틱", PC 에 현재 채널 알림
  }
}
