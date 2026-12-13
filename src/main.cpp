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
// SW3(D11), SW4(D13) 는 5V 와의 사이에 10k옴 외부 풀업을 더 달았다 (부저 옆이라 잡음 대비)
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

// ── 스위치 깃발 꺼내기 (loop 에서 부른다) ─────────────
// 6차시 loop 와 같다 : 인터럽트를 잠깐 끄고 깃발을 꺼낸 뒤 0 으로 지운다.
//   (sw_event 는 ISR 과 같이 쓰는 변수라, 꺼내는 도중 ISR 이 끼어들면 깃발을 잃을 수 있다)
byte sw_take() {
  noInterrupts();
  byte ev = sw_event;
  sw_event = 0;
  interrupts();

  return ev; // bit0 = SW1 .. bit3 = SW4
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

// 다이얼을 "돌리고 있는지" 판단 (돌리는 동안 계속 지지직 소리를 내려고)
//   20ms 마다 읽은 값이 직전보다 POT_MOVE_MIN 이상 바뀌면 돌리는 중으로 본다.
//   8 번 평균을 내도 손대지 않을 때 1 ~ 2 정도는 흔들리므로 3 부터 움직임으로 친다.
const int POT_MOVE_MIN = 3;

int radio_ch = 1;              // 지금 무전 채널 (1 ~ 8)
unsigned long pot_read_ms = 0; // 마지막으로 가변저항을 읽은 시각
int pot_last = 0;              // 직전에 읽은 값 (움직임 비교용)
unsigned long pot_move_ms = 0; // 마지막으로 다이얼이 움직인 시각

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

  int adc = read_pot();

  // 직전 값과 차이 (절댓값)
  int diff = adc - pot_last;
  if (diff < 0) {
    diff = -diff;
  }
  if (diff >= POT_MOVE_MIN) {
    pot_move_ms = millis(); // 돌리는 중
  }
  pot_last = adc;

  return update_channel(adc);
}

// 다이얼을 지금 돌리고 있는가 (마지막 움직임 뒤 150ms 까지는 돌리는 중으로 본다)
//   20ms 사이에 조금 덜 움직여도 소리가 끊기지 않게 여유를 둔다
bool pot_turning() {
  return millis() - pot_move_ms < 150;
}

// ── LED 신호등 ────────────────────────────────────────
// +5V -> 220옴 -> LED(긴 다리) -> LED(짧은 다리) -> 핀   (강의 자료와 같은 Active Low)
// 핀이 LOW 면 전류가 흘러 켜지고, HIGH 면 양쪽이 5V 라 꺼진다
//   -> 강의의 led_write 처럼 값을 뒤집어서 내보낸다
const int RED_PIN = A3;    // 정지
const int YELLOW_PIN = A4; // 시동 끄기 · 운전자 하차
const int GREEN_PIN = A5;  // 통과 허가

// 신호등 모드 : 지금 어떻게 켜져 있어야 하는지를 변수 하나로 관리한다
const byte LIGHT_OFF = 0;       // 모두 끔
const byte LIGHT_RED = 1;       // 빨강 (검문 1단계 : 정지)
const byte LIGHT_YELLOW = 2;    // 노랑 (검문 2단계 : 시동 끄기, 하차)
const byte LIGHT_GREEN = 3;     // 초록 (통과 허가)
const byte LIGHT_RED_BLINK = 4; // 빨강 빠른 점멸 (정지 불응, 비상)
const byte LIGHT_ALL_BLINK = 5; // 3개 동시 점멸 (통신 두절)

const unsigned long RED_BLINK_MS = 100;  // 빨강 빠른 점멸 : 100ms 마다 켜짐/꺼짐
const unsigned long ALL_BLINK_MS = 500;  // 전체 점멸 : 500ms 마다 켜짐/꺼짐
const unsigned long FIRE_FLASH_MS = 150; // 사격 : 3개가 순간 켜져 있는 시간

byte light_mode = LIGHT_OFF;
unsigned long light_toggle_ms = 0; // 점멸 : 마지막으로 바꾼 시각
bool light_blink_on = false;       // 점멸 : 지금 켜진 차례인가
unsigned long fire_flash_end = 0;  // 사격 번쩍임이 끝나는 시각 (0 = 번쩍임 없음)

// LED 3개를 한 번에 정한다 (true = 켜기)
// 회로가 Active Low 라서 켜기 = LOW, 끄기 = HIGH 로 뒤집어 내보낸다
void light_write(bool red, bool yellow, bool green) {
  digitalWrite(RED_PIN, red ? LOW : HIGH);
  digitalWrite(YELLOW_PIN, yellow ? LOW : HIGH);
  digitalWrite(GREEN_PIN, green ? LOW : HIGH);
}

void light_begin() {
  // 출력으로 바꾸기 전에 꺼진 값(HIGH)부터 써 둔다
  //   pinMode 를 먼저 하면 잠깐 LOW 가 나가서 LED 가 한 번 번쩍인다 (12차시 릴레이와 같은 이유)
  light_write(false, false, false);
  pinMode(RED_PIN, OUTPUT);
  pinMode(YELLOW_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
}

// 신호등 모드를 바꾼다. 실제로 켜고 끄는 일은 light_update() 가 한다
void light_set(byte mode) {
  light_mode = mode;
  light_blink_on = true; // 점멸은 켜진 상태부터 시작
  light_toggle_ms = millis();
}

// 사격 : 3개를 FIRE_FLASH_MS 동안 켰다가 원래 모드로 돌아간다
void light_fire_flash() {
  fire_flash_end = millis() + FIRE_FLASH_MS;
}

// loop 에서 계속 부른다. delay 없이 millis 로 점멸 박자를 맞춘다
//   (나중에 Timer1 20ms 게임 틱이 생기면 박자를 틱에 맞출 수 있다)
void light_update() {
  unsigned long now = millis();

  // 사격 번쩍임이 진행 중이면 다른 모드보다 먼저
  if (fire_flash_end != 0) {
    if ((long)(now - fire_flash_end) < 0) {
      light_write(true, true, true);
      return;
    }
    fire_flash_end = 0; // 끝 -> 아래에서 원래 모드로 돌아감
  }

  // 점멸 모드면 정해진 간격마다 켜짐/꺼짐을 뒤집는다
  if (light_mode == LIGHT_RED_BLINK || light_mode == LIGHT_ALL_BLINK) {
    unsigned long interval = (light_mode == LIGHT_RED_BLINK) ? RED_BLINK_MS : ALL_BLINK_MS;
    if (now - light_toggle_ms >= interval) {
      light_toggle_ms = now;
      light_blink_on = !light_blink_on;
    }
  }

  switch (light_mode) {
  case LIGHT_RED:
    light_write(true, false, false);
    break;
  case LIGHT_YELLOW:
    light_write(false, true, false);
    break;
  case LIGHT_GREEN:
    light_write(false, false, true);
    break;
  case LIGHT_RED_BLINK:
    light_write(light_blink_on, false, false);
    break;
  case LIGHT_ALL_BLINK:
    light_write(light_blink_on, light_blink_on, light_blink_on);
    break;
  default:
    light_write(false, false, false);
    break; // LIGHT_OFF
  }
}

// ── 서보 (SG90) : 차단기 ──────────────────────────────
// 갈색 -> 어댑터 - (= UNO GND 공통), 빨강 -> 어댑터 +5V, 주황 -> D9
//
// 펄스 만드는 방법 : Timer1 하드웨어 PWM (10차시 "하드웨어 PWM : Timer1 -> D9(OC1A)")
//   타이머가 D9 를 직접 HIGH/LOW 로 바꾸므로 한 번 설정하면 CPU 가 할 일이 없다.
//   10차시 실습처럼 인터럽트에서 핀을 바꾸면, NeoPixel show() 가 인터럽트를
//   잠깐 끌 때 펄스가 길어져 차단기가 떨린다 -> 그래서 하드웨어 PWM 을 쓴다.
//
// 주기 20ms (50Hz) 만들기 : 11차시 실습 3 의 Fast PWM 모드 14 와 같은 설정
//   16MHz / 분주 8 = 2MHz -> 한 칸 0.5us (1us = 2칸)
//   20ms = 20000us = 40000칸 -> ICR1 = 40000 - 1 = 39999
//   펄스 폭 : OCR1A = us x 2   (예 : 1500us -> 3000)
const int SERVO_PIN = 9;        // D9 = PB1 = OC1A (Timer1 출력 핀이라 바꿀 수 없음)
const int PULSE_MIN = 500;      // 0도   펄스 폭 (us)  10차시와 같은 값
const int PULSE_MAX = 2400;     // 180도 펄스 폭 (us)
const int GATE_OPEN_DEG = 90;   // 차단기 열림 (막대 올림) : 조립 후 맞추기
const int GATE_CLOSE_DEG = 180; // 차단기 닫힘 (막대 내림) : 조립 후 맞추기

bool gate_is_open = false; // 지금 차단기가 열려 있는가

// 각도(0 ~ 180) -> 펄스 폭 -> OCR1A  (10차시 servo_write 와 같은 계산)
void servo_write(int angle) {
  if (angle < 0) {
    angle = 0;
  }
  if (angle > 180) {
    angle = 180;
  }

  // 0도 = 500us, 180도 = 2400us 사이를 비례로 나눈다
  //   long 으로 계산 : 180 x 1900 = 342000 은 int(최대 32767) 를 넘는다
  long us = PULSE_MIN + (long)angle * (PULSE_MAX - PULSE_MIN) / 180;

  OCR1A = us * 2; // 1us = 2칸. 16비트 레지스터지만 avr-gcc 가 알아서 나눠 쓴다
}

void servo_begin() {
  pinMode(SERVO_PIN, OUTPUT); // OC1A 가 핀으로 나가려면 출력이어야 한다 (11차시와 같음)

  noInterrupts();
  // 아두이노 코어가 Timer1 을 analogWrite 용으로 미리 설정해 두었으므로
  // = 로 통째로 덮어쓴다 (| 로 더하면 원래 비트가 남는다)
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  ICR1 = 39999;                // TOP : 20ms 주기
  servo_write(GATE_CLOSE_DEG); // 출력 켜기 전에 첫 펄스 폭부터 정해 둔다

  // 모드 14 (Fast PWM, TOP = ICR1) : WGM13 WGM12 WGM11 = 1 1 1, WGM10 = 0
  // COM1A1 = 1 : 0 에서 HIGH, OCR1A 와 같아지면 LOW (비반전 출력)
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); // CS11 = 분주 8, 여기서 타이머 시작
  interrupts();

  gate_is_open = false;
}

// 차단기 함수 : 게임 코드에서는 각도 대신 이 함수들을 부른다
void gate_open() {
  servo_write(GATE_OPEN_DEG);
  gate_is_open = true;
}

void gate_close() {
  servo_write(GATE_CLOSE_DEG);
  gate_is_open = false;
}

// ── 초음파 센서 (HC-SR04) : 차량 거리 ─────────────────
// VCC -> UNO 5V, GND -> GND
// Trig -> D12,  Echo -> 1kΩ -> D12   (1핀 모드 : 둘을 한 핀에 묶는다)
//
// 9차시는 Trig(A4), Echo(D12) 2핀이지만 핀이 모자라 D12 하나로 번갈아 쓴다.
//   1. D12 를 출력으로 -> Trig 에 10us HIGH  (9차시와 같음)
//   2. 바로 D12 를 입력으로 바꾼다           (추가한 부분)
//   3. Echo 가 HIGH 인 시간을 pulseIn 으로 잰다 (9차시와 같음)
//   4. 거리 (cm) = t / 58                     (9차시와 같음)
// Echo 가 HIGH 로 올라오는 건 Trig 후 약 0.5ms 뒤라 2 번에서 바꿀 시간이 충분하다.
// 1kΩ : D12 가 출력일 때 Echo 와 부딪혀도 전류를 5mA 이하로 막는다.
//
// D12 = PB4 는 PCINT 그룹 0 이지만 PCMSK0 에 PCINT4 를 켜지 않았으므로
// 스위치 인터럽트(PCINT0_vect)와 상관없다.
const int SONAR_PIN = 12;                    // D12 = PB4 : Trig + Echo
const unsigned long SONAR_TIMEOUT_US = 25000; // 약 4.3m. 이보다 길면 포기 (9차시와 같음)
const unsigned long SONAR_INTERVAL_MS = 60;  // 측정 간격 60ms 이상 (9차시)

float sonar_buf[3] = {-1, -1, -1}; // 최근 측정값 3개 (중앙값용)
byte sonar_idx = 0;                // 다음에 채울 칸
unsigned long sonar_read_ms = 0;   // 마지막으로 잰 시각
float car_distance = -1;           // 최종 거리 (cm). 못 재면 -1

// 거리 (cm) 를 한 번 잰다. 범위를 벗어나면 -1  (9차시 예제 2 read_distance)
float read_distance() {
  // 1. Trig : 출력으로 바꾸고 10us HIGH
  digitalWrite(SONAR_PIN, LOW);
  pinMode(SONAR_PIN, OUTPUT);
  delayMicroseconds(2);
  digitalWrite(SONAR_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_PIN, LOW);

  // 2. 바로 입력으로 바꿔서 Echo 를 받을 준비
  //    (직전에 LOW 를 써 뒀으므로 내부 풀업 없이 그냥 입력이 된다)
  pinMode(SONAR_PIN, INPUT);

  // 3. Echo 가 HIGH 인 시간
  unsigned long t = pulseIn(SONAR_PIN, HIGH, SONAR_TIMEOUT_US);
  if (t == 0) {
    return -1; // 제한시간 안에 안 돌아옴
  }
  return t / 58.0; // 4. 거리 (cm)
}

// 세 값 중 가운데 값. 하나가 튀어도 무시된다
float median3(float a, float b, float c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) { return b; }
  if ((b <= a && a <= c) || (c <= a && a <= b)) { return a; }
  return c;
}

// loop 에서 계속 부른다. SONAR_INTERVAL_MS 마다 한 번 재고, 새 값이 나오면 true
//   한 번 재는 데 최대 25ms 걸리므로 3번을 한꺼번에 재지 않고
//   60ms 마다 1번씩 재서 "최근 3개"의 중앙값을 쓴다
bool sonar_update() {
  if (millis() - sonar_read_ms < SONAR_INTERVAL_MS) {
    return false;
  }
  sonar_read_ms = millis();

  sonar_buf[sonar_idx] = read_distance();
  sonar_idx = (sonar_idx + 1) % 3;

  car_distance = median3(sonar_buf[0], sonar_buf[1], sonar_buf[2]);
  return true;
}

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

// ── 윈치 : 초음파 거리를 보고 차량을 끌어오고 / 되돌린다 ──
// 줄을 고리로 걸어서 정회전 = 차가 위병소로, 역회전 = 차가 출발점으로.
// 실제 방향이 반대면 전원을 끄고 모터 선 2 개를 맞바꾼다 (11차시와 같음).
//
// 멈추는 기준은 시간이 아니라 초음파 거리 -> 줄이 조금 미끄러져도 정지선에서 멈춘다.
// 방향을 바꿀 때는 먼저 멈추고 잠깐 쉰 뒤 바꾼다 (11차시 주의사항 : 정회전 -> 정지 -> 역회전)
const float WINCH_STOP_CM = 8.0;           // 정지선 (HC-SR04 는 2cm 안쪽을 못 잰다)
const float WINCH_HOME_CM = 40.0;          // 출발점 (이보다 멀어지면 도착)
const unsigned long WINCH_PAUSE_MS = 300;  // 방향 바꾸기 전 쉬는 시간
const unsigned long WINCH_TIMEOUT_MS = 15000; // 이 시간 안에 못 가면 멈춘다 (줄 걸림, 모터 막힘 보호)
// 윈치 속도 (%). 빠르면 드럼이 줄 위에서 헛돈다. 너무 낮으면 마찰 때문에 출발을 못 한다 (11차시)
const int WINCH_SPEED = 40;

const byte WINCH_IDLE = 0;     // 멈춤
const byte WINCH_WAIT = 1;     // 출발 전 잠깐 쉬는 중
const byte WINCH_APPROACH = 2; // 위병소로 끌어오는 중
const byte WINCH_RETURN = 3;   // 출발점으로 되돌리는 중

byte winch_state = WINCH_IDLE;
byte winch_next = WINCH_IDLE;      // WAIT 가 끝나면 시작할 동작
int winch_speed = 100;             // 속도 (%)
unsigned long winch_ms = 0;        // 지금 상태를 시작한 시각

// 명령 : 위병소로 끌어오기 / 출발점으로 되돌리기. 일단 멈추고 WINCH_PAUSE_MS 뒤에 출발
void winch_start(byte dir, int percent) {
  motor_stop();
  winch_next = dir;
  winch_speed = percent;
  winch_state = WINCH_WAIT;
  winch_ms = millis();
}
void winch_approach(int percent) { winch_start(WINCH_APPROACH, percent); }
void winch_return(int percent) { winch_start(WINCH_RETURN, percent); }

// 명령 : 즉시 정지 (수상 차량 보고 성공 등)
void winch_brake() {
  motor_brake();
  winch_state = WINCH_IDLE;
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
    motor_stop();
    winch_state = WINCH_IDLE;
    Serial.println("[winch] timeout");
    return;
  }

  // car_distance : 초음파 최근 3개 중앙값. -1 (못 잼) 이면 판단하지 않는다
  if (car_distance < 0) {
    return;
  }
  if (winch_state == WINCH_APPROACH && car_distance <= WINCH_STOP_CM) {
    winch_brake(); // 정지선 도착 -> 바로 멈춤
    Serial.println("[winch] arrived");
  } else if (winch_state == WINCH_RETURN && car_distance >= WINCH_HOME_CM) {
    motor_stop();
    winch_state = WINCH_IDLE;
    Serial.println("[winch] home");
  }
}

// ── 부저 (수동 부저) : 효과음 ─────────────────────────
// D10 -> 220옴 -> 부저(+),  부저(-) -> GND
//   6차시 회로도는 핀에 직접 연결이지만 220옴을 직렬로 넣었다.
//   직접 연결하면 핀이 뒤집힐 때마다 큰 전류가 흘러 같은 포트 B 의 SW3(D11), SW4(D13) 가
//   흔들려서 누르지 않은 스위치가 눌린 걸로 읽혔다. 220옴으로 전류를 약 20mA 이하로 제한한다.
//
// 6차시 예제처럼 CTC 모드 + 비교 일치 ISR 에서 부저 핀을 직접 뒤집는다.
//   6차시는 Timer1 이지만 우리는 Timer1 을 서보가 쓰므로 Timer2 를 쓴다.
//   (6차시 첫 예제도 Timer0 을 아두이노가 써서 Timer2 로 바꿔 썼다)
//   D10 은 Timer2 출력핀(OC2A = D11, OC2B = D3)이 아니라서 ISR 에서 뒤집는다.
//
// 부저 주파수 = 16MHz / (2 x 분주 x (1 + OCR2A))     (6차시와 같은 공식)
// OCR2A       = 16MHz / (2 x 분주 x 주파수) - 1
//   Timer2 는 8비트라 OCR2A 가 0 ~ 255 까지만 된다. 그래서 분주를 둘로 나눠 쓴다.
//     분주 64  : 16MHz / (2 x 64)  = 125000 -> 500Hz 이상    (예 1000Hz -> 124)
//     분주 256 : 16MHz / (2 x 256) = 31250  -> 약 123 ~ 500Hz (예 150Hz  -> 207)
const int BUZZER_PIN = 10; // D10 = PB2

// 잡음 모드 (총성, 채널 잡음)
//   보통 : ISR 이 불릴 때마다 뒤집는다          -> 일정한 음 ("삐-")
//   잡음 : 뒤집을지 말지를 무작위로 정한다       -> 음 높이 없는 잡음 ("쏴아", "치직")
//
// 잡음 밀도 (1 ~ 4) : 빠르기는 그대로 두고 "뒤집는 횟수"를 줄인다
//   1 = 1/2 확률로 뒤집기 (꽉 찬 잡음, "탕")
//   2 = 1/4,  3 = 1/8,  4 = 1/16 (듬성듬성, "틱 틱")
//   부저는 소리 크기를 못 바꾸지만, 딸깍거리는 횟수가 줄면 작아지는 것처럼 들린다.
//   (빠르기를 낮춰서 둔하게 하면 잡음이 "부-" 하는 낮은 음처럼 들려서 이 방법을 쓴다)
//
// 구현 : LFSR 의 아래 n 비트가 모두 1 일 때만 뒤집는다 -> 확률 1/2^n
//   noise_mask = 아래 n 비트가 1 인 값  (n=1 -> 0x01, n=2 -> 0x03, n=3 -> 0x07, n=4 -> 0x0F)
//   noise_mask = 0 이면 보통 음
volatile byte noise_mask = 0;
volatile unsigned int lfsr = 0xACE1; // 무작위 값 (0 만 아니면 아무 값이나)

// D10 (PB2) 뒤집기. 두 번 불려야 한 주기 (6차시 ISR(TIMER1_COMPA_vect) 와 같음)
ISR(TIMER2_COMPA_vect) {
  if (noise_mask == 0) {
    PORTB = PORTB ^ (1 << PB2); // 보통 : 항상 뒤집기
    return;
  }

  // LFSR : 오른쪽으로 한 칸 밀고, 밀려 나간 비트가 1 이면 0xB400 과 XOR
  //   이 규칙대로 돌리면 65535 번 동안 같은 패턴이 안 나오는 가짜 난수가 된다
  byte out = lfsr & 1;
  lfsr = lfsr >> 1;
  if (out) {
    lfsr = lfsr ^ 0xB400;
  }

  // 아래 n 비트가 모두 1 일 때만 뒤집기
  if ((lfsr & noise_mask) == noise_mask) {
    PORTB = PORTB ^ (1 << PB2);
  }
}

void buzzer_begin() {
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  noInterrupts();
  // 아두이노가 Timer2 를 PWM 용으로 미리 설정해 두었으므로 = 로 통째로 덮어쓴다
  TCCR2A = (1 << WGM21); // CTC 모드 (TOP = OCR2A)
  TCCR2B = 0;            // 아직 멈춤 (분주는 buzzer_play 에서 정한다)
  TIMSK2 = 0;            // 인터럽트 꺼 둠
  interrupts();
}

// 소리 내기 (6차시 play 와 같은 순서. 주파수를 보고 분주를 고르는 부분만 추가)
//   noise = 0 이면 보통 음, 1 ~ 4 면 그 밀도의 잡음
void buzzer_play(unsigned int freq, byte noise) {
  byte cs;            // 분주 비트
  unsigned long ocr;

  if (freq >= 500) {
    cs = (1 << CS22);               // 분주 64  (Timer2 : CS22 CS21 CS20 = 1 0 0)
    ocr = 125000UL / freq - 1;
  } else {
    cs = (1 << CS22) | (1 << CS21); // 분주 256 (Timer2 : CS22 CS21 CS20 = 1 1 0)
    ocr = 31250UL / freq - 1;
  }
  if (ocr > 255) {
    ocr = 255; // 너무 낮은 음은 가장 낮은 음(약 122Hz)으로
  }

  noInterrupts();
  noise_mask = (1 << noise) - 1; // 0 -> 0x00, 1 -> 0x01, 2 -> 0x03, 3 -> 0x07, 4 -> 0x0F
  TCCR2B = cs;
  OCR2A = ocr;
  TCNT2 = 0;                           // 이미 새 OCR2A 보다 커져 있으면 255 까지 돌기 때문
  TIFR2 = (1 << OCF2A);                // 남아 있던 플래그 지우기 (1 을 써야 지워짐)
  TIMSK2 = TIMSK2 | (1 << OCIE2A);     // 비교 일치 인터럽트 켜기
  interrupts();
}

// 소리 끄기 (6차시 stop 과 같음)
void buzzer_stop() {
  TIMSK2 = TIMSK2 & ~(1 << OCIE2A); // 인터럽트 끄기
  PORTB = PORTB & ~(1 << PB2);      // 부저 핀 LOW
}

// ── 효과음 : (주파수, 길이) 를 순서대로 재생 ──────────
// 주파수 0 = 쉼. buzzer_update() 가 millis 로 시간을 재서 다음 음으로 넘긴다.
// 세 번째 칸 : 0 = 보통 음, 1 ~ 4 = 잡음 밀도 (1 이 가장 꽉 참)
struct Note {
  unsigned int freq; // Hz (0 = 쉼). 잡음이면 잡음의 빠르기
  unsigned int ms;   // 길이
  byte noise;        // 0 = 보통 음, 1 ~ 4 = 잡음
};

// 채널 잡음 : 다이얼을 돌리는 동안 "치이이익" 이어지게 반복 재생한다.
//   밀도를 바꾸면 "다다닥" 끊겨 들려서, 빠르고 꽉 찬 잡음(밀도 1) 하나만 쓴다
const Note SND_STATIC[] = {{6000, 100, 1}};
// 무전 송신 : 군 무전기처럼 "칙 - 삐익 - 칙"
//   스켈치 잡음(칙) -> 낮은 송신음 -> 끝날 때 잡음 꼬리
const Note SND_RADIO[] = {{6000, 50, 1}, {0, 30, 0}, {700, 180, 0}, {0, 30, 0}, {6000, 90, 1}};
// 총성 한 발 : 꽉 찬 잡음으로 "탕" -> 점점 듬성해지며 사라진다 -> 다음 발까지 쉼
//   여러 발은 sound_shot(발 수) 로 이 표를 반복한다
//   크게 들리는 건 꽉 찬 잡음(밀도 1) 구간이라 이 부분을 길게 두고, 꼬리는 짧게 한다
const Note SND_SHOT[] = {{4000, 80, 1}, {4000, 50, 2}, {4000, 40, 3}, {0, 120, 0}};
// 사이렌 : 공습경보처럼 낮은 음에서 천천히 "우우웅~" 올라갔다 내려오기 반복
//   350 -> 700Hz 를 25Hz 씩 60ms 마다 올리고 다시 내린다 (한 번 왕복 약 1.7초)
const Note SND_SIREN[] = {
    {350, 60, 0}, {375, 60, 0}, {400, 60, 0}, {425, 60, 0}, {450, 60, 0}, {475, 60, 0},
    {500, 60, 0}, {525, 60, 0}, {550, 60, 0}, {575, 60, 0}, {600, 60, 0}, {625, 60, 0},
    {650, 60, 0}, {675, 60, 0}, {700, 60, 0}, {675, 60, 0}, {650, 60, 0}, {625, 60, 0},
    {600, 60, 0}, {575, 60, 0}, {550, 60, 0}, {525, 60, 0}, {500, 60, 0}, {475, 60, 0},
    {450, 60, 0}, {425, 60, 0}, {400, 60, 0}, {375, 60, 0}};
// 코골이 반복
const Note SND_SNORE[] = {{150, 600, 0}, {0, 300, 0}, {200, 300, 0}, {0, 800, 0}};

// 배열 칸 수 (전체 바이트 / 한 칸 바이트)
#define SND_LEN(x) (sizeof(x) / sizeof(x[0]))

const Note* snd_seq = 0;      // 지금 재생 중인 효과음 (0 = 없음)
byte snd_len = 0;             // 효과음 칸 수
byte snd_idx = 0;             // 지금 몇 번째 칸
bool snd_loop = false;        // 끝나면 처음부터 다시 (사이렌, 코골이)
byte snd_repeat = 0;          // 끝난 뒤 몇 번 더 반복할지 (총성 여러 발)
unsigned long snd_step_ms = 0; // 지금 칸을 시작한 시각

// 지금 칸의 음을 낸다
void snd_play_step() {
  if (snd_seq[snd_idx].freq == 0) {
    buzzer_stop(); // 쉼
  } else {
    buzzer_play(snd_seq[snd_idx].freq, snd_seq[snd_idx].noise);
  }
  snd_step_ms = millis();
}

// 효과음 시작. 재생 중인 소리가 있으면 끊고 바로 바뀐다
//   예) sound_start(SND_RADIO, SND_LEN(SND_RADIO), false);
void sound_start(const Note* seq, byte len, bool loop) {
  snd_seq = seq;
  snd_len = len;
  snd_loop = loop;
  snd_repeat = 0;
  snd_idx = 0;
  snd_play_step();
}

// 총성 n 발 (예 : 경고사격 1발, 조준사격 3발)
void sound_shot(byte n) {
  if (n == 0) {
    return;
  }
  sound_start(SND_SHOT, SND_LEN(SND_SHOT), false);
  snd_repeat = n - 1; // 첫 발은 지금 나가므로 남은 발 수
}

// 효과음 끄기 (반복 중인 사이렌, 코골이를 멈출 때)
void sound_off() {
  snd_seq = 0;
  buzzer_stop();
}

// loop 에서 계속 부른다. 지금 칸의 길이가 지나면 다음 칸으로
void buzzer_update() {
  if (snd_seq == 0) {
    return;
  }
  if (millis() - snd_step_ms < snd_seq[snd_idx].ms) {
    return;
  }

  snd_idx = snd_idx + 1;
  if (snd_idx >= snd_len) {
    if (snd_loop) {
      snd_idx = 0; // 처음부터 다시 (계속)
    } else if (snd_repeat > 0) {
      snd_repeat = snd_repeat - 1;
      snd_idx = 0; // 처음부터 다시 (남은 횟수만큼)
    } else {
      sound_off(); // 끝
      return;
    }
  }
  snd_play_step();
}

// ── NeoPixel 링 (16개, RGBW) : HP ─────────────────────
// 링 뒷면 : Data Input -> D6,  Power 5V DC -> UNO 5V,  Power Signal Ground -> GND
//   7차시는 Data In 을 A4 에 연결하지만 A4 는 노랑 LED 라서 D6 을 쓴다.
//   전원은 7차시처럼 UNO 5V. 밝기를 낮게(최대 48) 두어 16칸을 켜도 약 60mA 라 USB 로 충분하다.
//   데이터와 전원이 모두 UNO 에서 나오므로 "전원 없는 NeoPixel 에 신호가 들어가는" 일이 없다.
//
// 링은 G, R, B, W 순서로 받지만 NEO_GRBW 를 알려 주면 라이브러리가 맞춰 준다 (7차시)
//   -> 코드에서는 Color(빨강, 초록, 파랑, 흰색) 순서로 적는다.
// show() 는 16칸 x 32비트를 보내는 약 0.6ms 동안 인터럽트를 끈다 -> 바뀔 때만 부른다.
// NeoPixel 은 HP 만 표시한다 (정리 문서 3-10).
const int NEO_PIN = 6;     // D6 (PD6)
const int HP_MAX = 16;     // HP = 링의 LED 개수
const byte NEO_BRIGHT = 48; // 밝기 (0 ~ 255). USB 전원 부담을 줄이려고 낮게
const unsigned long HP_FLASH_MS = 120; // 깎인 칸 깜박이는 간격

Adafruit_NeoPixel ring(HP_MAX, NEO_PIN, NEO_GRBW + NEO_KHZ800);

int hp = HP_MAX;               // 지금 HP (0 ~ 16)
int hp_lost_to = 0;            // 깜박일 칸 : hp ~ hp_lost_to - 1 (방금 깎인 칸)
byte hp_flash_count = 0;       // 남은 깜박임 횟수 (켜짐/꺼짐 바뀔 때마다 1 씩 줄어듦)
bool hp_flash_on = false;      // 깎인 칸이 지금 켜진 차례인가
unsigned long hp_flash_ms = 0;

// HP 에 따른 색 : 11 ~ 16 초록, 6 ~ 10 노랑, 1 ~ 5 빨강
uint32_t hp_color() {
  //                       R           G           B  W
  if (hp > 10) { return ring.Color(0, NEO_BRIGHT, 0, 0); }
  if (hp > 5) { return ring.Color(NEO_BRIGHT, NEO_BRIGHT, 0, 0); }
  return ring.Color(NEO_BRIGHT, 0, 0, 0);
}

// 링에 HP 를 그린다 (7차시 예제 3 처럼 칸마다 setPixelColor 후 show)
void hp_show() {
  uint32_t color = hp_color();
  uint32_t lost = ring.Color(NEO_BRIGHT, 0, 0, 0); // 깎인 칸은 빨강으로 깜박

  for (int i = 0; i < HP_MAX; i++) {
    if (i < hp) {
      ring.setPixelColor(i, color);          // 남은 HP
    } else if (hp_flash_count > 0 && hp_flash_on && i < hp_lost_to) {
      ring.setPixelColor(i, lost);           // 방금 깎인 칸 (깜박 중)
    } else {
      ring.setPixelColor(i, 0);              // 꺼짐
    }
  }
  ring.show(); // show() 를 해야 실제로 링에 전송된다
}

void hp_begin() {
  ring.begin(); // NEO_PIN 을 출력으로 설정
  hp = HP_MAX;
  hp_show();
}

// HP 를 n 칸 깎는다. 0 이 되면 true (근무 실패)
bool hp_damage(int n) {
  int old = hp;
  hp = hp - n;
  if (hp < 0) {
    hp = 0;
  }
  hp_lost_to = old;           // hp ~ old-1 칸이 방금 깎인 칸
  hp_flash_count = 6;         // 켜짐/꺼짐 6 번 = 3 번 깜박
  hp_flash_on = true;
  hp_flash_ms = millis();
  hp_show();
  return hp == 0;
}

// HP 를 꽉 채운다 (새 게임)
void hp_reset() {
  hp = HP_MAX;
  hp_flash_count = 0;
  hp_show();
}

// loop 에서 계속 부른다. 깎인 칸 깜박임을 millis 로 진행 (7차시 예제의 delay 대신)
void hp_update() {
  if (hp_flash_count == 0) {
    return;
  }
  if (millis() - hp_flash_ms < HP_FLASH_MS) {
    return;
  }
  hp_flash_ms = millis();
  hp_flash_on = !hp_flash_on;
  hp_flash_count = hp_flash_count - 1;
  hp_show(); // 바뀔 때만 show
}

// ── 릴레이 (SZH-EK093) : 야간 탐조등 ──────────────────
// 제어 : DC+ -> UNO 5V,  DC- -> UNO GND,  IN -> A0,  트리거 점퍼 H
// 부하 : COM -> 어댑터 +5V,  NO -> 탐조등 레일 -> (220옴 -> LED) x 7개 병렬 -> GND,  NC 비움
//   LED 1개 약 9 ~ 14mA (색에 따라) -> 7개 약 60 ~ 100mA
//   UNO 핀 한계(40mA)로는 못 켜는 양이라 릴레이 + 어댑터 전원으로 켠다
//   NO 에 다는 이유 : UNO 가 꺼지거나 리셋되면 릴레이는 OFF -> 탐조등도 꺼진 상태가 기본 (12차시)
//
// 12차시와 다른 점
//   부하 : 모터 -> LED 탐조등 (모터는 TB6612 가 맡는다)
//   부하 GND : 어댑터 GND 가 이미 UNO GND 와 공통 (서보, 모터 때문). 같은 5V 라 문제없다
//   실제 탐조등(AC 수백 W) 의 축소 모형. 릴레이 접점 구조는 실제와 같다
const int RELAY_PIN = A0;      // 릴레이 IN : A0 (PC0)
const int RELAY_ON = HIGH;     // 점퍼 H : IN 이 HIGH 일 때 ON
const int RELAY_OFF = LOW;     // 점퍼 L 이면 두 값을 서로 바꿈
const unsigned long RELAY_MIN_HOLD_MS = 3000; // 바뀐 뒤 최소 유지 시간 (접점 보호, 12차시 실습 3)

bool relay_state = false;           // 지금 릴레이가 켜져 있는가
unsigned long relay_changed_ms = 0; // 마지막으로 바뀐 시각
bool searchlight_want = false;      // 켜고 싶은 상태 (야간 모드, 테스트 버튼이 정한다)

void relay_write(bool on) { // 12차시 실습 3 과 같음
  relay_state = on;
  relay_changed_ms = millis();
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

void relay_begin() {
  digitalWrite(RELAY_PIN, RELAY_OFF); // 출력으로 바꾸기 전에 꺼진 값부터 (켜지는 순간 '딸깍' 방지)
  pinMode(RELAY_PIN, OUTPUT);
  relay_state = false;
  relay_changed_ms = millis() - RELAY_MIN_HOLD_MS; // 처음 한 번은 바로 바꿀 수 있게
}

// 탐조등 켜기 / 끄기 요청. 실제로 바꾸는 건 searchlight_update() 가 한다
void searchlight_set(bool on) {
  searchlight_want = on;
}

// loop 에서 계속 부른다. 마지막으로 바뀐 뒤 3초가 지나야 다시 바꾼다 (12차시 실습 3)
//   -> 버튼을 빠르게 연타하거나 밝기가 경계에서 흔들려도 릴레이가 '딸깍딸깍' 떨지 않는다
void searchlight_update() {
  if (searchlight_want == relay_state) {
    return;
  }
  if (millis() - relay_changed_ms >= RELAY_MIN_HOLD_MS) {
    relay_write(searchlight_want);
    Serial.println(relay_state ? "[light] ON" : "[light] OFF");
  }
}

// ── 조도센서 (GL5528) : 경례, 야간모드 ─────────────────
// 5V -> GL5528 -> A2 -> 10k옴 -> GND   (5차시 전압 분배. 밝을수록 값이 크다)
//   ADC 는 저항이 아니라 전압을 읽으므로 고정 저항과 직렬로 이어 저항 변화를 전압 변화로 바꾼다.
//   5차시는 A3 이지만 A3 는 빨강 LED 라서 A2 를 쓴다.
//
// 어두움 / 밝음 판단 : 기준값 2 개 (12차시 실습 3 과 같은 히스테리시스)
//   DARK_LEVEL 보다 작아지면 어두움, LIGHT_LEVEL 보다 커지면 밝음, 그 사이는 그대로
//   두 값은 시리얼에 찍힌 값을 보고 가렸을 때와 뗐을 때의 중간쯤으로 맞춘다 (5차시)
//
// 가린 시간으로 두 가지를 구분한다 (정리 문서 3-6, 3-7)
//   짧게 (2초 이내) 가렸다 떼면     -> 경례 (주간에만)
//   3초 넘게 계속 어두우면          -> 야간모드 시작 -> 탐조등 ON
//   야간모드에서 3초 넘게 계속 밝으면 -> 야간모드 해제 -> 탐조등 OFF
// 탐조등 빛이 조도센서에 닿으면 켜졌다 꺼졌다를 반복하므로 센서는 탐조등 반대쪽에 둔다.
const int CDS_PIN = A2;                     // PC2 - ADC2
const int DARK_LEVEL = 350;                 // 이보다 작아지면 어두움
const int LIGHT_LEVEL = 450;                // 이보다 커지면 밝음
const unsigned long CDS_INTERVAL_MS = 50;   // 읽는 간격
const unsigned long SALUTE_MAX_MS = 2000;   // 이보다 짧게 가리면 경례
const unsigned long NIGHT_ON_MS = 3000;     // 이보다 오래 어두우면 야간모드
const unsigned long NIGHT_OFF_MS = 3000;    // 야간모드에서 이보다 오래 밝으면 해제

int cds_value = 0;               // 최근 밝기 (0 ~ 1023)
bool is_dark = false;            // 지금 어두운가 (히스테리시스 적용)
bool night_mode = false;         // 야간모드인가
bool salute_event = false;       // 경례 깃발 (게임 코드가 salute_take() 로 꺼내 간다)
unsigned long dark_since = 0;    // 어두워진 시각
unsigned long light_since = 0;   // 밝아진 시각
unsigned long cds_read_ms = 0;

// 8 번 읽어서 평균 (가변저항 read_pot 과 같은 방식)
int read_cds() {
  int sum = 0;
  for (int i = 0; i < 8; i++) {
    sum = sum + analogRead(CDS_PIN);
  }
  return (sum + 4) / 8;
}

void cds_begin() {
  cds_value = read_cds();
  is_dark = (cds_value < DARK_LEVEL);
  dark_since = millis();
  light_since = millis();
}

// 경례 깃발 꺼내기 : 경례가 있었으면 true 를 한 번만 돌려준다
bool salute_take() {
  if (salute_event) {
    salute_event = false;
    return true;
  }
  return false;
}

// loop 에서 계속 부른다
void cds_update() {
  if (millis() - cds_read_ms < CDS_INTERVAL_MS) {
    return;
  }
  cds_read_ms = millis();
  unsigned long now = millis();

  cds_value = read_cds();

  // ① 어두움 / 밝음 바뀌는 순간 (기준값 2 개)
  if (!is_dark && cds_value < DARK_LEVEL) {
    is_dark = true;
    dark_since = now;
  } else if (is_dark && cds_value > LIGHT_LEVEL) {
    is_dark = false;
    light_since = now;

    // 짧게 가렸다 뗐으면 경례. 야간에는 경례 생략 (정리 문서 3-6)
    if (!night_mode && now - dark_since < SALUTE_MAX_MS) {
      salute_event = true;
      Serial.println("[cds] salute");
    }
  }

  // ② 오래 어두우면 야간모드 시작
  //   (차량이 없을 때만이라는 조건은 게임 흐름(FSM) 에서 붙인다)
  if (!night_mode && is_dark && now - dark_since >= NIGHT_ON_MS) {
    night_mode = true;
    searchlight_set(true);
    Serial.println("[cds] night ON");
  }

  // ③ 야간모드에서 오래 밝으면 해제
  if (night_mode && !is_dark && now - light_since >= NIGHT_OFF_MS) {
    night_mode = false;
    searchlight_set(false);
    Serial.println("[cds] night OFF");
  }
}

// ── 온습도센서 (DHT22) : 혹서기 온열지수 ──────────────
// keyestudio 모듈 : S -> D4,  VCC -> UNO 5V,  GND -> GND
//   모듈 기판에 풀업 저항이 있어 따로 달지 않는다 (8차시와 같음)
//
// 8차시와 다른 점
//   데이터 핀 : A5 -> D4       A5 는 초록 LED
//   읽는 간격 : delay(2000) -> millis 로 2초마다   delay 를 쓰면 게임 전체가 멈춘다
//
// 열지수 (체감온도) : 라이브러리의 computeHeatIndex(온도, 습도, false)  false = 섭씨
//   (NOAA 기준. 실제 군에서 쓰는 WBGT 의 근사값이다 -> 보고서에 적기)
//
// 단계 (정리 문서 3-9)
//   0 정상 : 27 미만,  1 주의 : 27 ~ 32,  2 경고 : 32 ~ 41,  3 위험 : 41 이상
//   경계에서 왔다 갔다 하지 않게 내려갈 때는 0.5도 더 내려가야 한다 (히스테리시스)
const int DHT_PIN = 4;                     // D4 (PD4)
const unsigned long DHT_INTERVAL_MS = 2000; // DHT22 는 2초보다 자주 읽으면 안 된다 (8차시)
const float HEAT_TH[3] = {27.0, 32.0, 41.0}; // 1, 2, 3 단계로 올라가는 기준 (도)
const float HEAT_MARGIN = 0.5;               // 내려갈 때 여유

DHT dht(DHT_PIN, DHT22);

float air_temp = NAN;       // 온도 (도). 아직 못 읽었으면 NAN
float air_humi = NAN;       // 습도 (%)
float heat_index = NAN;     // 열지수 (도)
byte heat_level = 0;        // 0 정상, 1 주의, 2 경고, 3 위험
unsigned long dht_read_ms = 0;

// 시연용 가짜 값 : PC 가 $SIM,온도,습도 를 보내면 센서 대신 이 값을 쓴다 (UART 만들 때 연결)
bool sim_active = false;
float sim_temp = 0;
float sim_humi = 0;

// 단계가 바뀔 때 알림음 : "삐 삐 삐"
const Note SND_HEAT[] = {{900, 150, 0}, {0, 100, 0}, {900, 150, 0}, {0, 100, 0}, {900, 150, 0}};

void heat_set_sim(float t, float h) { // 가짜 값 켜기
  sim_active = true;
  sim_temp = t;
  sim_humi = h;
}

void heat_clear_sim() { // 가짜 값 끄기 -> 다시 센서 값
  sim_active = false;
}

// 열지수로 단계를 정한다. 단계가 바뀌었으면 true
bool update_heat_level(float hi) {
  byte old = heat_level;

  // 올라가기 : 다음 단계 기준 이상이면
  while (heat_level < 3 && hi >= HEAT_TH[heat_level]) {
    heat_level = heat_level + 1;
  }
  // 내려가기 : 지금 단계 기준보다 HEAT_MARGIN 더 아래로 가야
  while (heat_level > 0 && hi < HEAT_TH[heat_level - 1] - HEAT_MARGIN) {
    heat_level = heat_level - 1;
  }
  return heat_level != old;
}

// loop 에서 계속 부른다. 2초마다 읽고, 새 값을 읽었으면 true
bool dht_update() {
  if (millis() - dht_read_ms < DHT_INTERVAL_MS) {
    return false;
  }
  dht_read_ms = millis();

  float t, h;
  if (sim_active) {
    t = sim_temp;
    h = sim_humi;
  } else {
    h = dht.readHumidity();    // 습도 (%)
    t = dht.readTemperature(); // 온도 (섭씨)
    // 읽기에 실패하면 NAN (숫자가 아님) 이 돌아온다 -> 이전 값 유지 (8차시)
    if (isnan(h) || isnan(t)) {
      Serial.println("[dht] read fail");
      return false;
    }
  }

  air_temp = t;
  air_humi = h;
  heat_index = dht.computeHeatIndex(t, h, false);

  if (update_heat_level(heat_index)) {
    sound_start(SND_HEAT, SND_LEN(SND_HEAT), false); // 단계 바뀜 알림
    // 나중에 : PC 에 단계 변경 알림
  }
  return true;
}

void setup() {
  Serial.begin(9600);
  dht.begin();
  sw_begin();
  light_begin();
  servo_begin();
  buzzer_begin();
  motor_begin();
  relay_begin();
  cds_begin();
  hp_begin();

  // 켜자마자 다이얼 위치의 채널로 시작 (처음엔 히스테리시스 없이 바로 계산)
  pot_last = read_pot();
  radio_ch = pot_last / CH_WIDTH + 1;
  pot_move_ms = millis() - 1000; // 켜자마자 "돌리는 중" 으로 잘못 보지 않게 1초 전으로
}

void loop() {
  if (pot_update()) {
    Serial.print("[테스트] ch "); // 채널이 바뀐 순간 확인용
    Serial.println(radio_ch);
    // 나중에 : PC 에 현재 채널 알림
  }

  // 다이얼을 돌리는 동안 "지지직" 계속, 멈추면 끄기
  //   다른 효과음(총성, 무전, 사이렌)이 나고 있으면 끼어들지 않는다
  if (pot_turning()) {
    if (snd_seq == 0) {
      sound_start(SND_STATIC, SND_LEN(SND_STATIC), true); // 반복 재생
    }
  } else if (snd_seq == SND_STATIC) {
    sound_off();
  }

  light_update();
  buzzer_update();

  // 초음파 거리 갱신 -> 윈치가 그 거리를 보고 멈춘다
  bool new_dist = sonar_update();
  winch_update();

  hp_update();          // HP 깎인 칸 깜박임
  cds_update();         // 조도센서 -> 경례, 야간모드 -> 탐조등 요청
  searchlight_update(); // 탐조등 요청을 릴레이로 (최소 유지 3초)

  // ── [테스트] 조도센서 값 (0.5초마다) ── (FSM 만들면 지울 것)
  static unsigned long cds_print_ms = 0;
  if (millis() - cds_print_ms >= 500) {
    cds_print_ms = millis();
    Serial.print("CDS : ");
    Serial.print(cds_value);
    Serial.print(is_dark ? "  dark" : "  light");
    Serial.println(night_mode ? "  NIGHT" : "  DAY");
  }
  if (salute_take()) {
    Serial.println("salute!"); // 게임에서는 장성 차량 앞에서 경례 판정
  }

  // ── [테스트] SW1 차단기, SW2 윈치 끌어오기, SW3 윈치 되돌리기, SW4 총성 + 윈치 브레이크 ──
  //    (FSM 만들면 지울 것)
  byte ev = sw_take();

  if (ev & 0x01) {
    if (gate_is_open) {
      gate_close();
      Serial.println("gate close");
    } else {
      gate_open();
      Serial.println("gate open");
    }
  }
  if (ev & 0x02) {
    winch_approach(WINCH_SPEED);
    Serial.println("winch approach");
  }
  if (ev & 0x04) {
    winch_return(WINCH_SPEED);
    Serial.println("winch return");
  }
  if (ev & 0x08) {
    sound_shot(3); // 3발
    light_fire_flash();
    winch_brake(); // 사격 -> 차량 즉시 정지
    Serial.println("shot x3 + brake");

    // [테스트] HP 1칸 깎기, 0 이 되면 다시 채우기
    if (hp_damage(1)) {
      Serial.println("HP 0 -> reset");
      hp_reset();
    } else {
      Serial.print("HP : ");
      Serial.println(hp);
    }
  }

  // ── [테스트] 온습도 + 열지수 출력 (2초마다) ── (FSM 만들면 지울 것)
  if (dht_update()) {
    Serial.print("Temp : ");
    Serial.print(air_temp, 1);
    Serial.print(" C  Humi : ");
    Serial.print(air_humi, 1);
    Serial.print(" %  HeatIndex : ");
    Serial.print(heat_index, 1);
    Serial.print(" C  Level : ");
    Serial.println(heat_level);
  }

  // ── [테스트] 초음파 거리 출력 ── (FSM 만들면 지울 것)
  if (new_dist) {
    Serial.print("Distance : ");
    Serial.print(car_distance, 1);
    Serial.println(" cm");
  }
}
