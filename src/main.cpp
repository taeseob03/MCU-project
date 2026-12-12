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

void setup() {
  Serial.begin(9600);
  sw_begin();
  light_begin();
  servo_begin();

  // 켜자마자 다이얼 위치의 채널로 시작 (처음엔 히스테리시스 없이 바로 계산)
  radio_ch = read_pot() / CH_WIDTH + 1;
}

void loop() {
  if (pot_update()) {
    // 나중에 : 부저 "틱", PC 에 현재 채널 알림
  }

  light_update();

  // ── [테스트] 초음파 거리 출력 ── (FSM 만들면 지울 것)
  if (sonar_update()) {
    Serial.print("Distance : ");
    Serial.print(car_distance, 1);
    Serial.println(" cm");
  }

  // ── [테스트] SW1 을 누를 때마다 차단기 열림/닫힘 ── (FSM 만들면 지울 것)
  if (sw_event & 0x01) {
    noInterrupts();
    sw_event = sw_event & ~0x01; // SW1 깃발만 내린다 (ISR 과 같이 쓰는 변수라 인터럽트 끄고)
    interrupts();

    if (gate_is_open) {
      gate_close();
      Serial.println("gate close");
    } else {
      gate_open();
      Serial.println("gate open");
    }
  }
}
