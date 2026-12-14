// ── 서보 (SG90) : 차단기 ──────────────────────────────
// 갈색 -> 어댑터 - (= UNO GND 공통), 빨강 -> 어댑터 +5V, 주황 -> D9
// D9 ~ GND 사이 10k옴 풀다운 : UNO 가 꺼져 있거나 부팅 중일 때 신호선을 LOW 로 붙잡아
//                             잡음 때문에 서보가 튀지 않게 한다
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
#include "gate.h"

const int SERVO_PIN = 9;        // D9 = PB1 = OC1A (Timer1 출력 핀이라 바꿀 수 없음)
const int PULSE_MIN = 500;      // 0도   펄스 폭 (us)  10차시와 같은 값
const int PULSE_MAX = 2400;     // 180도 펄스 폭 (us)
const int GATE_OPEN_DEG = 180; // 차단기 열림 (막대 올림) : 조립한 혼 방향에 맞춤 (180도에서 막대가 선다)
const int GATE_CLOSE_DEG = 90; // 차단기 닫힘 (막대 내림)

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
