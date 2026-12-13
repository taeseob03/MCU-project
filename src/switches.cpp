// ── 스위치 4개 : 인터럽트 (6차시 강의 자료 방식) ────────
#include "switches.h"
#include <avr/interrupt.h>

// 모두 내부 풀업 + Active Low : 안 누르면 HIGH, 누르면 LOW
// SW3(D11), SW4(D13) 는 5V 와의 사이에 10k옴 외부 풀업을 더 달았다 (부저 옆이라 잡음 대비)
const int SW1_PIN = 2;  // 차단기 개방/차단  PD2  INT0
const int SW2_PIN = 3;  // 무전 송신(PTT)    PD3  INT1
const int SW3_PIN = 11; // 수하·검문         PB3  PCINT3
const int SW4_PIN = 13; // 사격              PB5  PCINT5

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
    sw_event = sw_event | SW1_BIT;
  } // LOW = 눌림 -> SW1
}

// SW2 (D3 = PD3) 핀이 바뀌었다
ISR(INT1_vect) {
  if (millis() - last_press < 200) {
    return;
  } // 채터링 무시
  last_press = millis();

  if (!(PIND & (1 << PD3))) {
    sw_event = sw_event | SW2_BIT;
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
    sw_event = sw_event | SW3_BIT;
  } // PB3 -> SW3
  if (fell & 0x20) {
    sw_event = sw_event | SW4_BIT;
  } // PB5 -> SW4
}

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

// 6차시 loop 와 같다 : 인터럽트를 잠깐 끄고 깃발을 꺼낸 뒤 0 으로 지운다.
//   (sw_event 는 ISR 과 같이 쓰는 변수라, 꺼내는 도중 ISR 이 끼어들면 깃발을 잃을 수 있다)
byte sw_take() {
  noInterrupts();
  byte ev = sw_event;
  sw_event = 0;
  interrupts();

  return ev; // bit0 = SW1 .. bit3 = SW4
}
