// ── 20ms 게임 틱 : Timer1 오버플로 인터럽트 ────────────
// 서보(gate.cpp)가 Timer1 을 Fast PWM 모드 14, TOP = ICR1 = 39999 (20ms) 로 돌리고 있다.
// 이 모드에서는 TCNT1 이 TOP 에 닿을 때마다 TOV1 (오버플로 깃발) 이 선다 -> 정확히 20ms 마다.
// 그래서 타이머를 새로 설정할 필요 없이 오버플로 인터럽트(TOIE1)만 켜면 게임 틱이 생긴다.
//   (6차시 예제 1 의 "오버플로 인터럽트로 일정 시간마다 깃발 세우기" 와 같은 원리)
//
// ISR 은 개수만 세고, 실제 일(지연 감점 간격 재기, 판정 표시 시간 등)은 loop 의 게임 코드가 한다.
#include "tick.h"
#include <avr/interrupt.h>

volatile byte tick_count = 0; // 아직 처리하지 않은 틱 수

// 20ms 마다 불린다
ISR(TIMER1_OVF_vect) {
  if (tick_count < 255) {
    tick_count = tick_count + 1; // loop 가 오래 바빠도 넘치지 않게 255 에서 멈춘다
  }
}

void tick_begin() {
  noInterrupts();
  TIFR1 = (1 << TOV1);              // 남아 있던 플래그 지우기 (1 을 써야 지워짐)
  TIMSK1 = TIMSK1 | (1 << TOIE1);   // 오버플로 인터럽트 켜기
  interrupts();
}

// 6차시 loop 처럼 인터럽트를 잠깐 끄고 꺼낸 뒤 0 으로 지운다
byte tick_take() {
  noInterrupts();
  byte n = tick_count;
  tick_count = 0;
  interrupts();
  return n;
}
