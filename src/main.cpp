/*
  위병소 근무 시뮬레이터 - 마이크로컨트롤러응용 기말 프로젝트

  파일 구성 (부품마다 .cpp 하나, 다른 파일에서 쓰는 것은 include 폴더의 .h 에 선언)
    switches     스위치 4개 (INT0, INT1, PCINT0)
    dial         가변저항 무전 채널 다이얼 (ADC)
    traffic_light LED 신호등
    gate         서보 차단기 (Timer1 하드웨어 PWM)
    sonar        초음파 거리 (D12 1핀 모드)
    winch        DC 모터 윈치 (TB6612, Timer0 PWM)
    buzzer       부저 효과음 (Timer2 CTC + ISR)
    hp           NeoPixel HP
    searchlight  릴레이 탐조등
    cds          조도센서 야간모드
    senior       선임 수면 (다이얼 흔들어 깨우기)
    heat         DHT22 온열지수
    tick         20ms 게임 틱 (Timer1 오버플로 인터럽트)
    game         게임 흐름 (FSM)
    uart         PC 통신 프로토콜 ($명령*체크섬, $STAT, $EVT)
    main         setup, loop

  ISR 과 loop 의 관계
    ISR 은 깃발과 개수만 남긴다 (스위치 sw_event, 게임 틱 tick_count, 부저 핀 토글)
    loop 는 각 부품의 xxx_update() 를 돌리고, 깃발을 꺼내 game_update() 에 넘긴다
*/
#include <Arduino.h>

#include "switches.h"
#include "dial.h"
#include "traffic_light.h"
#include "gate.h"
#include "sonar.h"
#include "winch.h"
#include "buzzer.h"
#include "hp.h"
#include "searchlight.h"
#include "cds.h"
#include "heat.h"
#include "tick.h"
#include "game.h"
#include "uart.h"
#include "senior.h"

void setup() {
  uart_begin(); // Serial.begin(9600) : 8N1
  heat_begin();
  sw_begin();
  light_begin();
  servo_begin();
  tick_begin(); // 서보가 Timer1 을 설정한 뒤에 오버플로 인터럽트를 켠다
  buzzer_begin();
  motor_begin();
  relay_begin();
  cds_begin();
  hp_begin();
  pot_begin();
  game_begin();
}

void loop() {
  // ── 입력 ─────────────────────────────────────────
  uart_update(); // PC 명령 받기, 0.5초마다 $STAT 보내기 (채널은 $STAT 에 들어 있다)

  pot_update();  // 무전 채널 다이얼
  senior_update(); // 선임이 자는 동안 : 다이얼 흔들기 감지
  sound_static_update(pot_turning() && !senior_asleep); // 다이얼을 돌리는 동안 "지지직" (선임 깨울 때는 빼고)

  sonar_update(); // 초음파 거리 (60ms 마다)
  cds_update();   // 조도센서 -> 야간모드 -> 탐조등
  dht_update();   // 온습도 (2초마다) -> 열지수 단계

  // ── 게임 ─────────────────────────────────────────
  game_update(tick_take(), sw_take());

  // ── 출력 ─────────────────────────────────────────
  winch_update();       // 윈치 (정지선 · 출발점에서 자동 정지)
  light_update();       // 신호등 점멸
  buzzer_update();      // 효과음 진행
  hp_update();          // HP 깎인 칸 깜박임
  searchlight_update(); // 탐조등 (최소 유지 3초)
}
