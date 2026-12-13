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
    cds          조도센서 경례 / 야간모드
    heat         DHT22 온열지수
    tick         20ms 게임 틱 (Timer1 오버플로 인터럽트)
    main         setup, loop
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

void setup() {
  Serial.begin(9600);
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
}

void loop() {
  // ── [테스트] 게임 틱 : 250틱(= 5초) 마다 출력 ── (FSM 만들면 지울 것)
  static unsigned int tick_total = 0;
  tick_total = tick_total + tick_take();
  if (tick_total >= 250) {
    tick_total = tick_total - 250;
    Serial.print("[tick] 5s  millis = ");
    Serial.println(millis());
  }

  if (pot_update()) {
    Serial.print("[테스트] ch "); // 채널이 바뀐 순간 확인용
    Serial.println(radio_ch);
    // 나중에 : PC 에 현재 채널 알림
  }
  sound_static_update(pot_turning()); // 다이얼을 돌리는 동안 "지지직"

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

  if (ev & SW1_BIT) {
    if (gate_is_open) {
      gate_close();
      Serial.println("gate close");
    } else {
      gate_open();
      Serial.println("gate open");
    }
  }
  if (ev & SW2_BIT) {
    winch_approach(WINCH_SPEED);
    Serial.println("winch approach");
  }
  if (ev & SW3_BIT) {
    winch_return(WINCH_SPEED);
    Serial.println("winch return");
  }
  if (ev & SW4_BIT) {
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
