// ── 릴레이 (SZH-EK093) : 야간 탐조등 ──────────────────
// 제어 : DC+ -> 어댑터 +5V,  DC- -> GND (공통),  IN -> A0,  트리거 점퍼 H
//   공지 : 모터 · 서보 · 릴레이는 외부 어댑터로 전원 공급 -> 코일 전원도 어댑터에서 받는다
//   IN 은 UNO 핀 신호 (GND 가 공통이라 어댑터로 돌린 코일도 UNO 가 켜고 끌 수 있다)
// 부하 : COM -> 어댑터 +5V,  NO -> 탐조등 레일 -> (220옴 -> LED) x 7개 병렬 -> GND,  NC 비움
//   LED 1개 약 9 ~ 14mA (색에 따라) -> 7개 약 60 ~ 100mA
//   UNO 핀 한계(40mA)로는 못 켜는 양이라 릴레이 + 어댑터 전원으로 켠다
//   NO 에 다는 이유 : UNO 가 꺼지거나 리셋되면 릴레이는 OFF -> 탐조등도 꺼진 상태가 기본 (12차시)
//
// 12차시와 다른 점
//   부하 : 모터 -> LED 탐조등 (모터는 TB6612 가 맡는다)
//   부하 GND : 어댑터 GND 가 이미 UNO GND 와 공통 (서보, 모터 때문). 같은 5V 라 문제없다
//   실제 탐조등(AC 수백 W) 의 축소 모형. 릴레이 접점 구조는 실제와 같다
#include "searchlight.h"

const int RELAY_PIN = A0;                     // 릴레이 IN : A0 (PC0)
const int RELAY_ON = HIGH;                    // 점퍼 H : IN 이 HIGH 일 때 ON
const int RELAY_OFF = LOW;                    // 점퍼 L 이면 두 값을 서로 바꿈
const unsigned long RELAY_MIN_HOLD_MS = 3000; // 바뀐 뒤 최소 유지 시간 (접점 보호, 12차시 실습 3)

bool relay_state = false;           // 지금 릴레이가 켜져 있는가
unsigned long relay_changed_ms = 0; // 마지막으로 바뀐 시각
bool searchlight_want = false;      // 켜고 싶은 상태 (야간 모드, PC 명령이 정한다)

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
