// ── LED 신호등 ────────────────────────────────────────
// +5V -> 220옴 -> LED(긴 다리) -> LED(짧은 다리) -> 핀   (강의 자료와 같은 Active Low)
// 핀이 LOW 면 전류가 흘러 켜지고, HIGH 면 양쪽이 5V 라 꺼진다
//   -> 강의의 led_write 처럼 값을 뒤집어서 내보낸다
#include "traffic_light.h"

const int RED_PIN = A3;    // 정지
const int YELLOW_PIN = A4; // 시동 끄기 · 운전자 하차
const int GREEN_PIN = A5;  // 통과 허가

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
