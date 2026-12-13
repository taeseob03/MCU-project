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
#include "hp.h"
#include <Adafruit_NeoPixel.h>

const int NEO_PIN = 6;                 // D6 (PD6)
const byte NEO_BRIGHT = 48;            // 밝기 (0 ~ 255). USB 전원 부담을 줄이려고 낮게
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
      ring.setPixelColor(i, color); // 남은 HP
    } else if (hp_flash_count > 0 && hp_flash_on && i < hp_lost_to) {
      ring.setPixelColor(i, lost); // 방금 깎인 칸 (깜박 중)
    } else {
      ring.setPixelColor(i, 0); // 꺼짐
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
  hp_lost_to = old;   // hp ~ old-1 칸이 방금 깎인 칸
  hp_flash_count = 6; // 켜짐/꺼짐 6 번 = 3 번 깜박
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
