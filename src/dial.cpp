// ── 가변저항 : 무전 채널 다이얼 ───────────────────────
// 5V -> 가변저항 -> GND, 가운데 다리(와이퍼) -> A1
// ADC 0 ~ 1023 을 128 씩 8 칸으로 나눠 CH1 ~ CH8 (5차시 실습 2 와 같은 계산)
//   0 ~ 127 -> CH1,  128 ~ 255 -> CH2,  ...  896 ~ 1023 -> CH8
#include "dial.h"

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

void pot_begin() {
  // 켜자마자 다이얼 위치의 채널로 시작 (처음엔 히스테리시스 없이 바로 계산)
  pot_last = read_pot();
  radio_ch = pot_last / CH_WIDTH + 1;
  pot_move_ms = millis() - 1000; // 켜자마자 "돌리는 중" 으로 잘못 보지 않게 1초 전으로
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
