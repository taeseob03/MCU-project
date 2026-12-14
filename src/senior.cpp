// ── 선임 수면 (정리 문서 3-8) ──────────────────────────
// 야간에 차량 처리가 끝날 때마다 무작위로 잠든다 (온열 주의 이상이면 더 자주 : 열대야).
// 교관 모드에서는 PC 의 $SLEEP,1 로 재운다.
//
// 자는 동안 (소리 없음 : PC 화면의 "수면 중" 표시와 깨우기 막대로 안다)
//   다이얼을 돌려도 "지지직" 대신 흔들기 입력 (채널은 그대로 바뀌므로 깬 뒤 다시 맞춰야 한다)
//
// 깨우기 = 다이얼을 좌우로 크게 흔들기 ("몸 흔들어 깨우기")
//   ADC 가 SHAKE_MIN(100, 다이얼 약 30도) 이상 움직였다가 방향을 바꾸면 흔들기 1회
//   SHAKE_NEED(8)회 흔들면 무조건 깬다 (천천히 흔들어도 횟수는 줄지 않는다)
//   절반(4회) = 뒤척임 "음...",  8회 = 기상음, 깨어남
//
// 선임이 자는 동안 차단기를 열어 차량을 들이면 영창 (game.cpp 의 J_SLEEP)
#include "senior.h"
#include "dial.h"
#include "buzzer.h"
#include "uart.h"

const int SHAKE_MIN = 100;               // 흔들기로 칠 최소 폭 (ADC, 다이얼 약 30도)
const int SHAKE_TURN = 30;               // 이만큼 되돌아오면 방향이 바뀐 것으로 본다 (잡음 무시)
const byte SHAKE_NEED = 8;               // 깨는 데 필요한 흔들기 횟수

bool senior_asleep = false;
byte shakes = 0; // 지금까지 흔든 횟수

// 흔들기 감지 : 기준점(anchor)에서 한 방향으로 가장 멀리 간 값(extreme)을 기억하다가
//               방향이 바뀌면 그 폭을 잰다
int anchor = 0;
int extreme = 0;
int8_t shake_dir = 0; // 0 아직 모름, +1 커지는 중, -1 작아지는 중

void senior_reset() {
  senior_asleep = false;
}

void senior_sleep() {
  if (senior_asleep) {
    return;
  }
  senior_asleep = true;
  shakes = 0;
  anchor = pot_last;
  shake_dir = 0;
  EVT("EVT,SLEEP,1,%d", SHAKE_NEED);
}

void senior_wakeup(bool by_shake) {
  if (!senior_asleep) {
    return;
  }
  senior_asleep = false;
  if (by_shake) {
    sound_wake();
  }
  EVT("EVT,SLEEP,0,%d", by_shake ? 1 : 0);
}

int senior_percent() {
  if (!senior_asleep) {
    return -1;
  }
  return (int)shakes * 100 / SHAKE_NEED;
}

// 흔들기 1회
void shaken() {
  shakes = shakes + 1;
  if (shakes >= SHAKE_NEED) {
    senior_wakeup(true);
  } else if (shakes == SHAKE_NEED / 2) {
    sound_mumble(); // 뒤척임 "음..."
  }
}

void senior_update() {
  if (!senior_asleep) {
    return;
  }

  // ① 흔들기 감지 (pot_last 는 dial.cpp 가 20ms 마다 8번 평균으로 읽은 값)
  int v = pot_last;
  if (shake_dir == 0) {
    if (v - anchor > SHAKE_TURN) { shake_dir = 1; extreme = v; }
    else if (anchor - v > SHAKE_TURN) { shake_dir = -1; extreme = v; }
  } else if (shake_dir == 1) {
    if (v > extreme) {
      extreme = v;
    } else if (extreme - v > SHAKE_TURN) { // 커지다가 되돌아옴
      if (extreme - anchor >= SHAKE_MIN) { shaken(); }
      anchor = extreme;
      extreme = v;
      shake_dir = -1;
    }
  } else {
    if (v < extreme) {
      extreme = v;
    } else if (v - extreme > SHAKE_TURN) { // 작아지다가 되돌아옴
      if (anchor - extreme >= SHAKE_MIN) { shaken(); }
      anchor = extreme;
      extreme = v;
      shake_dir = 1;
    }
  }
}
