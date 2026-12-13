// ── 조도센서 (GL5528) : 경례, 야간모드 ─────────────────
// 5V -> GL5528 -> A2 -> 10k옴 -> GND   (5차시 전압 분배. 밝을수록 값이 크다)
//   ADC 는 저항이 아니라 전압을 읽으므로 고정 저항과 직렬로 이어 저항 변화를 전압 변화로 바꾼다.
//   5차시는 A3 이지만 A3 는 빨강 LED 라서 A2 를 쓴다.
//
// 어두움 / 밝음 판단 : 기준값 2 개 (12차시 실습 3 과 같은 히스테리시스)
//   DARK_LEVEL 보다 작아지면 어두움, LIGHT_LEVEL 보다 커지면 밝음, 그 사이는 그대로
//   두 값은 시리얼에 찍힌 값을 보고 가렸을 때와 뗐을 때의 중간쯤으로 맞춘다 (5차시)
//
// 가린 시간으로 두 가지를 구분한다 (정리 문서 3-6, 3-7)
//   짧게 (2초 이내) 가렸다 떼면     -> 경례 (주간에만)
//   3초 넘게 계속 어두우면          -> 야간모드 시작 -> 탐조등 ON
//   야간모드에서 3초 넘게 계속 밝으면 -> 야간모드 해제 -> 탐조등 OFF
// 탐조등 빛이 조도센서에 닿으면 켜졌다 꺼졌다를 반복하므로 센서는 탐조등 반대쪽에 둔다.
#include "cds.h"
#include "searchlight.h"

const int CDS_PIN = A2;                   // PC2 - ADC2
const int DARK_LEVEL = 350;               // 이보다 작아지면 어두움
const int LIGHT_LEVEL = 450;              // 이보다 커지면 밝음
const unsigned long CDS_INTERVAL_MS = 50; // 읽는 간격
const unsigned long SALUTE_MAX_MS = 2000; // 이보다 짧게 가리면 경례
const unsigned long NIGHT_ON_MS = 3000;   // 이보다 오래 어두우면 야간모드
const unsigned long NIGHT_OFF_MS = 3000;  // 야간모드에서 이보다 오래 밝으면 해제

int cds_value = 0;             // 최근 밝기 (0 ~ 1023)
bool is_dark = false;          // 지금 어두운가 (히스테리시스 적용)
bool night_mode = false;       // 야간모드인가
bool salute_event = false;     // 경례 깃발 (게임 코드가 salute_take() 로 꺼내 간다)
unsigned long dark_since = 0;  // 어두워진 시각
unsigned long light_since = 0; // 밝아진 시각
unsigned long cds_read_ms = 0;

// 8 번 읽어서 평균 (가변저항 read_pot 과 같은 방식)
int read_cds() {
  int sum = 0;
  for (int i = 0; i < 8; i++) {
    sum = sum + analogRead(CDS_PIN);
  }
  return (sum + 4) / 8;
}

void cds_begin() {
  cds_value = read_cds();
  is_dark = (cds_value < DARK_LEVEL);
  dark_since = millis();
  light_since = millis();
}

// 경례 깃발 꺼내기 : 경례가 있었으면 true 를 한 번만 돌려준다
bool salute_take() {
  if (salute_event) {
    salute_event = false;
    return true;
  }
  return false;
}

// loop 에서 계속 부른다
void cds_update() {
  if (millis() - cds_read_ms < CDS_INTERVAL_MS) {
    return;
  }
  cds_read_ms = millis();
  unsigned long now = millis();

  cds_value = read_cds();

  // ① 어두움 / 밝음 바뀌는 순간 (기준값 2 개)
  if (!is_dark && cds_value < DARK_LEVEL) {
    is_dark = true;
    dark_since = now;
  } else if (is_dark && cds_value > LIGHT_LEVEL) {
    is_dark = false;
    light_since = now;

    // 짧게 가렸다 뗐으면 경례. 야간에는 경례 생략 (정리 문서 3-6)
    if (!night_mode && now - dark_since < SALUTE_MAX_MS) {
      salute_event = true;
      Serial.println(F("[cds] salute"));
    }
  }

  // ② 오래 어두우면 야간모드 시작
  //   (차량이 없을 때만이라는 조건은 게임 흐름(FSM) 에서 붙인다)
  if (!night_mode && is_dark && now - dark_since >= NIGHT_ON_MS) {
    night_mode = true;
    searchlight_set(true);
    Serial.println(F("[cds] night ON"));
  }

  // ③ 야간모드에서 오래 밝으면 해제
  if (night_mode && !is_dark && now - light_since >= NIGHT_OFF_MS) {
    night_mode = false;
    searchlight_set(false);
    Serial.println(F("[cds] night OFF"));
  }
}
