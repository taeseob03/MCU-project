// ── 온습도센서 (DHT22) : 혹서기 온열지수 ──────────────
// keyestudio 모듈 : S -> D4,  VCC -> UNO 5V,  GND -> GND
//   모듈 기판에 풀업 저항이 있어 따로 달지 않는다 (8차시와 같음)
//
// 8차시와 다른 점
//   데이터 핀 : A5 -> D4       A5 는 초록 LED
//   읽는 간격 : delay(2000) -> millis 로 2초마다   delay 를 쓰면 게임 전체가 멈춘다
//
// 열지수 (체감온도) : 라이브러리의 computeHeatIndex(온도, 습도, false)  false = 섭씨
//   (NOAA 기준. 실제 군에서 쓰는 WBGT 의 근사값이다 -> 보고서에 적기)
//
// 단계 (정리 문서 3-9)
//   0 정상 : 27 미만,  1 주의 : 27 ~ 32,  2 경고 : 32 ~ 41,  3 위험 : 41 이상
//   경계에서 왔다 갔다 하지 않게 내려갈 때는 0.5도 더 내려가야 한다 (히스테리시스)
#include "heat.h"
#include "buzzer.h"
#include "uart.h"
#include <DHT.h>

const int DHT_PIN = 4;                       // D4 (PD4)
const unsigned long DHT_INTERVAL_MS = 2000;  // DHT22 는 2초보다 자주 읽으면 안 된다 (8차시)
const float HEAT_TH[3] = {27.0, 32.0, 41.0}; // 1, 2, 3 단계로 올라가는 기준 (도)
const float HEAT_MARGIN = 0.5;               // 내려갈 때 여유

DHT dht(DHT_PIN, DHT22);

float air_temp = NAN;   // 온도 (도). 아직 못 읽었으면 NAN
float air_humi = NAN;   // 습도 (%)
float heat_index = NAN; // 열지수 (도)
byte heat_level = 0;    // 0 정상, 1 주의, 2 경고, 3 위험
unsigned long dht_read_ms = 0;

// 시연용 가짜 값 : PC 가 $SIM,온도,습도 를 보내면 센서 대신 이 값을 쓴다
bool sim_active = false;
float sim_temp = 0;
float sim_humi = 0;

void heat_begin() {
  dht.begin();
}

void heat_set_sim(float t, float h) { // 가짜 값 켜기
  sim_active = true;
  sim_temp = t;
  sim_humi = h;
}

void heat_clear_sim() { // 가짜 값 끄기 -> 다시 센서 값
  sim_active = false;
}

// 열지수로 단계를 정한다. 단계가 바뀌었으면 true
bool update_heat_level(float hi) {
  byte old = heat_level;

  // 올라가기 : 다음 단계 기준 이상이면
  while (heat_level < 3 && hi >= HEAT_TH[heat_level]) {
    heat_level = heat_level + 1;
  }
  // 내려가기 : 지금 단계 기준보다 HEAT_MARGIN 더 아래로 가야
  while (heat_level > 0 && hi < HEAT_TH[heat_level - 1] - HEAT_MARGIN) {
    heat_level = heat_level - 1;
  }
  return heat_level != old;
}

// loop 에서 계속 부른다. 2초마다 읽고, 새 값을 읽었으면 true
bool dht_update() {
  if (millis() - dht_read_ms < DHT_INTERVAL_MS) {
    return false;
  }
  dht_read_ms = millis();

  float t, h;
  if (sim_active) {
    t = sim_temp;
    h = sim_humi;
  } else {
    h = dht.readHumidity();    // 습도 (%)
    t = dht.readTemperature(); // 온도 (섭씨)
    // 읽기에 실패하면 NAN (숫자가 아님) 이 돌아온다 -> 이전 값 유지 (8차시)
    if (isnan(h) || isnan(t)) {
      Serial.println(F("[dht] read fail"));
      return false;
    }
  }

  air_temp = t;
  air_humi = h;
  heat_index = dht.computeHeatIndex(t, h, false);

  if (update_heat_level(heat_index)) {
    sound_heat(); // 단계 바뀜 알림
    EVT("EVT,HEAT,%d", heat_level);
  }
  return true;
}
