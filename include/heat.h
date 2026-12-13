// 온습도센서 (DHT22, D4) : 혹서기 온열지수
#pragma once
#include <Arduino.h>

extern float air_temp;   // 온도 (도). 아직 못 읽었으면 NAN
extern float air_humi;   // 습도 (%)
extern float heat_index; // 열지수 (도)
extern byte heat_level;  // 0 정상, 1 주의, 2 경고, 3 위험

void heat_begin();
bool dht_update(); // 2초마다 읽고, 새 값을 읽었으면 true
void heat_set_sim(float t, float h); // 시연용 가짜 값 켜기 ($SIM)
void heat_clear_sim();               // 가짜 값 끄기
