// 조도센서 (GL5528, A2) : 야간모드
#pragma once
#include <Arduino.h>

extern int cds_value;   // 최근 밝기 (0 ~ 1023)
extern bool is_dark;    // 지금 어두운가
extern bool night_mode; // 야간모드인가

void cds_begin();
void cds_update(); // loop 에서 계속 부른다
