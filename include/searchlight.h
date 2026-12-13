// 릴레이 (A0) 야간 탐조등
#pragma once
#include <Arduino.h>

extern bool relay_state;      // 지금 릴레이가 켜져 있는가
extern bool searchlight_want; // 켜고 싶은 상태

void relay_begin();
void searchlight_set(bool on); // 켜기 / 끄기 요청
void searchlight_update();     // loop 에서 계속 부른다 (최소 유지 3초)
