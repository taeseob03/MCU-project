// NeoPixel 링 (16개 RGBW, D6) : HP 표시
#pragma once
#include <Arduino.h>

const int HP_MAX = 16; // HP = 링의 LED 개수

extern int hp; // 지금 HP (0 ~ 16)

void hp_begin();
bool hp_damage(int n); // n 칸 깎기. 0 이 되면 true (근무 실패)
void hp_reset();       // 꽉 채우기
void hp_update();      // loop 에서 계속 부른다 (깎인 칸 깜박임)
