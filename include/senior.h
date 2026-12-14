// 선임 수면 : 야간에 선임이 잠들면 무전 다이얼을 좌우로 크게 흔들어 깨운다
#pragma once
#include <Arduino.h>

extern bool senior_asleep; // 선임이 자고 있는가

void senior_sleep();               // 잠들기 (야간 무작위, 교관 $SLEEP,1)
void senior_wakeup(bool by_shake); // 깨우기 (by_shake = 흔들어서 깸 -> 기상음)
void senior_reset();               // 근무 시작 · 종료 : 소리 없이 깬 상태로
void senior_update();              // loop 에서 계속 부른다 (흔들기 감지)
int senior_percent();              // 깨우기 진행률 % (흔든 횟수 / 8), 깨어 있으면 -1
