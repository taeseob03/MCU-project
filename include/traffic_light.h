// LED 신호등 (빨강 A3, 노랑 A4, 초록 A5, Active Low)
#pragma once
#include <Arduino.h>

// 신호등 모드 : 지금 어떻게 켜져 있어야 하는지를 변수 하나로 관리한다
const byte LIGHT_OFF = 0;       // 모두 끔
const byte LIGHT_RED = 1;       // 빨강 (검문 1단계 : 정지)
const byte LIGHT_YELLOW = 2;    // 노랑 (검문 2단계 : 시동 끄기, 하차)
const byte LIGHT_GREEN = 3;     // 초록 (통과 허가)
const byte LIGHT_RED_BLINK = 4; // 빨강 빠른 점멸 (정지 불응, 비상)
const byte LIGHT_ALL_BLINK = 5; // 3개 동시 점멸 (통신 두절)

extern byte light_mode;

void light_begin();
void light_set(byte mode);  // 모드 바꾸기
void light_fire_flash();    // 사격 : 3개 순간 점등
void light_update();        // loop 에서 계속 부른다
