// 20ms 게임 틱 : Timer1 오버플로 인터럽트 (서보와 같은 타이머)
#pragma once
#include <Arduino.h>

const unsigned int TICK_MS = 20; // 틱 하나 = 20ms (1초 = 50틱)

void tick_begin();  // servo_begin() 다음에 부른다
byte tick_take();   // 지난번 이후 지나간 틱 수를 꺼내고 0 으로 지운다
