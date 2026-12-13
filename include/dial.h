// 가변저항 : 무전 채널 다이얼 (CH1 ~ CH8)
#pragma once
#include <Arduino.h>

extern int radio_ch; // 지금 무전 채널 (1 ~ 8)
extern int pot_last; // 최근 다이얼 ADC 값 (0 ~ 1023)

void pot_begin();
bool pot_update();  // 20ms 마다 읽고, 채널이 바뀌면 true
bool pot_turning(); // 다이얼을 지금 돌리고 있는가
