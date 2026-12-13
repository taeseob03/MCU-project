// 서보 (SG90) 차단기 : D9 Timer1 하드웨어 PWM 50Hz
#pragma once
#include <Arduino.h>

extern bool gate_is_open; // 지금 차단기가 열려 있는가

void servo_begin();
void gate_open();
void gate_close();
