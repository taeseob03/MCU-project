// 초음파 센서 (HC-SR04, D12 1핀 모드) : 차량 거리
#pragma once
#include <Arduino.h>

extern float car_distance; // 최근 3개 중앙값 (cm). 못 재면 -1

bool sonar_update(); // 60ms 마다 한 번 재고, 새 값이 나오면 true
