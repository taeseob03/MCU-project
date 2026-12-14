// DC 모터 (TB6612FNG + GA12-N20) 윈치 : 차량을 끌어오고 되돌린다
#pragma once
#include <Arduino.h>

const byte WINCH_IDLE = 0;     // 멈춤
const byte WINCH_WAIT = 1;     // 출발 전 잠깐 쉬는 중
const byte WINCH_APPROACH = 2; // 위병소로 끌어오는 중
const byte WINCH_RETURN = 3;   // 출발점으로 되돌리는 중

const int WINCH_SPEED = 40;         // 보통 속도 (%)
const float WINCH_STOP_CM = 8.0;    // 정지선
const float WINCH_HOME_CM = 40.0;   // 근무 재시작 때 이보다 가까우면 먼저 되돌린다 (game.cpp)
const float WINCH_BACK_CM = 30.0;   // 출발점 = 정지선 + 30cm (출발점 ~ 정지선 약 30cm)

extern byte winch_state;

void motor_begin();
void winch_approach(int percent); // 위병소로 끌어오기 (정지선에서 자동 브레이크)
void winch_return(int percent);   // 출발점(정지선 + 30cm)으로 되돌리기, 도착하면 자동 정지
void winch_brake();               // 즉시 정지
void winch_update();              // loop 에서 계속 부른다
