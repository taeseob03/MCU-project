// 스위치 4개 (SW1 ~ SW4) : 인터럽트로 눌림 깃발을 세운다
#pragma once
#include <Arduino.h>

// 깃발 비트 : sw_take() 가 돌려주는 값에서 확인
const byte SW1_BIT = 0x01; // 차단기 개방/차단
const byte SW2_BIT = 0x02; // 무전 송신 (PTT)
const byte SW3_BIT = 0x04; // 수하 · 검문
const byte SW4_BIT = 0x08; // 사격

void sw_begin();
byte sw_take(); // 눌린 스위치 깃발을 꺼내고 지운다
