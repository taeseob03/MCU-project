// 수동 부저 (D10, Timer2 CTC) : 효과음
#pragma once
#include <Arduino.h>

void buzzer_begin();
void buzzer_update(); // loop 에서 계속 부른다

// 효과음 (재생 중인 소리가 있으면 끊고 바로 바뀐다)
void sound_radio();      // 무전 송신 "칙 - 삐익 - 칙"
void sound_shot(byte n); // 총성 n 발
void sound_siren();      // 사이렌 (반복)
void sound_mumble();     // 선임 뒤척임 "음..."
void sound_wake();       // 선임 기상 "빠바밤"
void sound_heat();       // 온열 단계 알림 "삐 삐 삐"
void sound_warn();       // 수하 경고음 "삐익 삐익"
void sound_jam();        // 틀린 채널 혼선음 "지지직"
void sound_off();        // 끄기
bool sound_busy();       // 지금 효과음이 나고 있는가
bool sound_looping();    // 반복 효과음(사이렌, 무전 잡음)이 나고 있는가

// 다이얼을 돌리는 동안 "치이이익", 멈추면 끄기 (다른 효과음이 있으면 끼어들지 않는다)
void sound_static_update(bool turning);
