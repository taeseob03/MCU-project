// 게임 흐름 (FSM) : 차량 등장 -> 접근 -> 정지선 대기 -> 판정 -> 복귀
#pragma once
#include <Arduino.h>

// 게임 상태
const byte GS_STOP = 0;   // 근무 전 (PC 의 START 를 기다림)
const byte GS_IDLE = 1;   // 다음 차량 대기
const byte GS_APPR = 2;   // 차량 접근 중 (윈치 정회전)
const byte GS_HOLD = 3;   // 정지선 대기 (수하 · 검문 · 무전 · 개방 판단)
const byte GS_RESULT = 4; // 판정 결과 보여 주는 중
const byte GS_RETURN = 5; // 차량 되돌리는 중 (윈치 역회전)
const byte GS_OVER = 6;   // 근무 종료 (HP 0, 아군 사격)

// 차량 종류
const byte CAR_NONE = 0;
const byte CAR_G = 1;  // 장성
const byte CAR_U = 2;  // 부대
const byte CAR_V = 3;  // 방문
const byte CAR_SC = 4; // 거동수상 (정지에 응하는 형)
const byte CAR_SR = 5; // 거동수상 (불응 · 돌진형)
const byte CAR_F = 6;  // 장성 사칭

// 무전 대상 (오늘의 채널표 칸 번호)
const byte DEPT_CMD = 0;  // 상황실
const byte DEPT_MP = 1;   // 군사경찰
const byte DEPT_MED = 2;  // 의무대
const byte DEPT_DUTY = 3; // 당직사령
const byte DEPT_NONE = 255;

extern byte game_state;
extern byte car_type;
extern byte car_stars;
extern int car_id;
extern long score;
extern byte chtbl[4];   // 오늘의 채널표 : chtbl[DEPT_xxx] = 채널 (1 ~ 8)
extern byte gen_list[4]; // 오늘 방문 예정 장성의 별 수
extern byte gen_count;

void game_begin();
void game_start(bool manual); // manual = 교관 모드 (SPAWN 으로 고른 차만 나온다)
void game_stop();
// loop 에서 계속 부른다 : 지나간 틱 수, 스위치 깃발
void game_update(byte ticks, byte sw);

// PC 명령용 (UART 에서 부른다)
void game_spawn_next(byte type, byte stars); // 다음 차량 지정 (SPAWN)
bool game_visit(int id, bool ok);            // 방문 차량 승인 / 거부 (VISIT). 대상이 없으면 false
