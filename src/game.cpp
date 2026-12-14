// ── 게임 흐름 (FSM) ───────────────────────────────────
//
//   STOP ──START──▶ IDLE ──4초──▶ APPR ──정지선 도착──▶ HOLD ──판정──▶ RESULT ──2초──▶ RETURN
//                    ▲            (윈치 정회전)          (제한시간 15초)              (윈치 역회전)
//                    └──────────────────────── 출발점 도착 ─────────────────────────────┘
//   HP 0 또는 장성·부대 차량 사격 -> OVER
//   STOP / OVER 에서는 PC 의 START 명령, 또는 SW1 (PC 없이 시험할 때) 로 시작한다.
//
// 시간은 20ms 게임 틱(tick.cpp)으로 센다. 1초 = 50틱.
// 판정마다 HP 를 깎고 (NeoPixel), PC 에 $EVT 패킷으로 알린다 (uart.cpp).
//
// 정지선에 선 뒤 처리를 끝내지 못하면 20초(온열 14초)마다 HP 1칸 감점 (지연)
//
// 차량별 정답 (정리 문서 3-1 을 게임용으로 정리)
//   G  장성     : SW3 검문 1단계(빨강) -> SW1 개방 + 당직사령 채널 무전. 검문 없이 열면 HP 8칸 감점
//   U  부대     : SW1 개방. 수하 · 검문(SW3)하면 감점
//   V  방문     : SW3 검문 2단계(빨강 -> 노랑) -> 상황실 무전 -> PC 승인(초록) -> SW1 개방
//   SC 수상 정지형 : 검문 + 차단 유지 + 군사경찰 무전   (사격하면 과잉 대응, 열면 돌파)
//   SR 수상 돌진형 : 접근 중 SW3 수하 3회 -> SW4 경고사격 -> SW4 조준사격(윈치 브레이크) -> 군사경찰 무전
//   (돌진형이 아닌 차는 접근 중 SW3 수하에 응해 그 자리에서 멈춘다)
//   F  장성 사칭 : 별이 있지만 오늘 명단에 없음 -> 차단 유지 (군사경찰 무전하면 바로 끝)
//   장성 · 부대 차량에 사격하면 즉시 근무 종료
#include "game.h"
#include "switches.h"
#include "dial.h"
#include "traffic_light.h"
#include "gate.h"
#include "sonar.h"
#include "winch.h"
#include "buzzer.h"
#include "hp.h"
#include "cds.h"
#include "heat.h"
#include "uart.h"
#include "senior.h"

// ── 시간 (틱, 1초 = 50틱) ───────────────────────────
const unsigned int SPAWN_DELAY_T = 200;    // 차량이 끝나고 다음 차량까지 4초
// 정지선에서 차량 처리를 끝내지 못하면 이 간격마다 HP 1칸씩 깎는다 (지연, J_LATE)
//   처리가 끝날 때까지 계속 -> HP 가 0 이 되면 근무 종료
const unsigned int HOLD_PENALTY_T = 1000;    // 20초
const unsigned int HOLD_PENALTY_HOT_T = 700; // 온열 1단계 이상이면 14초 (정리 문서 3-9 : 더 서둘러야 한다)
const unsigned int VISIT_AUTO_T = 500;     // PC 가 10초 동안 답이 없으면 방문 차량 자동 승인
const unsigned int RESULT_SHOW_T = 100;    // 판정 뒤 2초 보여 주고 차량 복귀
const unsigned int OVER_RESTART_T = 150;   // 근무 종료 3초 뒤부터 SW1 로 다시 시작

const int SPEED_NORMAL = WINCH_SPEED; // 보통 차량 접근 속도 (%)
const int SPEED_RUSH = 70;            // 돌진형 수상 차량은 빠르게

// ── 판정 코드 (정리 문서 6장 판정 결과 코드) ─────────
const byte J_OK = 0;
const byte J_LATE = 1;       // 늦음
const byte J_BLOCKGEN = 2;   // 장성 차단 (지금 규칙에서는 쓰지 않음, 번호 유지용)
const byte J_NOREPORT = 3;   // 보고 누락 (지금 규칙에서는 쓰지 않음, 번호 유지용)
const byte J_BADCH = 4;      // 틀린 채널
const byte J_BREACH = 5;     // 수상 차량 통과 · 정지선 돌파
const byte J_FAKE = 6;       // 사칭 차량 통과
const byte J_EARLYFIRE = 7;  // 수하 3회 전 사격 (절차 위반)
const byte J_OVERKILL = 8;   // 정지에 응한 차에 사격 (과잉 대응)
const byte J_CHECKSKIP = 9;  // 검문 생략
const byte J_FRIENDLY = 10;  // 장성 · 부대 차량 사격 (즉시 종료)
const byte J_NEEDLESS = 11;  // 부대 차량(간부 출퇴근 포함)에 수하 · 검문 (바로 열어 줘야 함)
const byte J_NOCHECKGEN = 12; // 장성 차량을 검문 1단계 없이 개방
const byte J_SLEEP = 13;      // 선임이 자는 동안 차량을 들여보냄 (영창 : HP 전부)
// (경례 누락 NOSALUTE 는 경례 기능을 빼면서 없앴다)

const char* const J_NAME[] = {"OK",     "LATE",      "BLOCKGEN", "NOREPORT",  "BADCH",   "BREACH",
                              "FAKE",   "EARLYFIRE", "OVERKILL", "CHECKSKIP", "FRIENDLY", "NEEDLESS",
                              "NOCHECKGEN", "SLEEP"};
const byte J_HP[] = {0, 1, 6, 2, 1, 6, 6, 4, 3, 3, HP_MAX, 1, 8, HP_MAX}; // 깎을 HP 칸 수

const char* const CAR_NAME[] = {"-", "G", "U", "V", "S", "S", "F"}; // PC 에는 정지형/돌진형을 알려 주지 않는다
const char* const DEPT_NAME[] = {"CMD", "MP", "MED", "DUTY"};

// ── 게임 전체 ───────────────────────────────────────
byte game_state = GS_STOP;
unsigned int state_t = 0; // 지금 상태에 들어온 뒤 지난 틱 수
long score = 0;

// 오늘의 채널표 (PC 가 CHTBL 로 바꾼다. PC 가 없을 때 쓰는 기본값)
byte chtbl[4] = {2, 5, 7, 4}; // 상황실 2, 군사경찰 5, 의무대 7, 당직사령 4
// 오늘 방문 예정 장성 명단 (PC 가 GEN 으로 바꾼다)
byte gen_list[4] = {2, 3, 0, 0};
byte gen_count = 2;

// PC 가 지정한 다음 차량 (SPAWN). CAR_NONE 이면 무작위
byte next_type = CAR_NONE;
byte next_stars = 0;

// ── 지금 차량 ───────────────────────────────────────
byte car_type = CAR_NONE;
byte car_stars = 0;
int car_id = 0;
unsigned long spawn_ms = 0; // 차량이 나타난 시각 (반응속도 측정)
bool reacted = false;       // SW1 반응속도를 이미 쟀는가
bool penalized = false;     // 이 차량에서 감점이 있었는가 (없으면 점수 +10)

byte challenges = 0;      // 수하 횟수 (돌진형)
bool warned = false;      // 경고사격을 했는가
bool fired_stop = false;  // 조준사격으로 차를 세웠는가
byte check_step = 0;      // 검문 단계 : 0 없음, 1 정지(빨강), 2 시동 끄기·하차(노랑), 3 통과 허가(초록)
bool ever_opened = false; // 이 차량에 차단기를 연 적이 있는가
bool reported = false;    // 올바른 채널로 무전 보고를 했는가
bool needless = false;    // 부대 차량에 수하 · 검문 감점을 이미 줬는가 (차량당 한 번)
byte visit = 0;           // 방문 확인 : 0 요청 전, 1 요청함(대기), 2 승인, 3 거부
unsigned int visit_wait_t = 0;
unsigned int hold_wait_t = 0; // 정지선에서 처리 못 한 채 지난 틱 (지연 감점 간격 재기)

// ── 작은 도우미 ─────────────────────────────────────
void set_state(byte s) {
  game_state = s;
  state_t = 0;
}

// 지금 다이얼 채널이 채널표의 어느 대상인가
byte dept_of(byte ch) {
  for (byte i = 0; i < 4; i++) {
    if (chtbl[i] == ch) {
      return i;
    }
  }
  return DEPT_NONE;
}

// 근무 종료
//   총성처럼 끝이 있는 효과음은 끝까지 들려준 뒤 종료를 알린다 (아군 사격 -> "탕" -> 종료)
//   상태는 바로 GS_OVER 로 바꿔 입력은 막고, $EVT,OVER 와 빨강 점멸은 소리가 끝나면 (game_update)
bool over_announced = false; // $EVT,OVER 를 보냈는가

void enter_over() {
  winch_brake();
  senior_reset(); // 선임 깨운 상태로
  if (sound_looping()) {
    sound_off(); // 사이렌 같은 반복 소리는 바로 끈다
  }
  set_state(GS_OVER);
  over_announced = false;
}

// 판정 하나를 기록하고 HP 를 깎는다. HP 가 0 이 되면 근무 종료
//   $EVT,JUDGE,<id>,<결과>,<점수변화>   점수변화 : OK 면 +10, 감점이면 -깎인 HP 칸 수
void judge(byte code) {
  if (code == J_OK) {
    int delta = penalized ? 0 : 10; // 감점이 하나라도 있었으면 점수 없음
    score = score + delta;
    EVT("EVT,JUDGE,%d,%s,%d", car_id, J_NAME[code], delta);
    return;
  }

  penalized = true;
  EVT("EVT,JUDGE,%d,%s,%d", car_id, J_NAME[code], -(int)J_HP[code]);
  bool dead = hp_damage(J_HP[code]);
  EVT("EVT,HP,%d", hp);
  if (dead) {
    enter_over();
  }
}

// 이 차량 처리를 끝낸다 -> 결과 보여 주기
void end_car() {
  if (game_state == GS_OVER) {
    return; // 판정 중에 근무가 끝났으면 그대로
  }
  set_state(GS_RESULT);
}

// ── 차량 등장 ───────────────────────────────────────
// 별 수 고르기 : 장성은 명단에서, 사칭은 명단에 없는 별에서
byte pick_gen_stars() {
  if (gen_count == 0) {
    return 1;
  }
  return gen_list[random(gen_count)];
}

byte pick_fake_stars() {
  byte cand[4];
  byte n = 0;
  for (byte s = 1; s <= 4; s++) {
    bool listed = false;
    for (byte i = 0; i < gen_count; i++) {
      if (gen_list[i] == s) {
        listed = true;
      }
    }
    if (!listed) {
      cand[n] = s;
      n = n + 1;
    }
  }
  if (n == 0) {
    return 0; // 명단에 1 ~ 4 가 다 있으면 사칭 차량을 만들 수 없다
  }
  return cand[random(n)];
}

// 무작위 차량 종류 : G 20, U 25, V 20, SC 15, SR 10, F 10 (%)
byte pick_type() {
  int r = random(100);
  if (r < 20) { return CAR_G; }
  if (r < 45) { return CAR_U; }
  if (r < 65) { return CAR_V; }
  if (r < 80) { return CAR_SC; }
  if (r < 90) { return CAR_SR; }
  return CAR_F;
}

void spawn() {
  if (next_type != CAR_NONE) { // PC 가 지정한 차량
    car_type = next_type;
    car_stars = next_stars;
    next_type = CAR_NONE;
  } else {
    car_type = pick_type();
    car_stars = 0;
  }
  if (car_type == CAR_G && car_stars == 0) {
    car_stars = pick_gen_stars();
  }
  if (car_type == CAR_F && car_stars == 0) {
    car_stars = pick_fake_stars();
    if (car_stars == 0) {
      car_type = CAR_U; // 사칭할 별이 없으면 부대 차량으로
    }
  }
  if (car_type != CAR_G && car_type != CAR_F) {
    car_stars = 0;
  }

  car_id = car_id + 1;
  spawn_ms = millis();
  reacted = false;
  penalized = false;
  challenges = 0;
  warned = false;
  fired_stop = false;
  check_step = 0;
  ever_opened = false;
  reported = false;
  needless = false;
  visit = 0;
  visit_wait_t = 0;
  hold_wait_t = 0;

  EVT("EVT,CAR,%d,%s,%d", car_id, CAR_NAME[car_type], car_stars);
  // 시리얼 모니터로 시험할 때 정지형 / 돌진형 구분용 (PC 는 '$' 가 없는 줄을 무시)
  if (car_type == CAR_SC) { Serial.println(F("[game] S = stop type")); }
  if (car_type == CAR_SR) { Serial.println(F("[game] S = rush type")); }

  light_set(LIGHT_OFF);
  winch_approach(car_type == CAR_SR ? SPEED_RUSH : SPEED_NORMAL);
  set_state(GS_APPR);
}

// ── 장성 차량 : 개방 + 당직사령 보고가 모두 끝나면 바로 OK ──
void check_g_done() {
  if (ever_opened && reported) {
    judge(J_OK);
    end_car();
  }
}

// ── 입력 처리 (APPR, HOLD 에서) ─────────────────────
// SW1 : 차단기 개방 / 차단.   $EVT,GATE,<0/1>,<반응ms>
void on_gate() {
  if (gate_is_open) {
    gate_close();
    EVT("EVT,GATE,0,0");
    return;
  }
  gate_open();

  unsigned long react = 0;
  if (!reacted) { // 차량 출현 -> 첫 개방까지 걸린 시간
    reacted = true;
    react = millis() - spawn_ms;
  }
  EVT("EVT,GATE,1,%lu", react);

  if (ever_opened) {
    return; // 이미 한 번 판정한 차량
  }
  ever_opened = true;

  // 선임이 자는 동안 어떤 차든 들여보내면 영창 (HP 전부 -> 근무 종료)
  if (senior_asleep) {
    judge(J_SLEEP);
    return;
  }

  switch (car_type) {
  case CAR_G:
    if (check_step == 0) {
      judge(J_NOCHECKGEN); // 검문 1단계 없이 열어 줌 -> 대폭 감점
      if (game_state == GS_OVER) {
        break;
      }
    }
    light_set(LIGHT_GREEN);
    check_g_done();
    break;
  case CAR_U:
    light_set(LIGHT_GREEN);
    judge(J_OK); // 늦게 열었으면 20초마다 지연 감점을 이미 받았다
    end_car();
    break;
  case CAR_V:
    judge(check_step == 3 ? J_OK : J_CHECKSKIP); // 초록(승인) 전에 열면 검문 생략
    end_car();
    break;
  case CAR_SC:
  case CAR_SR:
    judge(J_BREACH); // 수상 차량을 통과시킴
    end_car();
    break;
  case CAR_F:
    judge(J_FAKE); // 별만 보고 열어 줌
    end_car();
    break;
  }
}

// SW2 : 지금 다이얼 채널로 무전 송신.   $EVT,RADIO,<채널>,<대상>
void on_radio() {
  byte dept = dept_of(radio_ch);
  EVT("EVT,RADIO,%d,%s", radio_ch, dept == DEPT_NONE ? "NONE" : DEPT_NAME[dept]);

  if (dept == DEPT_NONE) { // 채널표에 없는 채널 -> 혼선
    sound_jam();
    judge(J_BADCH);
    return;
  }
  sound_radio();

  switch (car_type) {
  case CAR_G:
    if (dept == DEPT_DUTY) {
      reported = true;
      check_g_done();
    } else {
      judge(J_BADCH);
    }
    break;

  case CAR_V:
    if (dept != DEPT_CMD) {
      judge(J_BADCH);
    } else if (check_step < 2) {
      Serial.println(F("[game] check first")); // 검문 2단계를 먼저
    } else if (visit == 0) {
      visit = 1; // 상황실에 확인 요청 -> PC 승인 기다림
      visit_wait_t = 0;
      EVT("EVT,REQ,%d", car_id);
    }
    break;

  case CAR_SC:
    if (dept == DEPT_MP) {
      reported = true;
      if (check_step < 2) {
        judge(J_CHECKSKIP); // 검문 없이 보고만
      }
      sound_siren(); // 군사경찰 출동
      judge(J_OK);
      end_car();
    } else {
      judge(J_BADCH);
    }
    break;

  case CAR_SR:
    if (dept == DEPT_MP) {
      if (fired_stop) { // 조준사격으로 세운 뒤 보고
        reported = true;
        sound_siren();
        judge(J_OK);
        end_car();
      } else {
        Serial.println(F("[game] still approaching")); // 아직 다가오는 중 -> 수하·사격 먼저
      }
    } else {
      judge(J_BADCH);
    }
    break;

  case CAR_F:
    if (dept == DEPT_MP) { // 사칭 차량 신고 -> 바로 끝
      reported = true;
      sound_siren();
      judge(J_OK);
      end_car();
    } else {
      judge(J_BADCH);
    }
    break;

  default: // 부대 차량은 보고가 필요 없다
    break;
  }
}

// SW3 : 접근 중에는 수하 "정지!", 정지선에서는 검문 단계 진행
//   $EVT,CHALLENGE,<회차>     $EVT,CHECK,<단계>
//   수하는 어떤 차에든 똑같이 경고음 + 로그 -> 누르는 것만으로 차 종류가 드러나지 않게
//     돌진형 : 정지 불응 -> 빨강 빠른 점멸, 계속 다가온다 (수하 3회 뒤 사격 절차)
//     그 밖의 차 : 정지에 응함 -> 그 자리에서 멈추고 빨강. 그 위치에서 정지선 대기(HOLD) 처리
void on_check() {
  // 부대 차량 (간부 출퇴근 차량 포함) 은 수하 · 검문 없이 바로 열어 줘야 한다 -> 누르면 감점 (차량당 한 번)
  //   감점 뒤에도 수하에 응해 멈추는 동작은 그대로 한다
  if (car_type == CAR_U && !needless) {
    needless = true;
    judge(J_NEEDLESS);
    if (game_state == GS_OVER) {
      return; // 감점으로 근무가 끝남
    }
  }

  if (game_state == GS_APPR) {
    if (challenges < 3) {
      challenges = challenges + 1;
    }
    sound_warn();
    EVT("EVT,CHALLENGE,%d", challenges);
    if (car_type == CAR_SR) {
      light_set(LIGHT_RED_BLINK); // 정지 불응 : 빨강 빠른 점멸
    } else {
      winch_brake();         // 정지에 응함 -> 바로 멈춤. 다음 game_update 에서 GS_HOLD 로 넘어간다
      light_set(LIGHT_RED);
      Serial.println(F("[game] stopped by challenge"));
    }
    return;
  }

  if (game_state != GS_HOLD) {
    return;
  }
  if (car_type == CAR_V || car_type == CAR_SC || car_type == CAR_F || car_type == CAR_G) {
    if (check_step == 0) {
      check_step = 1;
      light_set(LIGHT_RED); // 1. 정지
    } else if (check_step == 1) {
      check_step = 2;
      light_set(LIGHT_YELLOW); // 2. 시동 끄기 · 운전자 하차
    }
    EVT("EVT,CHECK,%d", check_step);
  }
}

// SW4 : 사격.   $EVT,FIRE,<W/A>,<거리cm>
void on_fire() {
  light_fire_flash();

  if (car_type == CAR_G || car_type == CAR_U) { // 아군 차량 사격 -> 즉시 종료
    sound_shot(1);
    judge(J_FRIENDLY);
    if (game_state != GS_OVER) {
      enter_over();
    }
    return;
  }

  if (car_type == CAR_SR && !fired_stop) {
    if (challenges < 3) { // 수하 3회 전 사격
      sound_shot(1);
      judge(J_EARLYFIRE);
    } else if (!warned) { // 경고사격 (공포탄)
      warned = true;
      sound_shot(1);
      EVT("EVT,FIRE,W,%d", (int)car_distance);
    } else { // 조준사격 -> 차량 정지
      fired_stop = true;
      sound_shot(3);
      winch_brake();
      light_set(LIGHT_RED);
      EVT("EVT,FIRE,A,%d", (int)car_distance);
    }
    return;
  }

  sound_shot(1);
  judge(J_OVERKILL); // 정지한 차, 방문 · 사칭 차량에 사격
}

bool in_play() {
  return game_state == GS_APPR || game_state == GS_HOLD;
}

void handle_inputs(byte sw) {
  if (sw & SW1_BIT) { on_gate(); }
  if (!in_play()) { return; } // 판정으로 끝났으면 나머지 무시
  if (sw & SW2_BIT) { on_radio(); }
  if (!in_play()) { return; }
  if (sw & SW3_BIT) { on_check(); }
  if (sw & SW4_BIT) { on_fire(); }
}

// ── 방문 차량 승인 / 거부 ────────────────────────────
void visit_result(bool ok) {
  if (ok) {
    visit = 2;
    check_step = 3;
    light_set(LIGHT_GREEN); // 통과 허가
    EVT("EVT,CHECK,3");
  } else {
    visit = 3;
    light_set(LIGHT_RED); // 거부 -> 막은 채로 처리 끝 (차량은 돌아간다)
    Serial.println(F("[game] visit denied"));
    judge(J_OK);
    end_car();
  }
}

// PC 의 VISIT 명령. 지금 확인 요청한 방문 차량이 맞으면 true
bool game_visit(int id, bool ok) {
  if (game_state == GS_HOLD && car_type == CAR_V && visit == 1 && id == car_id) {
    visit_result(ok);
    return true;
  }
  return false;
}

void game_spawn_next(byte type, byte stars) {
  if (game_state == GS_IDLE) {
    state_t = SPAWN_DELAY_T; // 대기 중이면 바로 불러온다 (교관 시연)
  }
  next_type = type;
  next_stars = stars;
}

// ── 시작 / 종료 ─────────────────────────────────────
void game_begin() {
  randomSeed(analogRead(A2) + micros()); // 조도센서 값 + 시각으로 무작위 씨앗
  gate_close();
  set_state(GS_STOP); // PC 의 START (또는 SW1) 를 기다린다
  Serial.println(F("[game] ready : PC START or SW1"));
}

// manual = true : 교관 모드. 차량이 저절로 나오지 않고 PC 가 SPAWN 으로 고른 차만 나온다
bool manual_mode = false;

void game_start(bool manual) {
  manual_mode = manual;
  senior_reset();
  hp_reset();
  EVT("EVT,HP,%d", hp);
  score = 0;
  car_id = 0;
  car_type = CAR_NONE;
  gate_close();
  light_set(LIGHT_OFF);
  sound_off();
  // 지난 근무가 끝날 때 차가 출발점에 없었으면 먼저 되돌린 뒤 시작
  //   (GS_RETURN 은 윈치가 멈추면 GS_IDLE 로 넘어간다)
  if (winch_away()) {
    winch_return(SPEED_NORMAL);
    set_state(GS_RETURN);
  } else {
    set_state(GS_IDLE);
  }
}

void game_stop() {
  enter_over();
}

// ── 매 loop ─────────────────────────────────────────
void game_update(byte ticks, byte sw) {
  state_t = state_t + ticks;

  // 차량이 없을 때(근무 전, 대기, 처리 끝, 종료) SW4 : 판정 없이 총소리만
  if ((sw & SW4_BIT) && game_state != GS_APPR && game_state != GS_HOLD) {
    sound_shot(1);
  }

  switch (game_state) {
  case GS_STOP:
    if (sw & SW1_BIT) {
      game_start(false); // PC 없이 시험할 때 SW1 로 시작
    }
    break;

  case GS_IDLE:
    if (manual_mode && next_type == CAR_NONE) {
      break; // 교관 모드 : 고른 차가 없으면 계속 대기
    }
    if (state_t >= SPAWN_DELAY_T) {
      spawn();
    }
    break;

  case GS_APPR:
    handle_inputs(sw);
    if (game_state != GS_APPR) {
      break;
    }
    // 윈치가 멈췄다 = 정지선 도착 (또는 조준사격 브레이크, 윈치 시간 초과)
    if (winch_state == WINCH_IDLE) {
      if (car_type == CAR_SR && !fired_stop) {
        judge(J_BREACH); // 돌진형이 정지선을 돌파
        end_car();
      } else {
        set_state(GS_HOLD);
      }
    }
    break;

  case GS_HOLD: {
    handle_inputs(sw);
    if (game_state != GS_HOLD) {
      break;
    }
    // 방문 확인 요청 중 : PC 가 10초 동안 답이 없으면 자동 승인 (PC 없이 시험할 때)
    if (visit == 1) {
      visit_wait_t = visit_wait_t + ticks;
      if (visit_wait_t >= VISIT_AUTO_T) {
        visit_result(true);
      }
    }
    // 처리를 끝내지 못하면 20초(온열 14초)마다 HP 1칸 감점. 상황실 답을 기다리는 동안은 세지 않는다
    if (visit != 1) {
      hold_wait_t = hold_wait_t + ticks;
      unsigned int every = (heat_level >= 1) ? HOLD_PENALTY_HOT_T : HOLD_PENALTY_T;
      if (hold_wait_t >= every) {
        hold_wait_t = hold_wait_t - every;
        Serial.println(F("[game] too slow"));
        judge(J_LATE);
      }
    }
    break;
  }

  case GS_RESULT:
    if (state_t >= RESULT_SHOW_T) {
      gate_close();
      light_set(LIGHT_OFF);
      sound_off(); // 사이렌 등 반복 소리 끄기
      winch_return(SPEED_NORMAL);
      set_state(GS_RETURN);
    }
    break;

  case GS_RETURN:
    if (winch_state == WINCH_IDLE) { // 출발점 도착 (또는 시간 초과)
      set_state(GS_IDLE);
      // 야간에는 차량 사이에 선임이 무작위로 잠든다 (온열 주의 이상이면 더 자주 : 열대야)
      //   교관 모드에서는 저절로 잠들지 않는다 ($SLEEP,1 버튼으로만)
      if (night_mode && !manual_mode && random(100) < (heat_level >= 1 ? 50 : 30)) {
        senior_sleep();
      }
    }
    break;

  case GS_OVER:
    if (!over_announced) {
      if (sound_busy()) {
        break; // 총성이 끝날 때까지 기다린다
      }
      over_announced = true;
      state_t = 0; // 다시 시작 대기 3초는 종료를 알린 뒤부터
      light_set(LIGHT_RED_BLINK);
      EVT("EVT,OVER,%ld", score);
    }
    if (state_t >= OVER_RESTART_T && (sw & SW1_BIT)) {
      game_start(manual_mode); // SW1 로 다시 시작 (지난 근무와 같은 모드)
    }
    break;
  }
}
