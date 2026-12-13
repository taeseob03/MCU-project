// ── 게임 흐름 (FSM) ───────────────────────────────────
//
//   STOP ──START──▶ IDLE ──4초──▶ APPR ──정지선 도착──▶ HOLD ──판정──▶ RESULT ──2초──▶ RETURN
//                    ▲            (윈치 정회전)          (제한시간 15초)              (윈치 역회전)
//                    └──────────────────────── 출발점 도착 ─────────────────────────────┘
//   HP 0 또는 장성·부대 차량 사격 -> OVER
//
// 시간은 20ms 게임 틱(tick.cpp)으로 센다. 1초 = 50틱.
// 판정마다 HP 를 깎고 (NeoPixel), 시리얼에 결과를 글자로 찍는다 (UART 프로토콜은 나중에).
//
// 차량별 정답 (정리 문서 3-1 을 게임용으로 정리)
//   G  장성     : SW1 개방 + 경례(주간, 조도센서) + 당직사령 채널 무전
//   U  부대     : SW1 개방 (8초 넘으면 늦음)
//   V  방문     : SW3 검문 2단계(빨강 -> 노랑) -> 상황실 무전 -> 승인(초록) -> SW1 개방
//   SC 수상 정지형 : 검문 + 차단 유지 + 군사경찰 무전   (사격하면 과잉 대응, 열면 돌파)
//   SR 수상 돌진형 : 접근 중 SW3 수하 3회 -> SW4 경고사격 -> SW4 조준사격(윈치 브레이크) -> 군사경찰 무전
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

// ── 시간 (틱, 1초 = 50틱) ───────────────────────────
const unsigned int SPAWN_DELAY_T = 200;    // 차량이 끝나고 다음 차량까지 4초
const unsigned int HOLD_LIMIT_T = 750;     // 정지선에서 판단 제한시간 15초
const unsigned int HOLD_LIMIT_HOT_T = 500; // 온열 1단계 이상이면 10초 (정리 문서 3-9)
const unsigned int U_LATE_T = 400;         // 부대 차량 : 8초 넘게 안 열면 늦음
const unsigned int VISIT_AUTO_T = 150;     // PC 가 없을 때 방문 확인 요청 3초 뒤 자동 승인
const unsigned int RESULT_SHOW_T = 100;    // 판정 뒤 2초 보여 주고 차량 복귀
const unsigned int OVER_RESTART_T = 150;   // 근무 종료 3초 뒤부터 SW1 로 다시 시작

const int SPEED_NORMAL = WINCH_SPEED; // 보통 차량 접근 속도 (%)
const int SPEED_RUSH = 70;            // 돌진형 수상 차량은 빠르게

// ── 판정 코드 (정리 문서 6장 판정 결과 코드) ─────────
const byte J_OK = 0;
const byte J_LATE = 1;      // 늦음
const byte J_BLOCKGEN = 2;  // 장성 차단
const byte J_NOSALUTE = 3;  // 경례 누락
const byte J_NOREPORT = 4;  // 보고 누락
const byte J_BADCH = 5;     // 틀린 채널
const byte J_BREACH = 6;    // 수상 차량 통과 · 정지선 돌파
const byte J_FAKE = 7;      // 사칭 차량 통과
const byte J_EARLYFIRE = 8; // 수하 3회 전 사격 (절차 위반)
const byte J_OVERKILL = 9;  // 정지에 응한 차에 사격 (과잉 대응)
const byte J_CHECKSKIP = 10; // 검문 생략
const byte J_FRIENDLY = 11; // 장성 · 부대 차량 사격 (즉시 종료)

const char* const J_NAME[] = {"OK",     "LATE",      "BLOCKGEN", "NOSALUTE",  "NOREPORT", "BADCH",
                              "BREACH", "FAKE",      "EARLYFIRE", "OVERKILL", "CHECKSKIP", "FRIENDLY"};
const byte J_HP[] = {0, 1, 6, 2, 2, 1, 6, 6, 4, 3, 3, HP_MAX}; // 깎을 HP 칸 수

const char* const CAR_NAME[] = {"-", "G", "U", "V", "S", "S", "F"};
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

byte challenges = 0;    // 수하 횟수 (돌진형)
bool warned = false;    // 경고사격을 했는가
bool fired_stop = false; // 조준사격으로 차를 세웠는가
byte check_step = 0;    // 검문 단계 : 0 없음, 1 정지(빨강), 2 시동 끄기·하차(노랑), 3 통과 허가(초록)
bool ever_opened = false; // 이 차량에 차단기를 연 적이 있는가
bool saluted = false;   // 경례를 했는가
bool reported = false;  // 올바른 채널로 무전 보고를 했는가
byte visit = 0;         // 방문 확인 : 0 요청 전, 1 요청함(대기), 2 승인, 3 거부
unsigned int visit_wait_t = 0;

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
void enter_over(const char* why) {
  winch_brake();
  sound_off();
  light_set(LIGHT_RED_BLINK);
  set_state(GS_OVER);
  Serial.print(F("[game] OVER "));
  Serial.print(why);
  Serial.print(F("  score "));
  Serial.println(score);
}

// 판정 하나를 기록하고 HP 를 깎는다. HP 가 0 이 되면 근무 종료
void judge(byte code) {
  Serial.print(F("[game] JUDGE #"));
  Serial.print(car_id);
  Serial.print(F(" "));
  Serial.print(J_NAME[code]);

  if (code == J_OK) {
    if (!penalized) {
      score = score + 10;
    }
    Serial.print(F("  score "));
    Serial.println(score);
    return;
  }

  penalized = true;
  Serial.print(F("  HP -"));
  Serial.println(J_HP[code]);
  if (hp_damage(J_HP[code])) {
    enter_over(code == J_FRIENDLY ? "FRIENDLY FIRE" : "HP 0");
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

  car_id = car_id + 1;
  spawn_ms = millis();
  reacted = false;
  penalized = false;
  challenges = 0;
  warned = false;
  fired_stop = false;
  check_step = 0;
  ever_opened = false;
  saluted = false;
  reported = false;
  visit = 0;
  visit_wait_t = 0;

  Serial.print(F("[game] CAR #"));
  Serial.print(car_id);
  Serial.print(F(" "));
  Serial.print(CAR_NAME[car_type]);
  if (car_type == CAR_SC) { Serial.print(F("(stop)")); }
  if (car_type == CAR_SR) { Serial.print(F("(rush)")); }
  Serial.print(F("  stars "));
  Serial.println(car_stars);

  light_set(LIGHT_OFF);
  winch_approach(car_type == CAR_SR ? SPEED_RUSH : SPEED_NORMAL);
  set_state(GS_APPR);
}

// ── 장성 차량 : 개방 + 경례(주간) + 당직사령 보고가 모두 끝나면 바로 OK ──
void check_g_done() {
  if (ever_opened && (saluted || night_mode) && reported) {
    judge(J_OK);
    end_car();
  }
}

// ── 입력 처리 (APPR, HOLD 에서) ─────────────────────
// SW1 : 차단기 개방 / 차단
void on_gate() {
  if (gate_is_open) {
    gate_close();
    Serial.println(F("[game] GATE 0"));
    return;
  }
  gate_open();

  if (!reacted) { // 차량 출현 -> 첫 개방까지 걸린 시간
    reacted = true;
    Serial.print(F("[game] GATE 1  reaction "));
    Serial.print(millis() - spawn_ms);
    Serial.println(F(" ms"));
  } else {
    Serial.println(F("[game] GATE 1"));
  }

  if (ever_opened) {
    return; // 이미 한 번 판정한 차량
  }
  ever_opened = true;

  switch (car_type) {
  case CAR_G:
    light_set(LIGHT_GREEN);
    check_g_done();
    break;
  case CAR_U:
    light_set(LIGHT_GREEN);
    judge((game_state == GS_HOLD && state_t > U_LATE_T) ? J_LATE : J_OK);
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

// SW2 : 지금 다이얼 채널로 무전 송신
void on_radio() {
  byte dept = dept_of(radio_ch);

  Serial.print(F("[game] RADIO ch "));
  Serial.print(radio_ch);
  Serial.print(F(" "));
  Serial.println(dept == DEPT_NONE ? "NONE" : DEPT_NAME[dept]);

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
      Serial.print(F("[game] REQ #"));
      Serial.println(car_id);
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

// SW3 : 접근 중 돌진형에는 수하, 정지선에서는 검문 단계 진행
void on_check() {
  if (car_type == CAR_SR && game_state == GS_APPR) {
    if (challenges < 3) {
      challenges = challenges + 1;
    }
    light_set(LIGHT_RED_BLINK); // 정지 불응 : 빨강 빠른 점멸
    sound_warn();
    Serial.print(F("[game] CHALLENGE "));
    Serial.println(challenges);
    return;
  }

  if (game_state != GS_HOLD) {
    return;
  }
  if (car_type == CAR_V || car_type == CAR_SC || car_type == CAR_F) {
    if (check_step == 0) {
      check_step = 1;
      light_set(LIGHT_RED); // 1. 정지
    } else if (check_step == 1) {
      check_step = 2;
      light_set(LIGHT_YELLOW); // 2. 시동 끄기 · 운전자 하차
    }
    Serial.print(F("[game] CHECK "));
    Serial.println(check_step);
  }
}

// SW4 : 사격
void on_fire() {
  light_fire_flash();

  if (car_type == CAR_G || car_type == CAR_U) { // 아군 차량 사격 -> 즉시 종료
    sound_shot(1);
    judge(J_FRIENDLY);
    if (game_state != GS_OVER) {
      enter_over("FRIENDLY FIRE");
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
      Serial.print(F("[game] FIRE W "));
      Serial.println(car_distance, 0);
    } else { // 조준사격 -> 차량 정지
      fired_stop = true;
      sound_shot(3);
      winch_brake();
      light_set(LIGHT_RED);
      Serial.print(F("[game] FIRE A "));
      Serial.println(car_distance, 0);
    }
    return;
  }

  sound_shot(1);
  judge(J_OVERKILL); // 정지한 차, 방문 · 사칭 차량에 사격
}

// 제한시간이 끝났을 때 남은 판정
void on_timeout() {
  Serial.println(F("[game] TIME OVER"));
  switch (car_type) {
  case CAR_G:
    if (!ever_opened) {
      judge(J_BLOCKGEN);
    } else {
      if (!saluted && !night_mode) { judge(J_NOSALUTE); }
      if (!reported) { judge(J_NOREPORT); }
    }
    break;
  case CAR_U:
    judge(J_LATE);
    break;
  case CAR_V:
    if (visit == 3) {
      judge(J_OK); // 거부된 차량을 막고 있었음
    } else if (visit == 0) {
      judge(J_NOREPORT);
    } else {
      judge(J_LATE); // 승인됐는데 안 열었거나 승인 대기 중
    }
    break;
  case CAR_SC:
  case CAR_SR:
    judge(J_NOREPORT);
    break;
  case CAR_F:
    judge(J_OK); // 끝까지 막았음
    break;
  }
  end_car();
}

void handle_inputs(byte sw, bool salute) {
  if (sw & SW1_BIT) { on_gate(); }
  if (game_state != GS_APPR && game_state != GS_HOLD) { return; } // 판정으로 끝났으면 나머지 무시
  if (sw & SW2_BIT) { on_radio(); }
  if (game_state != GS_APPR && game_state != GS_HOLD) { return; }
  if (sw & SW3_BIT) { on_check(); }
  if (sw & SW4_BIT) { on_fire(); }
  if (game_state != GS_APPR && game_state != GS_HOLD) { return; }

  if (salute && car_type == CAR_G && !night_mode && !saluted) {
    saluted = true;
    Serial.println(F("[game] SALUTE"));
    check_g_done();
  }
}

// ── 방문 차량 승인 / 거부 ────────────────────────────
void visit_result(bool ok) {
  if (ok) {
    visit = 2;
    check_step = 3;
    light_set(LIGHT_GREEN); // 통과 허가
    Serial.println(F("[game] VISIT OK"));
  } else {
    visit = 3;
    light_set(LIGHT_RED); // 거부 -> 계속 막는다
    Serial.println(F("[game] VISIT DENY"));
  }
}

void game_visit(int id, bool ok) {
  if (game_state == GS_HOLD && car_type == CAR_V && visit == 1 && id == car_id) {
    visit_result(ok);
  }
}

void game_spawn_next(byte type, byte stars) {
  next_type = type;
  next_stars = stars;
}

// ── 시작 / 종료 ─────────────────────────────────────
void game_begin() {
  randomSeed(analogRead(A2) + micros()); // 조도센서 값 + 시각으로 무작위 씨앗
  game_start(); // PC 연결 전에는 켜자마자 시작 (UART 를 붙이면 START 명령으로)
}

void game_start() {
  hp_reset();
  score = 0;
  car_id = 0;
  car_type = CAR_NONE;
  gate_close();
  light_set(LIGHT_OFF);
  sound_off();
  Serial.println(F("[game] START"));
  set_state(GS_IDLE);
}

void game_stop() {
  winch_brake();
  enter_over("STOP");
}

// ── 매 loop ─────────────────────────────────────────
void game_update(byte ticks, byte sw, bool salute) {
  state_t = state_t + ticks;

  switch (game_state) {
  case GS_STOP:
    break;

  case GS_IDLE:
    if (state_t >= SPAWN_DELAY_T) {
      spawn();
    }
    break;

  case GS_APPR:
    handle_inputs(sw, salute);
    if (game_state != GS_APPR) {
      break;
    }
    // 윈치가 멈췄다 = 정지선 도착 (또는 조준사격 브레이크, 윈치 시간 초과)
    if (winch_state == WINCH_IDLE) {
      if (car_type == CAR_SR && !fired_stop) {
        judge(J_BREACH); // 돌진형이 정지선을 돌파
        end_car();
      } else {
        Serial.print(F("[game] HOLD  dist "));
        Serial.println(car_distance, 0);
        set_state(GS_HOLD);
      }
    }
    break;

  case GS_HOLD: {
    handle_inputs(sw, salute);
    if (game_state != GS_HOLD) {
      break;
    }
    // 방문 확인 요청 중 : PC 가 없으면 3초 뒤 자동 승인 (UART 를 붙이면 PC 의 VISIT 로)
    if (visit == 1) {
      visit_wait_t = visit_wait_t + ticks;
      if (visit_wait_t >= VISIT_AUTO_T) {
        visit_result(true);
      }
    }
    unsigned int limit = (heat_level >= 1) ? HOLD_LIMIT_HOT_T : HOLD_LIMIT_T;
    if (state_t >= limit) {
      on_timeout();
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
    }
    break;

  case GS_OVER:
    if (state_t >= OVER_RESTART_T && (sw & SW1_BIT)) {
      game_start(); // SW1 로 다시 시작
    }
    break;
  }
}
