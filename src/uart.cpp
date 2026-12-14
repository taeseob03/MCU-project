// ── UART PC 통신 (정리 문서 6장) ───────────────────────
// 설정 : 9600bps, 8N1, 흐름제어 없음, ASCII, 줄 끝 LF (CR 은 무시)
//   Serial.begin(9600) 이 UART 를 8비트 / 패리티 없음 / 정지비트 1개로 설정한다 (5차시 설명)
//   9600 인 이유 : NeoPixel show() 가 약 0.6ms 동안 인터럽트를 끄는데,
//   9600 이면 한 글자가 약 1.04ms 라 그동안 받은 글자를 잃지 않는다.
//
// 패킷 : $<종류>[,필드...]*<체크섬>\n      최대 64바이트
//   체크섬 = '$' 와 '*' 사이 모든 바이트를 XOR 한 값, 대문자 16진 2자리
//   예) $PING*10
//
// PC -> UNO 명령 (응답 $OK,<명령> 또는 $ERR,<코드>,<명령>)
//   PING  CHTBL  GEN  START  STOP  SPAWN  VISIT  SLEEP  RESUME  SIM  LIGHT  GET
// UNO -> PC
//   $STAT,<상태>,<거리>,<온도>,<습도>,<열지수>,<단계>,<채널>,<HP>,<점수>,<신호등>,<다이얼>,<선임>   0.5초마다
//   $EVT,...   게임 이벤트 (game.cpp, cds.cpp, heat.cpp 에서 EVT() 로 보낸다)
//
// 오류 코드 : 1 CHECKSUM, 2 UNKNOWN, 3 ARGS, 4 STATE, 5 OVERFLOW
// '$' 앞의 바이트, 빈 줄은 무시한다. 디버그용 "[game] ..." 줄도 '$' 가 없어서 PC 가 무시한다.
#include "uart.h"
#include <stdarg.h> // va_list : 4차시 Printf
#include <stdio.h>  // vsnprintf_P
#include <stdlib.h> // strtol, strtod, dtostrf
#include <string.h> // strcmp, strtok, strchr
#include "game.h"
#include "sonar.h"
#include "dial.h"
#include "hp.h"
#include "heat.h"
#include "searchlight.h"
#include "traffic_light.h"
#include "senior.h"

const unsigned long STAT_INTERVAL_MS = 500; // 상태 보내는 간격
const byte RX_MAX = 64;                     // 패킷 최대 길이

char rx_buf[RX_MAX + 1]; // 받는 중인 패킷 ('$' 부터)
byte rx_len = 0;
bool rx_on = false;      // '$' 를 받고 '\n' 을 기다리는 중인가
unsigned long stat_ms = 0;
unsigned long uart_last_rx_ms = 0;
bool chtbl_ok = false; // PC 가 CHTBL 을 보냈는가 (START 전에 필요)

const char HEX_DIGIT[] = "0123456789ABCDEF";

void uart_begin() {
  Serial.begin(9600);
}

// ── 보내기 (4차시 Printf 와 같은 방식 + 체크섬) ────────
// 형식대로 글자를 만든 뒤 앞에 '$', 뒤에 '*' + 체크섬 + '\n' 을 붙인다
void uart_send_P(const char* fmt_P, ...) {
  char body[72];
  va_list args;
  va_start(args, fmt_P);
  vsnprintf_P(body, sizeof(body), fmt_P, args); // 형식 문자열은 Flash 에서 읽는다
  va_end(args);

  byte cs = 0;
  for (byte i = 0; body[i] != '\0'; i++) {
    cs = cs ^ body[i]; // '$' 와 '*' 사이 모든 바이트 XOR
  }

  Serial.write('$');
  Serial.print(body);
  Serial.write('*');
  Serial.write(HEX_DIGIT[cs >> 4]);
  Serial.write(HEX_DIGIT[cs & 0x0F]);
  Serial.write('\n');
}

void send_ok(const char* cmd) {
  uart_send_P(PSTR("OK,%s"), cmd);
}

void send_err(byte code, const char* cmd) {
  uart_send_P(PSTR("ERR,%d,%s"), code, cmd);
}

// 실수를 소수점 1자리 글자로 (아두이노 vsnprintf 는 %f 를 지원하지 않는다 -> dtostrf)
void fmt1(float v, char* out) {
  if (isnan(v)) {
    strcpy(out, "-");
  } else {
    dtostrf(v, 1, 1, out);
  }
}

const char* state_name() {
  switch (game_state) {
  case GS_STOP: return "STOP";
  case GS_IDLE: return "IDLE";
  case GS_APPR: return "APPR";
  case GS_HOLD: return "HOLD";
  case GS_RESULT:
  case GS_RETURN: return "PASS";
  default: return "OVER";
  }
}

// $STAT,<상태>,<거리cm>,<온도>,<습도>,<열지수>,<단계>,<채널>,<HP>,<점수>,<신호등>,<다이얼>,<선임>
//   선임 : 깨어 있으면 -1, 자고 있으면 깨우기 진행률 % (흔든 횟수 / 8, 0 ~ 87)
//   신호등 : light_mode (0 끔, 1 빨강, 2 노랑, 3 초록, 4 빨강 빠른 점멸, 5 전체 점멸)
//   다이얼 : 가변저항 ADC 값 0 ~ 1023 (PC 가 무전기 주파수 숫자로 바꿔 보여 준다)
void send_stat() {
  char t[8], h[8], hi[8];
  fmt1(air_temp, t);
  fmt1(air_humi, h);
  fmt1(heat_index, hi);
  uart_send_P(PSTR("STAT,%s,%d,%s,%s,%s,%d,%d,%d,%ld,%d,%d,%d"), state_name(), (int)car_distance, t, h, hi,
              heat_level, radio_ch, hp, score, light_mode, pot_last, senior_percent());
}

// ── 숫자 필드 검사 ──────────────────────────────────
// 글자 전체가 정수이고 lo ~ hi 안이면 true
bool to_int(const char* s, long lo, long hi, long* out) {
  if (s == 0 || *s == '\0') {
    return false;
  }
  char* end;
  long v = strtol(s, &end, 10);
  if (*end != '\0' || v < lo || v > hi) {
    return false;
  }
  *out = v;
  return true;
}

bool to_float(const char* s, float lo, float hi, float* out) {
  if (s == 0 || *s == '\0') {
    return false;
  }
  char* end;
  double v = strtod(s, &end);
  if (*end != '\0' || v < lo || v > hi) {
    return false;
  }
  *out = v;
  return true;
}

// ── 명령 처리 ───────────────────────────────────────
// f[0] = 명령 이름, f[1..] = 필드, n = 필드 개수 (명령 이름 포함)
void run_command(char** f, byte n) {
  const char* cmd = f[0];
  long v;

  if (strcmp(cmd, "PING") == 0) {
    uart_send_P(PSTR("PONG"));

  } else if (strcmp(cmd, "GET") == 0) {
    send_stat();

  } else if (strcmp(cmd, "CHTBL") == 0) { // $CHTBL,<상황실>,<군사경찰>,<의무대>,<당직사령>
    if (n != 5) { send_err(3, cmd); return; }
    byte t[4];
    for (byte i = 0; i < 4; i++) {
      if (!to_int(f[i + 1], 1, 8, &v)) { send_err(3, cmd); return; }
      t[i] = v;
      for (byte j = 0; j < i; j++) {
        if (t[j] == t[i]) { send_err(3, cmd); return; } // 채널 중복
      }
    }
    for (byte i = 0; i < 4; i++) { chtbl[i] = t[i]; }
    chtbl_ok = true;
    send_ok(cmd);

  } else if (strcmp(cmd, "GEN") == 0) { // $GEN,<별>[,<별>...]  최대 4
    if (n < 2 || n > 5) { send_err(3, cmd); return; }
    byte t[4];
    for (byte i = 0; i < n - 1; i++) {
      if (!to_int(f[i + 1], 1, 4, &v)) { send_err(3, cmd); return; }
      t[i] = v;
    }
    for (byte i = 0; i < n - 1; i++) { gen_list[i] = t[i]; }
    gen_count = n - 1;
    send_ok(cmd);

  } else if (strcmp(cmd, "START") == 0) { // $START  또는  $START,T (교관 모드 : 고른 차만)
    bool manual = (n == 2 && strcmp(f[1], "T") == 0);
    if (n > 2 || (n == 2 && !manual)) { send_err(3, cmd); return; }
    if (!chtbl_ok || (game_state != GS_STOP && game_state != GS_OVER)) { send_err(4, cmd); return; }
    send_ok(cmd);
    game_start(manual);

  } else if (strcmp(cmd, "STOP") == 0) {
    if (game_state == GS_STOP || game_state == GS_OVER) { send_err(4, cmd); return; }
    send_ok(cmd);
    game_stop();

  } else if (strcmp(cmd, "SPAWN") == 0) { // $SPAWN,<종류>[,<별>]
    if (n < 2 || n > 3) { send_err(3, cmd); return; }
    byte type = CAR_NONE;
    const char* k = f[1];
    if (strcmp(k, "G") == 0) { type = CAR_G; }
    else if (strcmp(k, "U") == 0) { type = CAR_U; }
    else if (strcmp(k, "V") == 0) { type = CAR_V; }
    else if (strcmp(k, "S") == 0) { type = (random(2) == 0) ? CAR_SC : CAR_SR; }
    else if (strcmp(k, "SC") == 0) { type = CAR_SC; }
    else if (strcmp(k, "SR") == 0) { type = CAR_SR; }
    else if (strcmp(k, "F") == 0) { type = CAR_F; }
    if (type == CAR_NONE) { send_err(3, cmd); return; }
    long stars = 0;
    if (n == 3 && !to_int(f[2], 1, 4, &stars)) { send_err(3, cmd); return; }
    game_spawn_next(type, stars);
    send_ok(cmd);

  } else if (strcmp(cmd, "VISIT") == 0) { // $VISIT,<id>,<0/1>
    long id, ok;
    if (n != 3 || !to_int(f[1], 1, 32000, &id) || !to_int(f[2], 0, 1, &ok)) { send_err(3, cmd); return; }
    if (!game_visit(id, ok == 1)) { send_err(4, cmd); return; } // 요청한 방문 차량이 없음
    send_ok(cmd);

  } else if (strcmp(cmd, "SLEEP") == 0) { // $SLEEP,<0/1>  선임 깨우기 / 재우기 (교관)
    if (n != 2 || !to_int(f[1], 0, 1, &v)) { send_err(3, cmd); return; }
    if (game_state == GS_STOP || game_state == GS_OVER) { send_err(4, cmd); return; }
    if (v == 1) { senior_sleep(); } else { senior_wakeup(false); }
    send_ok(cmd);

  } else if (strcmp(cmd, "RESUME") == 0) {
    send_err(4, cmd); // 온열 위험 정지는 아직 없음 -> 지금은 항상 정지 상태가 아님

  } else if (strcmp(cmd, "SIM") == 0) { // $SIM,<온도>,<습도>  또는  $SIM,OFF
    if (n == 2 && strcmp(f[1], "OFF") == 0) {
      heat_clear_sim();
      send_ok(cmd);
      return;
    }
    float t, h;
    if (n != 3 || !to_float(f[1], -40, 80, &t) || !to_float(f[2], 0, 100, &h)) { send_err(3, cmd); return; }
    heat_set_sim(t, h);
    send_ok(cmd);

  } else if (strcmp(cmd, "LIGHT") == 0) { // $LIGHT,<0/1>
    if (n != 2 || !to_int(f[1], 0, 1, &v)) { send_err(3, cmd); return; }
    searchlight_set(v == 1);
    send_ok(cmd);

  } else {
    send_err(2, cmd); // 없는 명령
  }
}

// 받은 한 줄 ('$' 부터 '\n' 앞까지) 을 검사하고 실행한다
void handle_packet() {
  rx_buf[rx_len] = '\0';
  uart_last_rx_ms = millis();

  // ① '*' 와 체크섬 2자리 확인
  char* star = strchr(rx_buf, '*');
  if (star == 0 || strlen(star) != 3) {
    send_err(1, "-");
    return;
  }
  byte cs = 0;
  for (char* p = rx_buf + 1; p < star; p++) {
    cs = cs ^ *p;
  }
  long got;
  char hex[3] = {star[1], star[2], '\0'};
  char* end;
  got = strtol(hex, &end, 16);
  if (*end != '\0' || got != cs) {
    send_err(1, "-");
    return;
  }
  *star = '\0'; // 체크섬 부분 떼기

  // ② ',' 로 나누기 (strtok) -> f[0] 명령, f[1..] 필드
  char* f[8];
  byte n = 0;
  char* tok = strtok(rx_buf + 1, ",");
  while (tok != 0 && n < 8) {
    f[n] = tok;
    n = n + 1;
    tok = strtok(0, ",");
  }
  if (n == 0) {
    return; // 빈 패킷은 무시
  }
  run_command(f, n);
}

// loop 에서 계속 부른다
void uart_update() {
  // 받기 : 한 글자씩 모아서 '\n' 이 오면 처리
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '$') { // 새 패킷 시작 ('$' 앞의 바이트는 버린다)
      rx_on = true;
      rx_len = 0;
      rx_buf[rx_len++] = c;
    } else if (!rx_on || c == '\r') {
      // 패킷 밖의 글자, CR 은 무시
    } else if (c == '\n') {
      rx_on = false;
      handle_packet();
    } else if (rx_len >= RX_MAX) { // '\n' 없이 64바이트 넘음 -> 다음 '$' 까지 버림
      rx_on = false;
      send_err(5, "-");
    } else {
      rx_buf[rx_len++] = c;
    }
  }

  // 보내기 : 0.5초마다 상태
  if (millis() - stat_ms >= STAT_INTERVAL_MS) {
    stat_ms = millis();
    send_stat();
  }
}
