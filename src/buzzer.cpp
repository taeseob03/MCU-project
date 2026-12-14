// ── 부저 (수동 부저) : 효과음 ─────────────────────────
// D10 -> 220옴 -> 부저(+),  부저(-) -> GND
//   6차시 회로도는 핀에 직접 연결이지만 220옴을 직렬로 넣었다.
//   직접 연결하면 핀이 뒤집힐 때마다 큰 전류가 흘러 같은 포트 B 의 SW3(D11), SW4(D13) 가
//   흔들려서 누르지 않은 스위치가 눌린 걸로 읽혔다. 220옴으로 전류를 약 20mA 이하로 제한한다.
//
// 6차시 예제처럼 CTC 모드 + 비교 일치 ISR 에서 부저 핀을 직접 뒤집는다.
//   6차시는 Timer1 이지만 우리는 Timer1 을 서보가 쓰므로 Timer2 를 쓴다.
//   (6차시 첫 예제도 Timer0 을 아두이노가 써서 Timer2 로 바꿔 썼다)
//   D10 은 Timer2 출력핀(OC2A = D11, OC2B = D3)이 아니라서 ISR 에서 뒤집는다.
//
// 부저 주파수 = 16MHz / (2 x 분주 x (1 + OCR2A))     (6차시와 같은 공식)
// OCR2A       = 16MHz / (2 x 분주 x 주파수) - 1
//   Timer2 는 8비트라 OCR2A 가 0 ~ 255 까지만 된다. 그래서 분주를 둘로 나눠 쓴다.
//     분주 64  : 16MHz / (2 x 64)  = 125000 -> 500Hz 이상    (예 1000Hz -> 124)
//     분주 256 : 16MHz / (2 x 256) = 31250  -> 약 123 ~ 500Hz (예 150Hz  -> 207)
#include "buzzer.h"
#include <avr/interrupt.h>

const int BUZZER_PIN = 10; // D10 = PB2

// 잡음 모드 (총성, 채널 잡음)
//   보통 : ISR 이 불릴 때마다 뒤집는다          -> 일정한 음 ("삐-")
//   잡음 : 뒤집을지 말지를 무작위로 정한다       -> 음 높이 없는 잡음 ("쏴아", "치직")
//
// 잡음 밀도 (1 ~ 4) : 빠르기는 그대로 두고 "뒤집는 횟수"를 줄인다
//   1 = 1/2 확률로 뒤집기 (꽉 찬 잡음, "탕")
//   2 = 1/4,  3 = 1/8,  4 = 1/16 (듬성듬성, "틱 틱")
//   부저는 소리 크기를 못 바꾸지만, 딸깍거리는 횟수가 줄면 작아지는 것처럼 들린다.
//   (빠르기를 낮춰서 둔하게 하면 잡음이 "부-" 하는 낮은 음처럼 들려서 이 방법을 쓴다)
//
// 구현 : LFSR 의 아래 n 비트가 모두 1 일 때만 뒤집는다 -> 확률 1/2^n
//   noise_mask = 아래 n 비트가 1 인 값  (n=1 -> 0x01, n=2 -> 0x03, n=3 -> 0x07, n=4 -> 0x0F)
//   noise_mask = 0 이면 보통 음
volatile byte noise_mask = 0;
volatile unsigned int lfsr = 0xACE1; // 무작위 값 (0 만 아니면 아무 값이나)

// D10 (PB2) 뒤집기. 두 번 불려야 한 주기 (6차시 ISR(TIMER1_COMPA_vect) 와 같음)
ISR(TIMER2_COMPA_vect) {
  if (noise_mask == 0) {
    PORTB = PORTB ^ (1 << PB2); // 보통 : 항상 뒤집기
    return;
  }

  // LFSR : 오른쪽으로 한 칸 밀고, 밀려 나간 비트가 1 이면 0xB400 과 XOR
  //   이 규칙대로 돌리면 65535 번 동안 같은 패턴이 안 나오는 가짜 난수가 된다
  byte out = lfsr & 1;
  lfsr = lfsr >> 1;
  if (out) {
    lfsr = lfsr ^ 0xB400;
  }

  // 아래 n 비트가 모두 1 일 때만 뒤집기
  if ((lfsr & noise_mask) == noise_mask) {
    PORTB = PORTB ^ (1 << PB2);
  }
}

void buzzer_begin() {
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  noInterrupts();
  // 아두이노가 Timer2 를 PWM 용으로 미리 설정해 두었으므로 = 로 통째로 덮어쓴다
  TCCR2A = (1 << WGM21); // CTC 모드 (TOP = OCR2A)
  TCCR2B = 0;            // 아직 멈춤 (분주는 buzzer_play 에서 정한다)
  TIMSK2 = 0;            // 인터럽트 꺼 둠
  interrupts();
}

// 소리 내기 (6차시 play 와 같은 순서. 주파수를 보고 분주를 고르는 부분만 추가)
//   noise = 0 이면 보통 음, 1 ~ 4 면 그 밀도의 잡음
void buzzer_play(unsigned int freq, byte noise) {
  byte cs; // 분주 비트
  unsigned long ocr;

  if (freq >= 500) {
    cs = (1 << CS22); // 분주 64  (Timer2 : CS22 CS21 CS20 = 1 0 0)
    ocr = 125000UL / freq - 1;
  } else {
    cs = (1 << CS22) | (1 << CS21); // 분주 256 (Timer2 : CS22 CS21 CS20 = 1 1 0)
    ocr = 31250UL / freq - 1;
  }
  if (ocr > 255) {
    ocr = 255; // 너무 낮은 음은 가장 낮은 음(약 122Hz)으로
  }

  noInterrupts();
  noise_mask = (1 << noise) - 1; // 0 -> 0x00, 1 -> 0x01, 2 -> 0x03, 3 -> 0x07, 4 -> 0x0F
  TCCR2B = cs;
  OCR2A = ocr;
  TCNT2 = 0;                       // 이미 새 OCR2A 보다 커져 있으면 255 까지 돌기 때문
  TIFR2 = (1 << OCF2A);            // 남아 있던 플래그 지우기 (1 을 써야 지워짐)
  TIMSK2 = TIMSK2 | (1 << OCIE2A); // 비교 일치 인터럽트 켜기
  interrupts();
}

// 소리 끄기 (6차시 stop 과 같음)
void buzzer_stop() {
  TIMSK2 = TIMSK2 & ~(1 << OCIE2A); // 인터럽트 끄기
  PORTB = PORTB & ~(1 << PB2);      // 부저 핀 LOW
}

// ── 효과음 : (주파수, 길이) 를 순서대로 재생 ──────────
// 주파수 0 = 쉼. buzzer_update() 가 millis 로 시간을 재서 다음 음으로 넘긴다.
// 세 번째 칸 : 0 = 보통 음, 1 ~ 4 = 잡음 밀도 (1 이 가장 꽉 참)
struct Note {
  unsigned int freq; // Hz (0 = 쉼). 잡음이면 잡음의 빠르기
  unsigned int ms;   // 길이
  byte noise;        // 0 = 보통 음, 1 ~ 4 = 잡음
};

// 채널 잡음 : 다이얼을 돌리는 동안 "치이이익" 이어지게 반복 재생한다.
//   밀도를 바꾸면 "다다닥" 끊겨 들려서, 빠르고 꽉 찬 잡음(밀도 1) 하나만 쓴다
const Note SND_STATIC[] = {{6000, 100, 1}};
// 무전 송신 : 군 무전기처럼 "칙 - 삐익 - 칙"
//   스켈치 잡음(칙) -> 낮은 송신음 -> 끝날 때 잡음 꼬리
const Note SND_RADIO[] = {{6000, 50, 1}, {0, 30, 0}, {700, 180, 0}, {0, 30, 0}, {6000, 90, 1}};
// 총성 한 발 : 꽉 찬 잡음으로 "탕" -> 점점 듬성해지며 사라진다 -> 다음 발까지 쉼
//   여러 발은 sound_shot(발 수) 로 이 표를 반복한다
//   크게 들리는 건 꽉 찬 잡음(밀도 1) 구간이라 이 부분을 길게 두고, 꼬리는 짧게 한다
const Note SND_SHOT[] = {{4000, 80, 1}, {4000, 50, 2}, {4000, 40, 3}, {0, 120, 0}};
// 사이렌 : 공습경보처럼 낮은 음에서 천천히 "우우웅~" 올라갔다 내려오기 반복
//   350 -> 700Hz 를 25Hz 씩 60ms 마다 올리고 다시 내린다 (한 번 왕복 약 1.7초)
const Note SND_SIREN[] = {
    {350, 60, 0}, {375, 60, 0}, {400, 60, 0}, {425, 60, 0}, {450, 60, 0}, {475, 60, 0},
    {500, 60, 0}, {525, 60, 0}, {550, 60, 0}, {575, 60, 0}, {600, 60, 0}, {625, 60, 0},
    {650, 60, 0}, {675, 60, 0}, {700, 60, 0}, {675, 60, 0}, {650, 60, 0}, {625, 60, 0},
    {600, 60, 0}, {575, 60, 0}, {550, 60, 0}, {525, 60, 0}, {500, 60, 0}, {475, 60, 0},
    {450, 60, 0}, {425, 60, 0}, {400, 60, 0}, {375, 60, 0}};
// 선임 뒤척임 "음..." : 낮은 음이 조금 내려간다
const Note SND_MUMBLE[] = {{180, 300, 0}, {160, 400, 0}};
// 선임 기상 : 올라가는 세 음 "빠바밤"
const Note SND_WAKE[] = {{500, 120, 0}, {0, 40, 0}, {700, 120, 0}, {0, 40, 0}, {1000, 250, 0}};
// 온열 단계가 바뀔 때 알림음 : "삐 삐 삐"
const Note SND_HEAT[] = {{900, 150, 0}, {0, 100, 0}, {900, 150, 0}, {0, 100, 0}, {900, 150, 0}};
// 수하 경고음 : 높은 음 두 번 "삐익 삐익"
const Note SND_WARN[] = {{1500, 150, 0}, {0, 60, 0}, {1500, 150, 0}};
// 틀린 채널 혼선음 : 꽉 찬 잡음 -> 듬성한 잡음 "지지직"
const Note SND_JAM[] = {{6000, 250, 1}, {4000, 200, 2}, {6000, 150, 1}};

// 배열 칸 수 (전체 바이트 / 한 칸 바이트)
#define SND_LEN(x) (sizeof(x) / sizeof(x[0]))

const Note* snd_seq = 0;       // 지금 재생 중인 효과음 (0 = 없음)
byte snd_len = 0;              // 효과음 칸 수
byte snd_idx = 0;              // 지금 몇 번째 칸
bool snd_loop = false;         // 끝나면 처음부터 다시 (사이렌, 무전 잡음)
byte snd_repeat = 0;           // 끝난 뒤 몇 번 더 반복할지 (총성 여러 발)
unsigned long snd_step_ms = 0; // 지금 칸을 시작한 시각

// 지금 칸의 음을 낸다
void snd_play_step() {
  if (snd_seq[snd_idx].freq == 0) {
    buzzer_stop(); // 쉼
  } else {
    buzzer_play(snd_seq[snd_idx].freq, snd_seq[snd_idx].noise);
  }
  snd_step_ms = millis();
}

// 효과음 시작. 재생 중인 소리가 있으면 끊고 바로 바뀐다
void sound_start(const Note* seq, byte len, bool loop) {
  snd_seq = seq;
  snd_len = len;
  snd_loop = loop;
  snd_repeat = 0;
  snd_idx = 0;
  snd_play_step();
}

void sound_radio() { sound_start(SND_RADIO, SND_LEN(SND_RADIO), false); }
void sound_siren() { sound_start(SND_SIREN, SND_LEN(SND_SIREN), true); }
void sound_mumble() { sound_start(SND_MUMBLE, SND_LEN(SND_MUMBLE), false); }
void sound_wake() { sound_start(SND_WAKE, SND_LEN(SND_WAKE), false); }
void sound_heat() { sound_start(SND_HEAT, SND_LEN(SND_HEAT), false); }
void sound_warn() { sound_start(SND_WARN, SND_LEN(SND_WARN), false); }
void sound_jam() { sound_start(SND_JAM, SND_LEN(SND_JAM), false); }

// 총성 n 발 (예 : 경고사격 1발, 조준사격 3발)
void sound_shot(byte n) {
  if (n == 0) {
    return;
  }
  sound_start(SND_SHOT, SND_LEN(SND_SHOT), false);
  snd_repeat = n - 1; // 첫 발은 지금 나가므로 남은 발 수
}

// 효과음 끄기 (반복 중인 사이렌을 멈출 때 등)
void sound_off() {
  snd_seq = 0;
  buzzer_stop();
}

bool sound_busy() {
  return snd_seq != 0;
}

bool sound_looping() { // 반복 소리(사이렌, 무전 잡음)가 나고 있는가
  return snd_seq != 0 && snd_loop;
}

// 다이얼을 돌리는 동안 "지지직" 계속, 멈추면 끄기
//   다른 효과음(총성, 무전, 사이렌)이 나고 있으면 끼어들지 않는다
void sound_static_update(bool turning) {
  if (turning) {
    if (snd_seq == 0) {
      sound_start(SND_STATIC, SND_LEN(SND_STATIC), true); // 반복 재생
    }
  } else if (snd_seq == SND_STATIC) {
    sound_off();
  }
}

// loop 에서 계속 부른다. 지금 칸의 길이가 지나면 다음 칸으로
void buzzer_update() {
  if (snd_seq == 0) {
    return;
  }
  if (millis() - snd_step_ms < snd_seq[snd_idx].ms) {
    return;
  }

  snd_idx = snd_idx + 1;
  if (snd_idx >= snd_len) {
    if (snd_loop) {
      snd_idx = 0; // 처음부터 다시 (계속)
    } else if (snd_repeat > 0) {
      snd_repeat = snd_repeat - 1;
      snd_idx = 0; // 처음부터 다시 (남은 횟수만큼)
    } else {
      sound_off(); // 끝
      return;
    }
  }
  snd_play_step();
}
