// ── 초음파 센서 (HC-SR04) : 차량 거리 ─────────────────
// VCC -> UNO 5V, GND -> GND
// Trig -> D12,  Echo -> 1kΩ -> D12   (1핀 모드 : 둘을 한 핀에 묶는다)
//
// 9차시는 Trig(A4), Echo(D12) 2핀이지만 핀이 모자라 D12 하나로 번갈아 쓴다.
//   1. D12 를 출력으로 -> Trig 에 10us HIGH  (9차시와 같음)
//   2. 바로 D12 를 입력으로 바꾼다           (추가한 부분)
//   3. Echo 가 HIGH 인 시간을 pulseIn 으로 잰다 (9차시와 같음)
//   4. 거리 (cm) = t / 58                     (9차시와 같음)
// Echo 가 HIGH 로 올라오는 건 Trig 후 약 0.5ms 뒤라 2 번에서 바꿀 시간이 충분하다.
// 1kΩ : D12 가 출력일 때 Echo 와 부딪혀도 전류를 5mA 이하로 막는다.
//
// D12 = PB4 는 PCINT 그룹 0 이지만 PCMSK0 에 PCINT4 를 켜지 않았으므로
// 스위치 인터럽트(PCINT0_vect)와 상관없다.
#include "sonar.h"

const int SONAR_PIN = 12;                     // D12 = PB4 : Trig + Echo
const unsigned long SONAR_TIMEOUT_US = 25000; // 약 4.3m. 이보다 길면 포기 (9차시와 같음)
const unsigned long SONAR_INTERVAL_MS = 60;   // 측정 간격 60ms 이상 (9차시)

float sonar_buf[3] = {-1, -1, -1}; // 최근 측정값 3개 (중앙값용)
byte sonar_idx = 0;                // 다음에 채울 칸
unsigned long sonar_read_ms = 0;   // 마지막으로 잰 시각
float car_distance = -1;           // 최종 거리 (cm). 못 재면 -1

// 거리 (cm) 를 한 번 잰다. 범위를 벗어나면 -1  (9차시 예제 2 read_distance)
float read_distance() {
  // 1. Trig : 출력으로 바꾸고 10us HIGH
  digitalWrite(SONAR_PIN, LOW);
  pinMode(SONAR_PIN, OUTPUT);
  delayMicroseconds(2);
  digitalWrite(SONAR_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_PIN, LOW);

  // 2. 바로 입력으로 바꿔서 Echo 를 받을 준비
  //    (직전에 LOW 를 써 뒀으므로 내부 풀업 없이 그냥 입력이 된다)
  pinMode(SONAR_PIN, INPUT);

  // 3. Echo 가 HIGH 인 시간
  unsigned long t = pulseIn(SONAR_PIN, HIGH, SONAR_TIMEOUT_US);
  if (t == 0) {
    return -1; // 제한시간 안에 안 돌아옴
  }
  return t / 58.0; // 4. 거리 (cm)
}

// 세 값 중 가운데 값. 하나가 튀어도 무시된다
float median3(float a, float b, float c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) { return b; }
  if ((b <= a && a <= c) || (c <= a && a <= b)) { return a; }
  return c;
}

// loop 에서 계속 부른다. SONAR_INTERVAL_MS 마다 한 번 재고, 새 값이 나오면 true
//   한 번 재는 데 최대 25ms 걸리므로 3번을 한꺼번에 재지 않고
//   60ms 마다 1번씩 재서 "최근 3개"의 중앙값을 쓴다
bool sonar_update() {
  if (millis() - sonar_read_ms < SONAR_INTERVAL_MS) {
    return false;
  }
  sonar_read_ms = millis();

  sonar_buf[sonar_idx] = read_distance();
  sonar_idx = (sonar_idx + 1) % 3;

  car_distance = median3(sonar_buf[0], sonar_buf[1], sonar_buf[2]);
  return true;
}
