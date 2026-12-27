// 드론 1차 본체 추력 시험대 (Arduino Uno / Nano)
// 시리얼 모니터 115200, 줄 끝 "새 줄". 명령은 h 로 본다.
#include <Servo.h>
#include <EEPROM.h>
#include <avr/wdt.h>

const byte PIN_DT = 3, PIN_SCK = 4;          // HX711
const byte PIN_STOP = 2;                     // 정지 버튼: 상시닫힘(NC) 접점, 다른 쪽은 GND. 선이 빠져도 정지
const byte PIN_ESC[2] = {5, 6};              // 모터 위, 아래
const byte PIN_VANE[4] = {7, 8, 9, 10};      // 베인 서보 0~3

const byte MAX_PCT = 60;                     // 출력 상한 %. 처음에는 30 으로 낮춰 시작해도 됨
const unsigned long RUN_LIMIT_MS = 15000;    // 한 번 돌 수 있는 최대 시간
const unsigned long ARM_LIMIT_MS = 60000;    // 시동 허가가 유지되는 시간
const float LIMIT_G = 2500;                  // 덕트 축 기준 이 힘(gf)을 넘으면 정지
const int VANE_MAX = 25;                     // 베인 최대 각도(도)
const float US_PER_DEG = 10.0;               // 서보 1도당 펄스 폭. 실제 각도를 재서 고칠 것

Servo esc[2], vane[4];
float gPerCount = 0;                         // 보정값. 0 이면 아직 보정 전
long zero = 0, raw = 0;
float grams = 0;
float pct = 0, target = 0;
bool armed = false, sweeping = false, spun = false;
byte motors = 3;                             // 비트 0 = 위, 비트 1 = 아래
int vaneDeg[4] = {0, 0, 0, 0};
unsigned long tArm = 0, tRun = 0, tSample = 0, tRamp = 0, tStep = 0;
char line[24];
byte len = 0;

bool cellReady() { return digitalRead(PIN_DT) == LOW; }

long readCell() {
  unsigned long v = 0;
  for (byte i = 0; i < 25; i++) {            // 24비트 + 이득 128 선택 1펄스
    noInterrupts();                          // SCK 가 60 us 넘게 켜지면 HX711 이 잠든다
    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(1);
    if (i < 24) v = (v << 1) | digitalRead(PIN_DT);
    digitalWrite(PIN_SCK, LOW);
    interrupts();
    delayMicroseconds(1);
  }
  if (v & 0x800000UL) v |= 0xFF000000UL;
  return (long)v;
}

void writeMotors() {
  for (byte i = 0; i < 2; i++)
    esc[i].writeMicroseconds((motors >> i) & 1 ? 1000 + (int)(pct * 10) : 1000);
}

void stopAll(const __FlashStringHelper *why) {
  bool was = armed || pct > 0;
  pct = target = 0;
  armed = sweeping = spun = false;
  writeMotors();
  if (was) { Serial.print(F("# 정지: ")); Serial.println(why); }
}

bool average(byte n, long &out) {            // 모터가 멈춘 상태에서만 부른다
  long sum = 0;                              // 24비트 x 최대 20개라 넘치지 않음
  for (byte i = 0; i < n; i++) {
    unsigned long t = millis();
    wdt_reset();
    while (!cellReady())
      if (millis() - t > 400) { Serial.println(F("# HX711 응답 없음. 배선 확인")); return false; }
    sum += readCell();
  }
  out = sum / n;
  tSample = millis();
  return true;
}

void help() {
  Serial.println(F("# t 영점 | c 1000 보정(1000 g 당기는 중) | a 시동 허가 | p 20 출력 20% | w 계단 시험"));
  Serial.println(F("# m 1 위 모터만, m 2 아래만, m 3 둘 다 | v 0 10 베인0 을 10도 | x 정지"));
}

void command(char *s) {
  char c = s[0];
  int a = 0, b = 0;
  int n = sscanf(s + 1, "%d %d", &a, &b);
  if (c == 'x') stopAll(F("명령"));
  else if (c == 'h') help();
  else if (c == 't' || c == 'c' || c == 'm') {
    if (armed) { Serial.println(F("# 먼저 x 로 멈추세요")); return; }
    if (c == 't') { if (average(20, zero)) Serial.println(F("# 영점 완료")); }
    else if (c == 'm') { if (n >= 1 && a >= 1 && a <= 3) { motors = a; Serial.print(F("# 모터 선택 ")); Serial.println(a); } }
    else {
      long v;
      if (n < 1 || a < 100) { Serial.println(F("# 예: c 1000 (100 g 이상)")); return; }
      if (!average(20, v)) return;
      if (labs(v - zero) < 2000) { Serial.println(F("# 변화가 너무 작음. 배선과 당김 확인")); return; }
      gPerCount = (float)a / (v - zero);
      EEPROM.put(0, gPerCount);
      Serial.print(F("# 보정 완료 g/count = ")); Serial.println(gPerCount, 6);
    }
  }
  else if (c == 'a') {
    if (gPerCount == 0) Serial.println(F("# 보정(c)을 먼저 하세요"));
    else if (digitalRead(PIN_STOP) == HIGH) Serial.println(F("# 정지 버튼이 눌렸거나 선이 빠짐"));
    else if (millis() - tSample > 500) Serial.println(F("# 로드셀 신호 없음"));
    else { armed = true; spun = false; tArm = millis(); Serial.println(F("# 시동 허가. 1 m 밖으로 물러나세요")); }
  }
  else if (c == 'p') {
    if (!armed) { Serial.println(F("# a 를 먼저 입력")); return; }
    if (n < 1) return;                       // 숫자가 없으면 무시
    sweeping = false;
    target = constrain(a, 0, (int)MAX_PCT);
  }
  else if (c == 'w') {
    if (!armed) { Serial.println(F("# a 를 먼저 입력")); return; }
    if (pct > 0) { Serial.println(F("# 멈춘 상태에서 시작하세요")); return; }
    sweeping = true; target = 10; tStep = millis();
  }
  else if (c == 'v') {
    if (n == 2 && a >= 0 && a < 4) {
      vaneDeg[a] = constrain(b, -VANE_MAX, VANE_MAX);
      vane[a].writeMicroseconds(1500 + (int)(vaneDeg[a] * US_PER_DEG));
    }
  }
}

void setup() {
  wdt_disable();
  pinMode(PIN_STOP, INPUT_PULLUP);
  pinMode(PIN_DT, INPUT_PULLUP);
  pinMode(PIN_SCK, OUTPUT);
  digitalWrite(PIN_SCK, LOW);
  for (byte i = 0; i < 2; i++) { esc[i].writeMicroseconds(1000); esc[i].attach(PIN_ESC[i], 1000, 2000); }
  for (byte i = 0; i < 4; i++) { vane[i].writeMicroseconds(1500); vane[i].attach(PIN_VANE[i], 1000, 2000); }
  Serial.begin(115200);
  EEPROM.get(0, gPerCount);
  if (isnan(gPerCount) || fabs(gPerCount) > 1) gPerCount = 0;
  help();
  Serial.println(F("ms,pct,force_gf,raw,motors,v0,v1,v2,v3"));
  wdt_enable(WDTO_1S);                       // 프로그램이 1초 멈추면 재시작 = 모터 정지
}

void loop() {
  wdt_reset();
  unsigned long now = millis();
  if (digitalRead(PIN_STOP) == HIGH) stopAll(F("버튼"));

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'x' || (ch == ' ' && len == 0)) { stopAll(F("명령")); len = 0; }
    else if (ch == '\n' || ch == '\r') { line[len] = 0; if (len) command(line); len = 0; }
    else if (len < sizeof(line) - 1) line[len++] = ch;
  }
  now = millis();

  if (cellReady()) {
    raw = readCell();
    grams = (raw - zero) * gPerCount;
    tSample = now;
    if (armed && fabs(grams) > LIMIT_G) stopAll(F("힘 한계 초과"));
    if (armed) {
      Serial.print(now); Serial.print(','); Serial.print(pct, 0); Serial.print(',');
      Serial.print(grams, 1); Serial.print(','); Serial.print(raw); Serial.print(','); Serial.print(motors);
      for (byte i = 0; i < 4; i++) { Serial.print(','); Serial.print(vaneDeg[i]); }
      Serial.println();
    }
  }
  if (!armed) return;

  if (now - tSample > 500) { stopAll(F("로드셀 신호 끊김")); return; }
  if (pct > 0 && !spun) { spun = true; tRun = now; }
  if (spun && now - tRun > RUN_LIMIT_MS) { stopAll(F("시간 제한")); return; }
  if (!spun && now - tArm > ARM_LIMIT_MS) { stopAll(F("시동 허가 만료")); return; }

  if (sweeping && now - tStep > 2000) {      // 2초마다 10%씩, 상한에서 끝
    tStep = now;
    if (target >= MAX_PCT) { stopAll(F("계단 시험 끝")); return; }
    target = min(target + 10, (float)MAX_PCT);
  }
  if (now - tRamp >= 20) {                   // 올릴 때 초당 20%, 내릴 때는 바로
    tRamp = now;
    pct = target < pct ? target : min(pct + 0.4f, target);
    writeMotors();
  }
}
