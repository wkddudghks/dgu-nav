/*
 * 길잡이 로봇 — 코코아팹 스마트 모빌리티 키트 (우노 + Sensor Shield v5.0 + 메카넘 휠)
 * 주행: 벽 따라가기(초음파 앞·좌·우) + MPU6050 자이로 90° 회전
 * 장애물 대응 4가지 모드 비교: 규칙(R) / 선충 커넥톰(W) / 병합(H) / 학습(L)
 *   - 커넥톰 계산은 ESP32(car_brain.ino)가 함: 우노가 "NOSE"를 보내면 ESP32가 "ACT ..."로 동작을 알려줌
 *   - 학습 모드는 동작이 끝난 뒤 "DONE 앞거리"를 보내 ESP32가 보상을 계산하게 함
 *
 * ── 핀 ───────────────────────────────────────────────
 *  앞 초음파 Trig 8 / Echo 9 (키트 기존)   왼쪽 Trig 2 / Echo 3   오른쪽 Trig 6 / Echo 7
 *  MPU6050 → 쉴드 IIC 포트                   ESP32 → D4(RX)·D5(TX, 10kΩ : 10kΩ×2 분압) + GND
 *
 * ── 준비 ─────────────────────────────────────────────
 *  Kocoafab_SmartMobility 라이브러리 (키트 자료) / 보드 Arduino Uno / 시리얼 모니터 9600 "새 줄"
 *
 * ── 시리얼 명령 ───────────────────────────────────────
 *  TEST MOTOR / TEST SONAR / TEST GYRO / TEST SPEED / TEST WALL
 *  MODE R | MODE W | MODE H | MODE L   (ESP32 키패드의 '*'로도 바꿈)
 *  PARAM 300 600 400 30 12 4000 1      (규칙 물러남/돌기/앞으로 ms, 시작·안전 거리 cm, 갇힘 ms, 도착 후 출발 방향 보기 — 웹 설정이 자동으로 보냄)
 *  FACE ON | FACE OFF                   (도착하면 출발 전 방향으로 돌아서기)
 *  ROUTE R,S,F150               STOP
 *
 * ── 경로 단계 ─────────────────────────────────────────
 *  L / R        다음 갈림길에서 왼쪽 / 오른쪽     S  다음 갈림길 지나치기
 *  L<cm> / R<cm> 약 <cm> 간 뒤의 갈림길에서 회전 (85% 전 문틈 무시, 115%까지 안 보이면 그 자리에서 회전,
 *               70% 넘어 앞이 막히면 복도 모서리로 보고 회전)  ← 차 ESP32(car_nav)가 지도에서 만들어 보냄
 *  <  >  U      그 자리에서 왼쪽 / 오른쪽 90°, 180° 회전
 *  F<cm>        <cm> 가고 멈춤 (80% 넘어 앞이 막히면 도착)      W<cm>  앞벽이 <cm> 되면 멈춤
 *  G<cm>        네모방용: 벽 따라가기 없이 자이로로 방향을 지키며 <cm> 직진 후 멈춤 (80% 넘어 막히면 도착)
 *  ※ W·H·L 모드는 ESP32가 연결돼 있어야 동작
 *
 * ── 장애물을 피해도 목적지를 잃지 않게 (모든 모드) ──────────────
 *  장애물 대응 중 앞·뒤로 움직인 거리를 자이로 방향과 함께 기록 → 끝나면
 *   ① 원래 방향으로 정확히 복귀 (90° 넘게 틀어졌으면 90° 회전부터)
 *   ② 진행 방향으로 간 거리는 남은 거리에서 빼고, 뒤로 간 거리는 더함
 *   ③ 옆으로 밀린 거리(G 직진)는 다음 직진 구간 길이에 반영, 마지막 구간이면 옆으로 되돌아감
 * ── ㄷ자 갇힘 탈출 (커넥톰·병합·학습) — 지금은 꺼 둠: TRAP_ESCAPE = false ──
 *  앞·왼쪽·오른쪽 초음파가 4초 동안 모두 30cm 안쪽이면 → 양옆이 트일 때까지 쭉 후진(최대 4초)
 *   → 더 넓은 쪽으로 90° 돌아 앞이 트인 만큼(최대 35cm) 가서 길 찾기 → 원래 방향으로 복귀
 */
#include <Kocoafab_SmartMobility.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <stdio.h>

// 코코아팹 라이브러리가 F를 다른 뜻(방향)으로 써서 아두이노 F("...") 대신 FS("...") 사용
#define FS(s) (reinterpret_cast<const __FlashStringHelper *>(PSTR(s)))

// 아두이노 IDE가 함수 선언을 맨 위에 자동으로 만들기 때문에 자료형은 함수보다 먼저 선언
enum State { IDLE, DRIVE, CENTER, PASS, FINAL, WALLTEST };
struct Step { char type; int value; };

Kocoafab_SmartMobility sm = Kocoafab_SmartMobility();
SoftwareSerial esp(4, 5);   // RX, TX

// ===== 핀 =====
// 배선도 기준: 앞 = D8(Trig)/D9(Echo), 왼쪽 = D2/D3, 오른쪽 = D6/D7
const byte TRIG_F = 8, ECHO_F = 9, TRIG_L = 2, ECHO_L = 3, TRIG_R = 6, ECHO_R = 7;
// 왼쪽 초음파가 아직 없으면 false: 왼쪽은 "벽 있음"으로 간주 (왼쪽 갈림길은 못 알아챔)
const bool HAS_LEFT = true;     // 갇힘 탈출(초음파 3개 모두 감지)에 꼭 필요

// ===== 조정값 =====
int   SPEED          = 100;
int   SLOW_SPEED     = 70;    // 방향 되돌리기용
float SPEED_CM_S     = 13.3;  // 실제 속도 (처음 20으로 잡았는데 실제로는 약 1.5배 느려서 20 ÷ 1.5). TEST SPEED로 재면 더 정확
const int WALL_TARGET   = 25, WALL_DEADBAND = 4;
const int OPEN_CM       = 60;
const unsigned long OPEN_CONFIRM_MS = 500, CENTER_MS = 600, EXIT_MS = 900, PASS_TIMEOUT_MS = 5000;
const unsigned long DRIVE_TIMEOUT_MS = 60000;
const float TURN_DEG = 90.0, TURN_EARLY = 8.0;
const unsigned long TURN_FALLBACK_MS = 900;
// 장애물 대응 (시뮬레이션과 같은 기준)
// 아래 값들은 웹(장애물 대응 설정 화면)에서 바꾸면 ESP32가 PARAM 명령으로 보내 줌
int TRIG_CM   = 30;     // 이보다 가까우면 장애물 대응 시작
int SAFE_CM   = 12;     // 병합: 이보다 가까우면 먼저 물러남
const int TOUCH_CM  = 5;      // 이보다 가까우면 "접촉"으로 기록
unsigned long STUCK_MS = 4000;             // 병합: 앞 거리 변화 없이 이만큼 지나면 규칙으로 탈출
const unsigned long EPISODE_TIMEOUT = 60000; // 장애물 대응이 이만큼 길어지면 실패
const bool TRAP_ESCAPE = false;             // ㄷ자 자동 후진 탈출 끔 (각 방식 자체 대응만 비교). 다시 쓰려면 true
const unsigned long TRAP_MS = 4000;          // 커넥톰·병합·학습: 초음파 3개가 모두 이만큼 막혀 있으면 갇힘 탈출
const unsigned long TRAP_BACK_MAX_MS = 4000; // 갇힘 탈출: 쭉 후진하는 최대 시간
const int SIDE_OPEN_CM = 45;                 // 갇힘 탈출: 양옆이 이보다 멀면 ㄷ자 밖으로 나온 것
const int SEARCH_MAX_CM = 80;                // 갇힘 탈출: 넓은 쪽으로 돌아 원래 방향이 트일 때까지 가는 최대 거리
const int CAR_HALF_CM = 15;                  // 원래 방향이 트인 뒤 차 몸통이 지나가도록 더 가는 거리 (차 폭 15cm의 절반 + 여유)
const int LAT_FIX_CM = 6;                    // 옆으로 이만큼 넘게 밀렸으면 바로잡음
int RULE_BACK_MS = 300, RULE_TURN_MS = 600, RULE_FWD_MS = 400;   // 규칙: 물러남 / 비켜 돌기 / 앞으로
bool FACE_START = true;            // 도착하면 자이로로 출발 전 방향을 다시 바라봄 (웹 설정 / FACE ON|OFF)

// ===== 자이로 & 방향 =====
const int MPU = 0x68;
bool gyroOk = false;
float gyroBias = 0, heading = 0;   // heading: 출발 후 누적 회전각(°)
unsigned long lastGyroUs = 0;
int cwSign = -1;                   // 오른쪽(CW)으로 돌 때 heading이 늘면 +1 (회전하며 자동 학습)

bool mpuInit() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0); Wire.endTransmission();
  return true;
}
int16_t gyroZraw() {
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  int16_t v = (Wire.read() << 8) | Wire.read();
  return v;
}
void gyroCalibrate() { long s = 0; for (int i = 0; i < 300; i++) { s += gyroZraw(); delay(3); } gyroBias = s / 300.0; }
void updHeading() {
  if (!gyroOk) return;
  unsigned long now = micros();
  float dt = (now - lastGyroUs) / 1e6; lastGyroUs = now;
  if (dt > 0.2) return;                     // 오래 쉬었으면 건너뜀
  heading += (gyroZraw() - gyroBias) / 131.0 * dt;
}

// ===== 초음파 =====
int readCm(byte trig, byte echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, 25000UL);
  return d == 0 ? 400 : d / 58;
}
int fCm, lCm, rCm;
void readAll() {
  fCm = readCm(TRIG_F, ECHO_F); updHeading(); delay(8);
  lCm = HAS_LEFT ? readCm(TRIG_L, ECHO_L) : OPEN_CM - 1; updHeading(); delay(8);
  rCm = readCm(TRIG_R, ECHO_R); updHeading();
}

// ===== 메시지 =====
void say(const char* a, int x = -1, int y = -1) {
  Serial.print(a); esp.print(a);
  if (x >= 0) { Serial.print(x); esp.print(x); }
  if (y >= 0) { Serial.print('/'); Serial.print(y); esp.print('/'); esp.print(y); }
  Serial.println(); esp.println();
}

// ===== 경로 =====
const byte MAX_STEPS = 16;
const int CORNER_CM = 40;     // 회전 지점 근처에서 앞이 이만큼 가까우면 복도 끝(모서리)으로 봄
Step steps[MAX_STEPS];
int nSteps = 0, cur = 0;
bool parseRoute(char* s) {
  nSteps = 0;
  char* tok = strtok(s, ",");
  while (tok && nSteps < MAX_STEPS) {
    while (*tok == ' ') tok++;
    char t = toupper(tok[0]);
    if (t != 'S' && t != 'L' && t != 'R' && t != 'F' && t != 'W' && t != 'G' && t != '<' && t != '>' && t != 'U') return false;
    steps[nSteps].type = t; steps[nSteps].value = atoi(tok + 1); nSteps++;
    tok = strtok(NULL, ",");
  }
  return nSteps > 0;
}

// ===== 상태 =====
State st = IDLE;
char avoidMode = 'R';                 // 'R' 규칙, 'W' 커넥톰, 'H' 병합, 'L' 학습
unsigned long stStart = 0, openSince = 0, ignoreUntil = 0, finalMs = 0, legReal0 = 0;
float holdHeading = 0;              // G 단계: 지켜야 할 방향(°)
bool stopRequested = false;
// 실험 기록
unsigned long tripStart = 0, blockedMs = 0;
int episodes = 0, touches = 0, escapes = 0, minFront = 400;
bool touching = false;

void setSt(State s) { st = s; stStart = millis(); }

void readLines();

// ---- 기본 동작: dir = F B L R H, ms 동안 (방향 계속 기록, STOP 확인) ----
void motor(char dir) {
  switch (dir) {
    case 'F': sm.moveTo(2); break;
    case 'B': sm.moveTo(8); break;        // 8 = 후진 (TEST MOTOR로 확인)
    case 'L': sm.rotate(CCW); break;
    case 'R': sm.rotate(CW); break;
    default:  sm.moveTo(5);
  }
}
// 장애물 대응 중 이동 기록: 원래 진행 방향(trackH0) 기준 앞(advCm)·오른쪽(latCm) 이동 거리
bool trackOn = false;
float trackH0 = 0, advCm = 0, latCm = 0, legLat = 0;
void track(char dir, unsigned long ms, float hMid, int frontBefore) {
  if (!trackOn || (dir != 'F' && dir != 'B')) return;
  float s = (dir == 'F' ? 1.0f : -1.0f) * (float)ms / 1000.0f * SPEED_CM_S;   // ms는 unsigned라 먼저 float로
  if (dir == 'F' && s > frontBefore - 6) s = frontBefore > 6 ? frontBefore - 6 : 0;   // 앞이 막혀 있으면 실제로는 못 감
  float a = (hMid - trackH0) * cwSign * PI / 180.0;   // + = 오른쪽(시계 방향)으로 틀어짐
  advCm += s * cos(a); latCm += s * sin(a);
}
void runFor(char dir, unsigned long ms) {
  float h0 = heading;
  int fb = (trackOn && dir == 'F') ? readCm(TRIG_F, ECHO_F) : 400;
  motor(dir);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updHeading();
    if (Serial.available()) readLines();
    if (stopRequested) break;
    delay(4);
  }
  sm.moveTo(5);
  track(dir, millis() - t0, (h0 + heading) / 2, fb);
  float d = heading - h0;                  // 회전 방향 부호 학습
  if (gyroOk && fabs(d) > 15) { if (dir == 'R') cwSign = d > 0 ? 1 : -1; if (dir == 'L') cwSign = d > 0 ? -1 : 1; }
}

bool turn90(bool right) {
  if (!gyroOk) { runFor(right ? 'R' : 'L', TURN_FALLBACK_MS); return true; }
  float h0 = heading;
  motor(right ? 'R' : 'L');
  unsigned long start = millis();
  while (fabs(heading - h0) < TURN_DEG - TURN_EARLY) {
    updHeading();
    if (millis() - start > 4000) { sm.moveTo(5); return false; }
    if (Serial.available()) readLines();
    if (stopRequested) { sm.moveTo(5); return false; }
  }
  sm.moveTo(5);
  float d = heading - h0; cwSign = ((d > 0) == right) ? 1 : -1;
  delay(200);
  return true;
}

// 장애물을 피하느라 틀어진 방향을 원래대로
void restoreHeading(float target) {
  if (!gyroOk) return;
  sm.setSpeed(SLOW_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < 3000 && !stopRequested) {
    updHeading();
    float d = target - heading;
    if (fabs(d) < 4) break;
    bool cw = (d > 0) == (cwSign > 0);
    sm.rotate(cw ? CW : CCW);
    delay(5);
  }
  sm.moveTo(5);
  sm.setSpeed(SPEED);
}

// 정해진 방향(누적각 target)으로 돌기: 크게 틀어졌으면 90°씩 돌고, 남은 각도는 천천히 맞춤
void turnTo(float target) {
  if (!gyroOk) return;
  for (byte i = 0; i < 4 && fabs(target - heading) > 60 && !stopRequested; i++)
    if (!turn90((target - heading > 0) == (cwSign > 0))) break;
  restoreHeading(target);
}

// 도착 후 출발 전 방향으로 돌아서기: heading은 출발 때 0에서 시작한 누적 회전각
void faceStart() {
  if (!gyroOk || !FACE_START) return;
  float d = fmod(-heading, 360.0); if (d > 180) d -= 360; if (d < -180) d += 360;   // 가장 가까운 쪽으로
  float target = heading + d;
  Serial.print(FS("face start: turn ")); Serial.println(d);
  turnTo(target);
  Serial.print(FS("face start: off ")); Serial.println(target - heading);
}

// 앞이 트여 있는 동안 cm만큼 전진 (막히면 그 자리에서 멈춤). 이동 기록 포함
void forwardUntil(int cm, int stopCm) {
  unsigned long need = (unsigned long)(cm / SPEED_CM_S * 1000.0), done = 0;
  while (done < need && !stopRequested) {
    int f = readCm(TRIG_F, ECHO_F); updHeading();
    if (f < stopCm) break;
    unsigned long chunk = need - done < 200 ? need - done : 200;
    runFor('F', chunk); done += chunk;
  }
}

// 옆으로 밀린 만큼 되돌아가기 (lat > 0 = 오른쪽으로 밀림 → 왼쪽으로 돌아 이동 후 원래 방향)
void sideStep(float lat) {
  float hBack = heading;
  Serial.print(FS("side step ")); Serial.println(lat);
  if (!turn90(lat < 0)) return;
  forwardUntil((int)fabs(lat), 15);
  turnTo(hBack);
}

// 옆으로 돌아선 채 앞으로 가면서, 원래 진행 방향(오른쪽으로 돌았으면 왼쪽 초음파, 왼쪽으로 돌았으면 오른쪽)이 트이는 곳 찾기
//  depth = 탈출 직후 원래 방향으로 본 거리(ㄷ자 안쪽 벽). 그보다 30cm 넘게 멀리 보여야 "트임"
void searchOpen(bool turnedRight, int depth) {
  byte trigP = turnedRight ? TRIG_L : TRIG_R, echoP = turnedRight ? ECHO_L : ECHO_R;
  int openCm = depth + 30 > TRIG_CM + 15 ? depth + 30 : TRIG_CM + 15;
  unsigned long need = (unsigned long)(SEARCH_MAX_CM / SPEED_CM_S * 1000.0), done = 0, chunk = 150;
  bool found = false;
  while (done < need && !stopRequested) {
    int f = readCm(TRIG_F, ECHO_F); delay(6);
    int side = readCm(trigP, echoP); updHeading();
    if (f < TRIG_CM) break;                                  // 가는 쪽도 막힘
    if (side > openCm) { found = true; break; }              // 원래 방향이 트임 (ㄷ자 벽 옆을 벗어남)
    runFor('F', chunk); done += chunk;
  }
  if (found) forwardUntil(CAR_HALF_CM, TRIG_CM);            // 몸통이 다 빠져나가도록 조금 더
  Serial.print(FS("trap: ")); Serial.println(found ? FS("open found") : FS("not found"));
}

// ㄷ자 갇힘 탈출: 양옆이 트일 때까지 쭉 후진 → 넓은 쪽으로 돌아 길 찾기 → 원래 방향
void trapEscape(float legH) {
  say("TRAP");
  escapes++;
  unsigned long t0 = millis();
  while (millis() - t0 < TRAP_BACK_MAX_MS && !stopRequested) {
    runFor('B', 250); readAll();
    if (lCm > SIDE_OPEN_CM && rCm > SIDE_OPEN_CM) {           // 옆 초음파가 ㄷ자 밖으로 나옴
      runFor('B', (unsigned long)(CAR_HALF_CM / SPEED_CM_S * 1000.0));   // 차 앞부분까지 다 빠지게 조금 더
      break;
    }
  }
  readAll();
  int depth = fCm;                                           // 지금 앞(원래 방향)으로 보이는 ㄷ자 안쪽 벽까지
  bool right = rCm > lCm;
  Serial.print(FS("trap: search ")); Serial.println(right ? FS("right") : FS("left"));
  if (turn90(right)) searchOpen(right, depth);
  turnTo(legH);
}

// ---- 장애물 대응 방식 ----
void ruleAvoid(float h0) {             // 규칙: 앞 초음파 하나만 사용 → 물러나서 항상 오른쪽으로 90° 돌아 비켜 가고 방향 복귀
  runFor('B', RULE_BACK_MS);
  turn90(true);                        // 회전은 모든 모드에서 자이로 90° (RULE_TURN_MS는 안 씀)
  runFor('F', RULE_FWD_MS);
  turnTo(h0);
}

char actBuf[48];
bool waitAct(unsigned long timeout) {  // ESP32의 "ACT ..." 응답 기다리기
  byte k = 0; unsigned long t0 = millis();
  while (millis() - t0 < timeout) {
    while (esp.available()) {
      char c = esp.read();
      if (c == '\n' || c == '\r') {
        if (k) {
          actBuf[k] = 0;
          if (strncmp(actBuf, "ACT ", 4) == 0) return true;
          if (strcmp(actBuf, "STOP") == 0) { stopRequested = true; return false; }
          k = 0;
        }
      } else if (k < sizeof(actBuf) - 1) actBuf[k++] = c;
    }
    updHeading();
  }
  return false;
}

void wormStep() {                      // 커넥톰: 코 촉각 자극 → ESP32가 계산한 동작 실행
  esp.print(FS("NOSE ")); esp.print(fCm); esp.print(' '); esp.print(lCm); esp.print(' '); esp.println(rCm);
  if (!waitAct(1500)) { Serial.println(FS("ACT timeout (ESP32?)")); runFor('H', 300); return; }
  Serial.println(actBuf);
  char* p = actBuf + 4;
  while (*p && !stopRequested) {
    char dir = *p++;
    unsigned long ms = strtoul(p, &p, 10);
    if (ms > 2000) ms = 2000;
    if (dir == 'L' || dir == 'R') turn90(dir == 'R');   // 회전은 모든 모드에서 자이로 90° (ACT의 ms는 무시)
    else runFor(dir, ms);
    if (*p == ',') p++;
  }
}

// 장애물 하나를 만났을 때 (앞 30cm 이내) — 모드별 대응 후 원래 주행으로 복귀
bool obstacleEpisode() {
  unsigned long t0 = millis();
  bool gLeg = st == FINAL && steps[cur].type == 'G';
  float h0 = gLeg ? holdHeading : heading;          // 돌아올 방향 = 이 구간의 진행 방향
  episodes++;
  say("BLOCKED");
  trackOn = true; trackH0 = h0; advCm = 0; latCm = 0;
  int lastF = fCm; unsigned long sameSince = millis(), trapSince = 0;
  bool ok = true;
  while (true) {
    readAll();
    if (fCm < minFront) minFront = fCm;
    if (fCm < TOUCH_CM && !touching) { touches++; touching = true; } else if (fCm >= TOUCH_CM + 3) touching = false;
    if (fCm >= TRIG_CM || stopRequested) break;
    if (millis() - t0 > EPISODE_TIMEOUT) { ok = false; break; }

    // 커넥톰·병합·학습: 앞·왼쪽·오른쪽이 모두 4초 넘게 막혀 있으면 ㄷ자에 갇힌 것 → 쭉 후진해서 탈출
    if (TRAP_ESCAPE && avoidMode != 'R') {
      if (lCm < TRIG_CM && rCm < TRIG_CM) { if (!trapSince) trapSince = millis(); }
      else trapSince = 0;
      if (trapSince && millis() - trapSince > TRAP_MS) { trapEscape(h0); trapSince = 0; sameSince = millis(); continue; }
    }

    if (avoidMode == 'R') {
      ruleAvoid(h0);
    } else if (avoidMode == 'W') {
      wormStep();
    } else if (avoidMode == 'L') {                 // 학습: 커넥톰+출력 연결이 고른 동작 → 결과(앞거리)를 보상으로 알림
      wormStep();
      readAll();
      esp.print(FS("DONE ")); esp.println(fCm);
    } else {                                       // 병합
      if (fCm < SAFE_CM) runFor('B', RULE_BACK_MS);          //  안전: 너무 가까우면 먼저 물러남
      if (abs(fCm - lastF) > 2) { lastF = fCm; sameSince = millis(); }
      if (millis() - sameSince > STUCK_MS) {        //  갇힘: 규칙으로 탈출
        escapes++; ruleAvoid(h0); sameSince = millis();
      } else wormStep();
    }
  }
  sm.moveTo(5);
  turnTo(h0);                                       // 원래 방향으로 (90° 넘게 틀어졌어도)
  trackOn = false;
  unsigned long dur = millis() - t0;
  blockedMs += dur;
  stStart += dur;                                   // 주행 타이머(F 거리, 시간 제한)는 멈춰 있던 만큼 미룸
  // 피하는 동안 앞으로 간 거리는 남은 거리에서 빼고(타이머를 당김), 뒤로 간 거리는 더함
  stStart -= (long)(advCm / SPEED_CM_S * 1000.0);
  if (gLeg) legLat += latCm;                        // 옆으로 밀린 거리는 이 구간이 끝날 때 바로잡음
  Serial.print(FS("detour fwd ")); Serial.print(advCm, 0); Serial.print(FS("cm side ")); Serial.print(latCm, 0);
  Serial.print(FS("cm, leg side total ")); Serial.println(legLat, 0);
  if (ok) say("CLEAR");
  return ok;
}

// G 직진 구간을 마칠 때: 옆으로 밀린 거리를 다음 직진 길이에 반영하거나(회전 뒤 직진이 있으면), 옆으로 되돌아감
void fixLateral() {
  float lat = legLat; legLat = 0;
  if (fabs(lat) < LAT_FIX_CM) return;
  if (cur + 2 < nSteps && (steps[cur + 1].type == '<' || steps[cur + 1].type == '>') &&
      (steps[cur + 2].type == 'G' || steps[cur + 2].type == 'F')) {
    // 오른쪽으로 밀린 채 오른쪽으로 돌면 그만큼 이미 앞에 있음 → 다음 직진을 줄임 (왼쪽으로 돌면 늘림)
    int v = steps[cur + 2].value + (int)(steps[cur + 1].type == '>' ? -lat : lat);
    steps[cur + 2].value = v < 0 ? 0 : v;
    Serial.print(FS("next leg ")); Serial.println(steps[cur + 2].value);
  } else sideStep(lat);
}
void endLeg() { sm.moveTo(5); if (steps[cur].type == 'G') fixLateral(); cur++; startStep(); }

// ---- 경로 진행 ----
void sendResult(const char* res) {
  char line[96];
  unsigned long t = millis() - tripStart;
  snprintf(line, sizeof(line), "RESULT %s %c t=%lu.%lu ep=%d blk=%lu.%lu minf=%d touch=%d esc=%d",
           res, avoidMode, t / 1000, (t % 1000) / 100, episodes, blockedMs / 1000, (blockedMs % 1000) / 100,
           minFront, touches, escapes);
  Serial.println(line); esp.println(line);
}
void finish(const char* res) { sm.moveTo(5); setSt(IDLE); say(res); sendResult(res); }

// 지금 단계에서 간 거리(시간 × 속도)가 목표의 몇 %인지
//  멈춰 있던 시간(장애물 대응·방향 바로잡기)은 stStart를 그만큼 미뤄서 빼고, 피하며 앞뒤로 간 거리는 obstacleEpisode가 반영
float legRatio() {
  int v = steps[cur].value; if (v <= 0) return 0;
  long ms = (long)(millis() - stStart);
  return ms / 1000.0 * SPEED_CM_S / v;
}

void startStep() {
  if (cur >= nSteps) { faceStart(); finish("ARRIVED"); return; }
  say("STEP ", cur + 1, nSteps);
  legReal0 = millis();
  char t = steps[cur].type;
  if (t == '<' || t == '>' || t == 'U') {          // 제자리 회전
    bool ok = (t == 'U') ? (turn90(true) && turn90(true)) : turn90(t == '>');
    if (!ok) { finish("LOST"); return; }
    cur++; ignoreUntil = millis() + EXIT_MS; startStep(); return;
  }
  if (t == 'F' || t == 'G') { finalMs = (unsigned long)(steps[cur].value / SPEED_CM_S * 1000.0); holdHeading = heading; setSt(FINAL); }
  else if (t == 'W') setSt(FINAL);
  else { openSince = 0; setSt(DRIVE); }
}
void beginRoute() {
  cur = 0; ignoreUntil = millis() + EXIT_MS;
  tripStart = millis(); blockedMs = 0; episodes = touches = escapes = 0; minFront = 400; touching = false;
  heading = 0; lastGyroUs = micros(); legLat = 0;
  startStep();
}
void doTurnOrPass() {
  char t = steps[cur].type;
  if (t == 'S') { openSince = 0; setSt(PASS); return; }
  if (!turn90(t == 'R')) { finish("LOST"); return; }
  cur++; ignoreUntil = millis() + EXIT_MS;
  startStep();
}

// 벽 따라가기: 대각선(1·3)으로 거리만 맞춤
void followWall() {
  if (rCm < OPEN_CM) { int e = rCm - WALL_TARGET; sm.moveTo(e > WALL_DEADBAND ? 3 : (e < -WALL_DEADBAND ? 1 : 2)); }
  else if (HAS_LEFT && lCm < OPEN_CM) { int e = lCm - WALL_TARGET; sm.moveTo(e > WALL_DEADBAND ? 1 : (e < -WALL_DEADBAND ? 3 : 2)); }
  else sm.moveTo(2);
}

// 네모방 직진(G): 벽 대신 자이로로 방향 유지. 6° 넘게 틀어지면 멈춰서 바로잡음 (그 시간은 거리에서 뺌)
void holdStraight() {
  if (gyroOk && fabs(holdHeading - heading) > 6) {
    unsigned long t0 = millis();
    sm.moveTo(5); restoreHeading(holdHeading);
    stStart += millis() - t0;                      // 바로잡는 동안 멈춰 있던 시간은 거리에서 뺌
  }
  sm.moveTo(2);
}

// ===== 명령 =====
char bufU[48], bufE[72]; byte nU = 0, nE = 0;

void testMotor() {
  for (int d = 1; d <= 9; d++) { Serial.print(FS("moveTo ")); Serial.println(d); sm.moveTo(d); delay(1000); sm.moveTo(5); delay(400); }
  Serial.println(FS("rotate CW"));  sm.rotate(CW);  delay(800); sm.moveTo(5); delay(400);
  Serial.println(FS("rotate CCW")); sm.rotate(CCW); delay(800); sm.moveTo(5);
  Serial.println(FS("1↖ 2↑ 3↗ 4← 5정지 6→ 7↙ 8↓ 9↘ 인지 확인"));
}

void handle(char* line) {
  for (char* p = line; *p; p++) *p = toupper(*p);
  if (strncmp(line, "ROUTE ", 6) == 0) {
    stopRequested = false;
    if (parseRoute(line + 6)) { say("OK ROUTE"); beginRoute(); } else say("LOST");
  } else if (strncmp(line, "MODE ", 5) == 0) {
    char c = line[5]; if (c == 'R' || c == 'W' || c == 'H' || c == 'L') avoidMode = c;
    Serial.print(FS("mode ")); Serial.println(avoidMode);
  } else if (strncmp(line, "PARAM ", 6) == 0) {
    // PARAM 물러남ms 돌기ms 앞으로ms 시작거리cm 안전거리cm 갇힘ms  (웹 설정 → ESP32 → 우노)
    long v[7]; char* p = line + 6; byte n = 0;
    while (n < 7 && *p) { v[n++] = strtol(p, &p, 10); while (*p == ' ') p++; }
    if (n == 7) FACE_START = v[6] != 0;               // 7번째 값: 도착 후 출발 방향 보기 (1 켬 / 0 끔)
    if (n >= 6) {
      RULE_BACK_MS = constrain(v[0], 0, 2000); RULE_TURN_MS = constrain(v[1], 0, 2000); RULE_FWD_MS = constrain(v[2], 0, 2000);
      TRIG_CM = constrain(v[3], 10, 100); SAFE_CM = constrain(v[4], 3, TRIG_CM); STUCK_MS = constrain(v[5], 1000, 20000);
    }
    Serial.print(FS("param B")); Serial.print(RULE_BACK_MS); Serial.print(FS(" T")); Serial.print(RULE_TURN_MS);
    Serial.print(FS(" F")); Serial.print(RULE_FWD_MS); Serial.print(FS(" trig")); Serial.print(TRIG_CM);
    Serial.print(FS(" safe")); Serial.print(SAFE_CM); Serial.print(FS(" stuck")); Serial.print(STUCK_MS);
    Serial.print(FS(" face")); Serial.println(FACE_START);
  } else if (strncmp(line, "FACE ", 5) == 0) {
    FACE_START = strcmp(line + 5, "ON") == 0;
    Serial.print(FS("face start ")); Serial.println(FACE_START ? FS("ON") : FS("OFF"));
  } else if (strcmp(line, "STOP") == 0) {
    stopRequested = true;
    if (st != IDLE) finish("STOPPED"); else sm.moveTo(5);
  } else if (strncmp(line, "ACT ", 4) == 0) {
    // 기다리지 않을 때 온 ACT는 무시
  } else if (strcmp(line, "TEST MOTOR") == 0) testMotor();
  else if (strcmp(line, "TEST SONAR") == 0) {
    while (!Serial.available()) {
      readAll();
      Serial.print(FS("front ")); Serial.print(fCm); Serial.print(FS("  left ")); Serial.print(lCm);
      Serial.print(FS("  right ")); Serial.print(rCm); Serial.print(FS("  heading ")); Serial.println(heading);
      delay(300);
    }
    while (Serial.available()) Serial.read();
  } else if (strcmp(line, "TEST GYRO") == 0) {
    if (!gyroOk) { Serial.println(FS("MPU6050 not found (IIC?)")); return; }
    stopRequested = false;
    turn90(true);  Serial.print(FS("right done, heading ")); Serial.println(heading);
    delay(800);
    turn90(false); Serial.print(FS("left done, heading "));  Serial.println(heading);
    Serial.print(FS("cwSign ")); Serial.println(cwSign);
    Serial.println(FS("각도기로 확인: 더 돌면 TURN_EARLY 올리기"));
  } else if (strcmp(line, "TEST SPEED") == 0) {
    Serial.println(FS("3초 전진 → 간 거리(cm)/3 = SPEED_CM_S"));
    sm.moveTo(2); delay(3000); sm.moveTo(5);
  } else if (strcmp(line, "TEST WALL") == 0) {
    stopRequested = false; setSt(WALLTEST); Serial.println(FS("wall follow (STOP)"));
  }
}

void readLines() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (nU) { bufU[nU] = 0; handle(bufU); nU = 0; } }
    else if (nU < sizeof(bufU) - 1) bufU[nU++] = c;
  }
  while (esp.available()) {
    char c = esp.read();
    if (c == '\n' || c == '\r') { if (nE) { bufE[nE] = 0; handle(bufE); nE = 0; } }
    else if (nE < sizeof(bufE) - 1) bufE[nE++] = c;
  }
}

void setup() {
  Serial.begin(9600);
  esp.begin(9600);
  pinMode(TRIG_F, OUTPUT); pinMode(ECHO_F, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  if (!sm.begin()) { Serial.println(FS("모터 쉴드 연결을 다시 확인해주세요.")); while (1); }
  sm.setSpeed(SPEED);
  sm.moveTo(5);
  Wire.begin();
  gyroOk = mpuInit();
  if (gyroOk) { Serial.println(FS("MPU6050 OK - 가만히 두세요 (영점 보정)")); delay(300); gyroCalibrate(); lastGyroUs = micros(); }
  else Serial.println(FS("MPU6050 없음 - 시간으로 회전"));
  Serial.println(FS("READY: TEST MOTOR/SONAR/GYRO/SPEED/WALL, MODE R|W|H|L, ROUTE R1200,<,F300 | G150,>,G80, STOP"));
}

void loop() {
  readLines();
  updHeading();
  if (st == IDLE) return;

  readAll();
  if (fCm < minFront) minFront = fCm;
  unsigned long now = millis();

  // W 도착 판정을 장애물보다 먼저 (복도 끝 벽이 목적지)
  if (st == FINAL && steps[cur].type == 'W' && fCm <= steps[cur].value) { sm.moveTo(5); cur++; startStep(); return; }
  // 거리 단계: 목표 근처에서 앞이 막히면 장애물이 아니라 복도 끝 → 회전(L/R) 또는 도착(F)
  if (fCm < CORNER_CM && steps[cur].value > 0) {
    char t = steps[cur].type;
    if (st == DRIVE && (t == 'L' || t == 'R') && legRatio() > 0.7) { sm.moveTo(5); delay(150); doTurnOrPass(); return; }
    if (st == FINAL && (t == 'F' || t == 'G') && legRatio() > 0.8) { endLeg(); return; }
  }

  // 장애물 → 모드별 대응
  if (st != WALLTEST && fCm < TRIG_CM) {
    if (!obstacleEpisode()) { finish("LOST"); return; }
    if (stopRequested) return;
    now = millis();
  }

  switch (st) {
    case WALLTEST: followWall(); break;
    case DRIVE: {
      followWall();
      bool open = (lCm > OPEN_CM || rCm > OPEN_CM) && now > ignoreUntil;
      if (steps[cur].value > 0) {                    // 거리 단계: 85% 전 문틈 무시, 115% 넘으면 그 자리에서 회전
        float q = legRatio();
        if (q < 0.85) open = false;
        if (q > 1.15) { sm.moveTo(5); delay(150); doTurnOrPass(); break; }
      }
      if (open) { if (!openSince) openSince = now; if (now - openSince > OPEN_CONFIRM_MS) { sm.moveTo(2); setSt(CENTER); } }
      else openSince = 0;
      {                                              // 거리 단계는 예상 시간의 1.5배까지 기다림
        unsigned long lim = DRIVE_TIMEOUT_MS;
        if (steps[cur].value > 0) { unsigned long e = (unsigned long)(steps[cur].value / SPEED_CM_S * 1500.0); if (e > lim) lim = e; }
        if ((long)(now - stStart) > (long)lim) finish("LOST");
      }
      break;
    }
    case CENTER:
      sm.moveTo(2);
      if ((long)(now - stStart) > (long)CENTER_MS) { sm.moveTo(5); delay(150); doTurnOrPass(); }
      break;
    case PASS:
      followWall();
      if (lCm < OPEN_CM && rCm < OPEN_CM) { if (!openSince) openSince = now; if (now - openSince > 300) { cur++; ignoreUntil = now + 300; startStep(); } }
      else openSince = 0;
      if ((long)(now - stStart) > (long)PASS_TIMEOUT_MS) { cur++; startStep(); }
      break;
    case FINAL:
      if (steps[cur].type == 'G') holdStraight(); else followWall();
      if ((steps[cur].type == 'F' || steps[cur].type == 'G') && (long)(now - stStart) >= (long)finalMs) endLeg();
      else if (now - legReal0 > finalMs * 3 + 90000UL) finish("LOST");   // 장애물 앞에서 너무 오래 맴돌면 포기
      break;
    default: break;
  }
  delay(20);
}
