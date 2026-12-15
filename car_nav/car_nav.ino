/*
 * 길잡이 로봇 — 차 위 ESP32 "STATION_A" (내비게이션 연동판, 커넥톰은 나중에)
 *  우노에는 car_uno/car_uno.ino 를 올리세요 (거리 기준 회전 L<cm>/R<cm>, 제자리 회전 < > U 지원판)
 *
 * 하는 일
 *  1) 벽에 붙인 스테이션 13개(STATION_01~13)가 내보내는 비콘(Major 7777, Minor = 번호)을 계속 듣고
 *     번호별 신호 세기 평균을 냄 → 가장 센 스테이션 = 차가 지금 있는 곳
 *  2) 키패드로 목적지 선택 → '#' → 차가 바라보는 방향 입력(2 위 / 8 아래 / 4 왼쪽 / 6 오른쪽, 지도 기준)
 *  3) 서버(/car/route)에 "지금 신호 + 방향 + 목적지"를 보내면 서버가 지도 최단 경로를 계산해
 *     우노 명령(예: L540,F2910)으로 돌려줌 → 우노에 ROUTE 로 보내 출발
 *  4) 주행 중 단계·장애물을 웹 '자동차' 화면에 표시(LCD 없음), '*' = 멈춤. 도착하면 마지막 방향을 기억해 다음 출발 때 그대로 씀
 *  5) 3초마다 위치를 서버(/car)에 보내서 웹 지도에 차(A)가 보임, 주행 결과는 /carlog 에 기록
 *  6) 차도 비콘을 쏨 (iBeacon Major 123 / Minor 123 = 폰 비콘 앱과 같은 값)
 *     → 벽 스테이션들이 차를 "폰"처럼 재서, 지도·네모방의 '현재 위치'가 곧 차 위치가 됨
 *     (폰 비콘 앱은 꺼 두세요. 둘 다 켜져 있으면 스테이션이 둘을 구별하지 못함)
 *  장애물 대응은 규칙 방식(R)만 씀 (커넥톰·병합·학습은 car_brain 으로 나중에)
 *
 * ESP32 두 개 모드 (USE_SCANNER = true): ESP32① car_scanner 가 블루투스로 스테이션 신호를 듣고
 *  1초마다 "RSSI 1:-61.5:12 ..." 를 보냄 → 이 보드(ESP32②)는 와이파이·서버·우노·커넥톰만 담당
 *  ESP32① GPIO17 → 이 보드 GPIO19,  ESP32① GND ↔ 이 보드 GND
 *
 * 배선 (car_brain 과 같음)
 *  키패드 R1~R4 → 32 33 25 26 / C1~C4 → 27 14 4 23
 *  우노   ESP32 17(TX2) → 우노 D4 / 우노 D5 → 10kΩ → ESP32 16(RX2) → 10kΩ×2 → G / G ↔ 우노 G
 *
 * 보드: ESP32 Dev Module, Partition Scheme "Huge APP (3MB No OTA)" (BLE + Wi-Fi)
 * 라이브러리: Keypad (Mark Stanley)  — LCD는 뺐음 (화면 글자는 서버로 보내 웹 '자동차' 화면에 표시)
 */
#include <Keypad.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <esp_gap_ble_api.h>
#include <Preferences.h>
#include <new>
#include "worm_brain.h"     // 선충 커넥톰 (같은 폴더)
#include "learn_brain.h"    // 학습 모드 (같은 폴더, learn_init.h = 시뮬레이션 학습값)
#include "fix_brain.h"      // 오류 수정 모드 (같은 폴더, fix_init.h = 규칙 모방 학습값)
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ===== 바꿀 부분 =====
const char* CAR_ID     = "STATION_A";
const char* WIFI_SSID  = "";          // 예) 아이폰 핫스팟 이름 (2.4GHz)
const char* WIFI_PASS  = "";
const char* SERVER     = "https://dgu-nav-yivv.onrender.com";
const char* DEVICE_KEY = "";          // Render의 DEVICE_KEY
// 전원이 약해서 "Brownout detector was triggered"로 계속 재부팅되면 true (전압 감시를 끔)
//  → 먼저 USB 포트·케이블·전원을 바꿔 보고, 그래도 안 될 때만 쓰세요
// 차 비콘 송신(123/123): false = 움직이는 스테이션 모드 (비콘 안 쏨, 폰은 사람이 따로 들고 다님)
const bool CAR_BEACON = false;
// 스테이션 신호 듣기 = 움직이는 스테이션 역할 (벽 스테이션 신호로 차 위치를 잡음) — 꼭 true
const bool CAR_SCAN = true;
// ESP32 두 개로 나눔: true = 신호 듣기는 ESP32①(car_scanner)이 하고, 이 보드는 GPIO19로 받기만 함
//  → 이 보드는 블루투스를 아예 안 켬 (와이파이·HTTPS가 안정되고 메모리도 넉넉해짐)
//  false = 예전처럼 이 보드 하나가 블루투스 + 와이파이를 다 함
const bool USE_SCANNER = true;
const int  SCANNER_RX = 19;              // ESP32① GPIO17(TX) → 이 보드 GPIO19
const bool BROWNOUT_OFF = false;
// 켜질 때 모드: true = 네모방(목적지 = 스테이션 S1~S13), false = 신공학관 6층(목적지 = 연구실). 대기 중 '*'로 바꿈
const bool START_IN_ROOM = true;
// =====================

// 차가 쏘는 비콘 — 스테이션이 찾는 폰 비콘 값과 같게 (esp32_station.ino의 TARGET_MAJOR/MINOR)
const uint16_t CAR_MAJOR = 123, CAR_MINOR = 123;
const int8_t   CAR_TX_1M = -59;                    // 1m에서의 RSSI (서버 거리 계산과 같은 값)
const uint8_t  CAR_UUID[16] = {0xD6,0x0E,0x5A,0x10,0x4E,0x55,0x4B,0x2A,0x9C,0x3D,0xCA,0x70,0x00,0x00,0x00,0x0A};

// 벽 스테이션 비콘 (esp32_station.ino 와 같은 값)
const uint16_t PEER_MAJOR = 7777;
const uint8_t  PEER_UUID[16] = {0xD6,0x0E,0x5A,0x10,0x4E,0x55,0x4B,0x2A,0x9C,0x3D,0x77,0x77,0x00,0x00,0x00,0x01};
const int MAX_ST = 20;
const unsigned long RSSI_KEEP_MS = 8000;   // 이보다 오래 안 들린 스테이션은 버림
const unsigned long REPORT_MS = 5000;   // 위치 보고 간격 (짧을수록 메모리·전기를 더 씀)

// ===== 목적지 (6층, 키패드) — node = 지도의 출입구 지점 (gen_map.js의 D_xxx) =====
struct Dest { char key; const char* name; const char* label; const char* node; };
const Dest DESTS[] = {
  {'1', "6103 Network",  "네트워크 컴퓨팅시스템 구조 연구실",   "D_103"},
  {'2', "6105 Software", "소프트웨어 구조 연구실",             "D_105"},
  {'3', "6107 Robot AI", "로봇 인공지능 연구실",               "D_107"},
  {'4', "6109 SW Edu",   "융합소프트웨어교육원 프로젝트 연구실", "D_109"},
  {'5', "6112 Wireless", "차세대무선최적화연구실",             "D_112"},
  {'6', "6113 BigData",  "빅데이터랩",                        "D_113"},
  {'7', "6119 Lab 4",    "컴퓨터·AI학부 실습실4",             "D_119"},
  {'8', "6122 Lab 3",    "정보통신공학 실습실3",               "D_122"},
  {'9', "6127 Robotics", "로보틱스 및 인공지능 주행 연구실",     "D_127"},
  {'0', "6141 Lecture",  "강의실 6141",                       "D_141"},
  {'A', "Restroom (M)",  "남자 화장실",                       "D_남자화장실"},
  {'B', "Restroom (W)",  "여자 화장실",                       "D_여자화장실"},
  {'C', "Elevator",      "중앙 엘리베이터",                    "D_중앙엘리베이터"},
  {'D', "Stairs",        "중앙 계단",                         "D_중앙계단"},
};
const int N_DEST = sizeof(DESTS) / sizeof(DESTS[0]);

// ===== 장치 =====
const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {{'1','2','3','A'}, {'4','5','6','B'}, {'7','8','9','C'}, {'*','0','#','D'}};
byte rowPins[ROWS] = {32, 33, 25, 26};
byte colPins[COLS] = {27, 14, 4, 23};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// ===== 비콘 신호 =====
volatile long scanSum[MAX_ST + 1];
volatile int  scanCnt[MAX_ST + 1];
float rssiAvg[MAX_ST + 1];
unsigned long rssiAt[MAX_ST + 1];
BLEScan* scan = nullptr;
volatile bool scanDone = true;

class PeerCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveManufacturerData()) return;
    auto md = dev.getManufacturerData();
    if (md.length() < 25) return;
    if ((uint8_t)md[0] != 0x4C || (uint8_t)md[1] != 0x00 || (uint8_t)md[2] != 0x02 || (uint8_t)md[3] != 0x15) return;
    for (int i = 0; i < 16; i++) if ((uint8_t)md[4 + i] != PEER_UUID[i]) return;
    uint16_t major = ((uint8_t)md[20] << 8) | (uint8_t)md[21];
    uint16_t minor = ((uint8_t)md[22] << 8) | (uint8_t)md[23];
    if (major != PEER_MAJOR || minor < 1 || minor > MAX_ST) return;
    scanSum[minor] += dev.getRSSI(); scanCnt[minor]++;
  }
};
void onScanEnd(BLEScanResults) { scanDone = true; }

// ===== 차 비콘 송신 (iBeacon) =====
esp_ble_adv_params_t advParams = {};
void gapHandler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* param) {
  if (event == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT) esp_ble_gap_start_advertising(&advParams);
}
void startCarBeacon() {
  uint8_t raw[30] = {0x02, 0x01, 0x06, 0x1A, 0xFF, 0x4C, 0x00, 0x02, 0x15};
  memcpy(raw + 9, CAR_UUID, 16);
  raw[25] = CAR_MAJOR >> 8; raw[26] = CAR_MAJOR & 0xFF;
  raw[27] = CAR_MINOR >> 8; raw[28] = CAR_MINOR & 0xFF;
  raw[29] = (uint8_t)CAR_TX_1M;
  advParams.adv_int_min = 0xA0;              // 100ms
  advParams.adv_int_max = 0xC0;              // 120ms
  advParams.adv_type = ADV_TYPE_NONCONN_IND;
  advParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  advParams.channel_map = ADV_CHNL_ALL;
  advParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
  BLEDevice::setCustomGapHandler(gapHandler);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_N0);   // 0dBm: 1m RSSI가 폰(-59)과 비슷하도록
  esp_ble_gap_config_adv_data_raw(raw, sizeof(raw));            // 설정이 끝나면 gapHandler에서 송신 시작
}

// 2초 스캔이 끝날 때마다 번호별 평균 → 부드럽게(지난 값 60% + 새 값 40%)
void collectScan() {
  unsigned long now = millis();
  for (int i = 1; i <= MAX_ST; i++) {
    if (scanCnt[i]) {
      float v = (float)scanSum[i] / scanCnt[i];
      rssiAvg[i] = (now - rssiAt[i] < RSSI_KEEP_MS) ? rssiAvg[i] * 0.6f + v * 0.4f : v;
      rssiAt[i] = now;
    }
    scanSum[i] = 0; scanCnt[i] = 0;
  }
}
int nearestStation() {
  int best = 0; unsigned long now = millis();
  for (int i = 1; i <= MAX_ST; i++)
    if (rssiAt[i] && now - rssiAt[i] < RSSI_KEEP_MS && (!best || rssiAvg[i] > rssiAvg[best])) best = i;
  return best;
}
String rssiJson() {   // {"1":-61,"5":-74}
  String s = "{"; int n = 0; unsigned long now = millis();
  for (int i = 1; i <= MAX_ST; i++)
    if (rssiAt[i] && now - rssiAt[i] < RSSI_KEEP_MS) s += String(n++ ? "," : "") + "\"" + i + "\":" + (int)lround(rssiAvg[i]);
  return s + "}";
}

// ===== 네모방 목적지: 키 1~4 → 스테이션 S1~S4 (핫스팟에 스테이션 4개 + 자동차 1개) =====
const int ROOM_MAX = 4;
int roomStationOf(char k) {
  if (k >= '1' && k <= '0' + ROOM_MAX) return k - '0';
  return 0;
}

// ===== 상태 =====
enum State { ST_IDLE, ST_SELECTED, ST_FACING, ST_DRIVING };
State state = ST_IDLE;
bool roomMode = START_IN_ROOM;
int selRoom = 0;                 // 네모방 목적지 스테이션 번호 (0 = 안 고름)
int selected = -1, trialNo = 0;
char heading = 0;            // 지도 기준 'N' 'E' 'S' 'W' (도착하면 서버가 알려준 마지막 방향으로 갱신)
String curRoute = "", tripDest = "-";
char avoidMode = 'R';           // 장애물 대응: R 규칙 / W 커넥톰 / H 병합 / L 학습 / C 오류 수정 (USB 명령 BRAIN 또는 웹 설정)
char unoMode() { return avoidMode == 'C' ? 'L' : avoidMode; }   // 오류 수정은 우노에서 학습 모드와 똑같이 동작 (NOSE → ACT → DONE) → 우노 코드는 그대로
// 웹 "장애물 대응 설정"에서 바꾸는 값 (서버가 /car 응답에 실어 보냄 → 주행 중이 아닐 때 적용)
int brainVer = 0;                                       // 지금 적용된 설정 번호 (0 = 아직 못 받음, 기본값 사용)
int ruleBackMs = 300, ruleTurnMs = 600, ruleFwdMs = 400; // 규칙: 물러남 / 비켜 돌기 / 앞으로
int trigCm = 30, safeCm = 12, stuckMs = 4000;            // 공통 시작 거리 / 병합 안전 거리 / 병합 갇힘 시간
bool faceStart = true;                                   // 도착하면 출발 전 방향을 다시 바라봄 (우노가 자이로로 돌아섬)
unsigned long msgUntil = 0, lastReport = 0;
String fromUno = "", fromUsb = "";

// 화면 글자 (예전 LCD 두 줄) → 서버로 보내 웹 '자동차' 화면에 표시. 바뀌면 곧 보고
String scr[2] = {"", ""};
unsigned long reportAt = 0;
void lcdLine(int row, String t) {
  if (scr[row] == t) return;
  scr[row] = t; Serial.println("[화면] " + scr[0] + " / " + scr[1]);
  if (!reportAt) reportAt = millis() + 400;
}
String jsonEsc(String t) { t.replace("\\", "\\\\"); t.replace("\"", "\\\""); return t; }
const char* stateName() { return state == ST_DRIVING ? "DRIVING" : state == ST_IDLE ? "IDLE" : "SELECT"; }
void showIdle() {
  int s = nearestStation();
  scr[0] = "목적지 선택 대기";                                  // 대기 화면은 바로 보고하지 않음 (5초 보고 때 같이)
  scr[1] = s ? String("가장 가까운 스테이션 S") + s : String("스테이션 신호 없음");
}
void sendToUno(const String& line) { Serial2.println(line); Serial.println("[→우노] " + line); }
int findDest(char k) { for (int i = 0; i < N_DEST; i++) if (DESTS[i].key == k) return i; return -1; }
bool hasDest() { return roomMode ? selRoom > 0 : selected >= 0; }
String destName()  { return roomMode ? String("S") + selRoom : String(selected >= 0 ? DESTS[selected].name : "-"); }
String destLabel() { return roomMode ? String("스테이션 S") + selRoom : String(selected >= 0 ? DESTS[selected].label : "-"); }
void clearDest() { selected = -1; selRoom = 0; }
void showMode() {
  Serial.println(roomMode ? "[모드] 네모방: 1~4 = S1~S4" : "[모드] 신공학관 6층: 키패드 = 연구실 목적지");
  lcdLine(0, roomMode ? "실험 공간 모드 (1~4 = S1~S4)" : "신공학관 모드"); lcdLine(1, "* = 모드 전환");
  msgUntil = millis() + 1500;
}

// ===== 서버 =====
bool wifiOk() { return strlen(WIFI_SSID) && WiFi.status() == WL_CONNECTED; }
int httpPost(const String& path, const String& body, String* resp, int timeoutMs) {
  if (!wifiOk()) return -100;
  // 블루투스 스캔과 HTTPS(암호화)를 동시에 하면 메모리가 모자라 abort()로 재부팅됨 → 보내는 동안 스캔을 멈춤
  if (scan && !scanDone) { scan->stop(); delay(30); scan->clearResults(); scanDone = true; }
  Serial.printf("  (남은 메모리 %u B, 가장 큰 덩어리 %u B)\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
  HTTPClient http; WiFiClientSecure sec; WiFiClient plain;
  String url = String(SERVER) + path;
  if (url.startsWith("https")) { sec.setInsecure(); http.begin(sec, url); } else http.begin(plain, url);
  http.setTimeout(timeoutMs);
  http.addHeader("Content-Type", "application/json");
  if (strlen(DEVICE_KEY)) http.addHeader("X-Device-Key", DEVICE_KEY);
  int code = http.POST(body);
  if (resp) *resp = code > 0 ? http.getString() : String("");
  http.end();
  return code;
}
// 아주 단순한 JSON 문자열 값 꺼내기: "key":"value"
String jsonStr(const String& body, const char* key) {
  String k = String("\"") + key + "\":\"";
  int i = body.indexOf(k); if (i < 0) return "";
  i += k.length(); int j = body.indexOf('"', i);
  return j > i ? body.substring(i, j) : "";
}
float jsonNum(const String& body, const char* key) {
  String k = String("\"") + key + "\":";
  int i = body.indexOf(k); if (i < 0) return -1;
  return body.substring(i + k.length()).toFloat();
}
void startTrip(char dir);
void handleKey(char k);
void applyBrain(const String& resp);
String paramLine() {
  return String("PARAM ") + ruleBackMs + " " + ruleTurnMs + " " + ruleFwdMs + " " + trigCm + " " + safeCm + " " + stuckMs + " " + (faceStart ? 1 : 0);
}
// 커넥톰 판단 기록 → 다음 위치 보고 때 서버로 (웹 "커넥톰 판단" 화면에서 재생)
struct BrainTrace { char m; int16_t f, l, r; uint16_t n; int L, R; int16_t th; char a[24]; uint16_t ids[80]; uint8_t nIds; };
const int TRACE_MAX = 6;
BrainTrace traces[TRACE_MAX];
int nTrace = 0;
unsigned long lastNoseAt = 0;
String tracesJson() {
  String s = "[";
  for (int i = 0; i < nTrace; i++) {
    const BrainTrace& t = traces[i];
    if (i) s += ",";
    s += String("{\"m\":\"") + t.m + "\",\"f\":" + t.f + ",\"l\":" + t.l + ",\"r\":" + t.r + ",\"n\":" + t.n +
         ",\"L\":" + t.L + ",\"R\":" + t.R + ",\"th\":" + t.th + ",\"a\":\"" + t.a + "\",\"ids\":[";
    for (int k = 0; k < t.nIds; k++) { if (k) s += ","; s += String((int)t.ids[k]); }
    s += "]}";
  }
  return s + "]";
}
void dropTraces(int k) { memmove(traces, traces + k, sizeof(BrainTrace) * (nTrace - k)); nTrace -= k; }

void reportPos() {
  String dest = roomMode ? (selRoom ? String("\"STATION_") + (selRoom < 10 ? "0" : "") + selRoom + "\"" : String("null"))
                         : (selected >= 0 ? String("\"6F_") + DESTS[selected].node + "\"" : String("null"));
  String body = String("{\"id\":\"") + CAR_ID + "\",\"beacon\":" + (CAR_BEACON ? "true" : "false") + ",\"rssi\":" + rssiJson() + ",\"heading\":" +
                (heading ? String("\"") + heading + "\"" : String("null")) + ",\"state\":\"" + stateName() + "\",\"dest\":" + dest +
                ",\"mode\":\"" + (roomMode ? "room" : "map") + "\",\"avoid\":\"" + avoidMode + "\",\"brainVer\":" + brainVer +
                ",\"keyState\":\"" + (state == ST_FACING ? "FACING" : stateName()) + "\",\"screen\":[\"" + jsonEsc(scr[0]) + "\",\"" + jsonEsc(scr[1]) + "\"]";
  int sentTraces = nTrace;
  if (sentTraces) body += ",\"brainTrace\":" + tracesJson();
  body += "}";
  String resp;
  int code = httpPost("/car", body, &resp, 4000);
  if (code == 200 && sentTraces) dropTraces(sentTraces);       // 보낸 만큼만 지움 (보내는 동안 새로 생긴 건 남김)
  Serial.printf("[위치 보고] S%d, HTTP %d%s\n", nearestStation(), code,
                code == -100 ? "  (와이파이 안 붙음: 핫스팟 켜져 있는지 확인)" : code < 0 ? "  (서버 연결 실패)" : "");
  if (code != 200) return;
  if (resp.indexOf("\"brain\":{") >= 0 && state != ST_DRIVING) applyBrain(resp);   // 웹에서 바꾼 장애물 대응 설정
  // 네모방 화면 버튼으로 온 명령
  String cmd = jsonStr(resp, "cmd");
  if (cmd == "STOP") { Serial.println("[화면 명령] 멈춤"); if (state == ST_DRIVING) handleKey('*'); }
  else if (cmd == "GO" && state != ST_DRIVING) {
    int n = jsonStr(resp, "go").toInt(); String h = jsonStr(resp, "goHeading");
    if (n > 0 && h.length()) {
      Serial.printf("[화면 명령] S%d로 출발 (차 방향 %c)\n", n, h[0]);
      roomMode = true; selected = -1; selRoom = n; startTrip(h[0]);
    }
  }
}

// ===== 출발 =====
void startTrip(char dir) {
  int s = nearestStation();   // 0이면 CAR_BEACON일 때만 서버가 스테이션들이 잰 차 비콘 위치로 대신함
  lcdLine(0, "경로 찾는 중"); lcdLine(1, (s ? String("S") + s + " 근처" : String("위치 확인 중")) + ", 차 방향 " + dir);
  String to = roomMode ? String(selRoom) : String(DESTS[selected].node);
  String body = String("{\"id\":\"") + CAR_ID + "\",\"beacon\":" + (CAR_BEACON ? "true" : "false") + ",\"rssi\":" + rssiJson() + ",\"heading\":\"" + dir +
                "\",\"to\":\"" + to + "\",\"mode\":\"" + (roomMode ? "room" : "map") + "\"}";
  String resp;
  int code = httpPost("/car/route", body, &resp, 12000);   // Render가 잠에서 깨면 오래 걸릴 수 있음
  Serial.printf("[경로 요청] HTTP %d %s\n", code, resp.c_str());
  String route = jsonStr(resp, "route");
  if (code == 200 && !route.length()) {                      // 이미 목적지 앞
    Serial.println("이미 목적지 앞이에요"); lcdLine(0, "이미 목적지 앞"); lcdLine(1, destName());
    heading = dir; state = ST_IDLE; clearDest(); msgUntil = millis() + 3000; return;
  }
  String warn = jsonStr(resp, "warn");
  if (warn.length()) Serial.println("[주의] " + warn);
  if (code != 200 || !route.length()) {
    String err = jsonStr(resp, "error");
    lcdLine(0, "경로 찾기 실패 (" + String(code) + ")"); lcdLine(1, code == 409 ? "스테이션 신호 없음" : "# = 다시 시도");
    state = ST_SELECTED; return;
  }
  heading = dir; curRoute = route; state = ST_DRIVING; trialNo++;
  tripDest = roomMode ? String("S") + selRoom : String(DESTS[selected].key);
  String endH = jsonStr(resp, "endHeading");
  if (endH.length() && !faceStart) heading = endH[0];      // 도착하면 이 방향을 보고 있음 (출발 방향 보기가 켜져 있으면 처음 방향 그대로)
  sendToUno(String("MODE ") + unoMode());                    // 장애물 대응 방식 (BRAIN 명령 또는 웹 설정)
  delay(50);
  sendToUno(paramLine());                                    // 장애물 대응 세부 값 (우노가 껐다 켜졌어도 다시 맞춤)
  delay(50);
  sendToUno("ROUTE " + route);
  lcdLine(0, destName() + "(으)로 출발");
  lcdLine(1, String((int)lround(jsonNum(resp, "meters"))) + "m · * = 멈춤");
  Serial.printf("시행 %d 출발: %s 근처 → %s, 경로 %s (%.1fm)\n", trialNo, jsonStr(resp, "near").c_str(), destLabel().c_str(), route.c_str(), jsonNum(resp, "meters"));
}

// ===== 키패드 =====
//  대기: 목적지 키 → '#' → 방향(2 위 / 8 아래 / 4 왼쪽 / 6 오른쪽) 또는 '#' = 지난번 방향 그대로
void handleKey(char k) {
  if (k == '*') {
    if (state == ST_DRIVING) { sendToUno("STOP"); state = ST_IDLE; heading = 0; lcdLine(0, "멈춤"); lcdLine(1, "다음 출발 때 차 방향 다시 입력"); msgUntil = millis() + 1500; return; }
    if (state == ST_IDLE) { roomMode = !roomMode; clearDest(); showMode(); return; }   // 대기 중 '*' = 모드 바꾸기
    state = ST_IDLE; clearDest(); showIdle(); return;
  }
  if (state == ST_DRIVING) return;
  if (state == ST_FACING) {
    char d = k == '2' ? 'N' : k == '8' ? 'S' : k == '4' ? 'W' : k == '6' ? 'E' : (k == '#' && heading) ? heading : 0;
    if (d) startTrip(d);
    return;
  }
  if (k == '#') {
    if (!hasDest()) { lcdLine(1, "목적지 먼저 선택"); return; }
    state = ST_FACING;
    Serial.println("차가 보는 쪽: 2 위 / 8 아래 / 4 왼쪽 / 6 오른쪽" + String(heading ? String(" / # = 지난 방향 ") + heading : String("")));
    lcdLine(0, "차 방향 입력 대기");
    lcdLine(1, String("2 위 · 8 아래 · 4 왼쪽 · 6 오른쪽") + (heading ? String(" · # = 지난 방향 ") + heading : String("")));
    return;
  }
  if (roomMode) {
    int n = roomStationOf(k);
    if (!n) return;
    selRoom = n; selected = -1; state = ST_SELECTED;
    lcdLine(0, String("S") + n + " 선택"); lcdLine(1, "# = 다음 · * = 취소");
    Serial.printf("선택: [%c] 스테이션 S%d  → '#' 누르고 차 방향(2 위 / 8 아래 / 4 왼쪽 / 6 오른쪽, #=지난 방향)\n", k, n);
    return;
  }
  int i = findDest(k);
  if (i < 0) return;
  selected = i; state = ST_SELECTED;
  lcdLine(0, String(DESTS[i].label) + " 선택");
  lcdLine(1, "# = 다음 · * = 취소");
  Serial.printf("선택: [%c] %s  → '#' 누르고 차 방향(2/8/4/6)\n", k, DESTS[i].label);
}

// ===== 우노 메시지 =====
// 결과 예: "RESULT ARRIVED R t=63.2 ep=3 blk=12.4 minf=7 touch=1 esc=0" → /carlog 에 CSV 한 줄
// ===== 장애물 대응 방식 (커넥톰) =====
//  R 규칙(우노가 직접) / W 커넥톰 / H 병합(커넥톰 + 안전 규칙) / L 학습(커넥톰 + 버섯체 출력 연결)
//  커넥톰 메모리(약 9KB)는 W·H·L 모드를 처음 쓸 때만 잡음 → 평소 길찾기(와이파이·블루투스)에 영향 없음
const float REAL_LR = 0.02f;    // 현실 미세조정 학습률: 시뮬레이션(0.1)보다 작게 → 거친 실제 값에 덜 흔들림
const float REAL_EPS = 0.05f;   // 현실 탐색 비율: 시뮬레이션(0.1)의 절반
const int TOUCH_CM_ = 5;   // 우노와 같은 값 (시작 거리는 trigCm) (보상: 닿음 -1 / 앞이 트임 +1)
WormBrain* worm = nullptr;
Learner* learner = nullptr;
Preferences prefs;
uint32_t savedUpdates = 0;
String lastTrapRest = "";
const char* modeKo(char m) { return m == 'W' ? "커넥톰" : m == 'H' ? "병합" : m == 'L' ? "학습" : m == 'C' ? "오류 수정" : "규칙"; }
Fixer fixer;                    // 오류 수정 모드 (약 0.8KB)

void saveLearn() {
  if (!learner) return;
  prefs.begin("learn", false);
  prefs.putBytes("W", learner->W, sizeof(learner->W));
  prefs.putUInt("upd", learner->updates);
  prefs.end();
  savedUpdates = learner->updates;
  Serial.printf("[학습] 출력 연결 저장 (현실 수정 누적 %u회)\n", (unsigned)learner->updates);
}
void loadLearn() {
  prefs.begin("learn", true);
  size_t n = prefs.getBytesLength("W");
  if (n == sizeof(learner->W)) { prefs.getBytes("W", learner->W, n); learner->updates = savedUpdates = prefs.getUInt("upd", 0); }
  prefs.end();
  Serial.printf("[학습] %s (현실 수정 누적 %u회)\n", n == sizeof(learner->W) ? "저장된 출력 연결 불러옴" : "시뮬레이션 학습값으로 시작", (unsigned)learner->updates);
}
bool brainReady() {
  if (worm && learner) return true;
  worm = new (std::nothrow) WormBrain();
  learner = new (std::nothrow) Learner();
  if (!worm || !learner) { Serial.println("[커넥톰] 메모리 부족 → 규칙으로 대응"); delete worm; delete learner; worm = nullptr; learner = nullptr; return false; }
  learner->lr = REAL_LR; learner->eps = REAL_EPS;
  loadLearn();
  Serial.printf("[커넥톰] 준비 (남은 메모리 %u B)\n", ESP.getFreeHeap());
  return true;
}
void setAvoid(char m) {
  avoidMode = m;
  if (m != 'R' && !brainReady()) avoidMode = 'R';
  sendToUno(String("MODE ") + unoMode());
  Serial.printf("[장애물 대응] %s 모드\n", modeKo(avoidMode));
}
// 웹 설정 적용: 서버 /car 응답의 "brain":{...}
int brainNum(const String& resp, const char* key, int def, int lo, int hi) {
  String k = String("\"") + key + "\":";
  int i = resp.indexOf(k); if (i < 0) return def;
  int v = resp.substring(i + k.length()).toInt();
  return v < lo ? lo : v > hi ? hi : v;
}
void applyBrain(const String& resp) {
  int v = brainNum(resp, "bver", 0, 0, 1000000);
  if (v == brainVer) return;
  ruleBackMs = brainNum(resp, "ruleBack", ruleBackMs, 0, 2000);
  ruleTurnMs = brainNum(resp, "ruleTurn", ruleTurnMs, 0, 2000);
  ruleFwdMs  = brainNum(resp, "ruleFwd",  ruleFwdMs,  0, 2000);
  trigCm     = brainNum(resp, "trigCm",   trigCm,     10, 100);
  safeCm     = brainNum(resp, "safeCm",   safeCm,     3, trigCm);
  stuckMs    = brainNum(resp, "stuckMs",  stuckMs,    1000, 20000);
  WORM_THRESHOLD = brainNum(resp, "wormThr",  WORM_THRESHOLD, 5, 200);
  WORM_TURN_MS   = brainNum(resp, "wormTurn", WORM_TURN_MS,   100, 2000);
  WORM_MOVE_MS   = brainNum(resp, "wormMove", WORM_MOVE_MS,   100, 2000);
  WORM_HOLD_MS   = brainNum(resp, "wormHold", WORM_HOLD_MS,   0, 2000);
  faceStart  = brainNum(resp, "faceStart", faceStart ? 1 : 0, 0, 1) == 1;   // 도착 후 출발 방향 보기
  brainVer = v;
  Serial.printf("[웹 설정 #%d] 규칙 B%d/돌기%d/F%d, 시작 %dcm, 병합 안전 %dcm·갇힘 %dms, 커넥톰 문턱 %d·회전%d/이동%d/멈춤%d\n",
                v, ruleBackMs, ruleTurnMs, ruleFwdMs, trigCm, safeCm, stuckMs, WORM_THRESHOLD, WORM_TURN_MS, WORM_MOVE_MS, WORM_HOLD_MS);
  Serial.printf("[웹 설정] 도착 후 출발 방향 보기 %s\n", faceStart ? "켜짐" : "꺼짐");
  sendToUno(paramLine()); delay(30);
  String m = jsonStr(resp, "avoid");
  if (m.length() && strchr("RWHLC", m[0])) setAvoid(m[0]);
  int lr = brainNum(resp, "learnOn", -1, 0, 1);              // 학습 모드: 현실 학습 켜기(1)·끄기(0)
  if (lr >= 0 && learner) learner->train = lr == 1;
  if (lr >= 0 && avoidMode == 'L') Serial.printf("[학습] 현실 학습 %s\n", lr ? "켜짐" : "꺼짐 (출력 연결 고정)");
}
// 커넥톰 판단 하나를 기록 (위 traces 목록에)
void addTrace(char m, int f, int l, int r, int n, int L, int R, const char* acts) {
  if (nTrace == TRACE_MAX) { memmove(traces, traces + 1, sizeof(BrainTrace) * (TRACE_MAX - 1)); nTrace--; }   // 가장 오래된 것 버림
  BrainTrace& t = traces[nTrace++];
  t.m = m; t.f = f; t.l = l; t.r = r; t.n = n; t.L = L; t.R = R; t.th = WORM_THRESHOLD;
  strncpy(t.a, acts, sizeof(t.a) - 1); t.a[sizeof(t.a) - 1] = 0;
  t.nIds = 0;
  for (uint16_t i = 0; i < WORM_N && t.nIds < 80; i++) if (worm->active[i]) t.ids[t.nIds++] = i;   // 이번 판단에서 켜진 뉴런
}

// 우노 "NOSE 앞 왼쪽 오른쪽" → 커넥톰 계산 → "ACT ..." (응답이 1.5초 안에 가야 함)
void handleNose(const String& m) {
  if (avoidMode == 'R' || !brainReady()) { Serial2.printf("ACT B%d,R%d,F%d\n", ruleBackMs, ruleTurnMs, ruleFwdMs); return; }
  int f = 400, l = 400, r = 400;
  sscanf(m.c_str() + 4, "%d %d %d", &f, &l, &r);
  lastNoseAt = millis();
  uint32_t a0 = worm->adds + learner->adds, c0 = worm->cmps + learner->cmps;
  unsigned long t0 = micros();
  if (avoidMode == 'C') {
    int a = fixer.decide(*worm, l, r, millis());
    unsigned long us = micros() - t0;
    Serial2.print("ACT "); Serial2.println(FIX_ACT[a]);
    addTrace('C', f, l, r, fixer.nIdx, 0, 0, FIX_ACT[a]);
    Serial.printf("[오류 수정] %s → 자극 %c%s, 활성 뉴런 %d → %s (규칙이라면 %s)%s | %luus\n", m.c_str(), fixer.side,
                  fixer.stuck ? "+촉각" : "", (int)fixer.nIdx, FIX_ACT_KO[a], FIX_ACT_KO[fixer.ruleA],
                  fixer.stuck ? " [반복 갇힘]" : "", us);
    return;
  }
  if (avoidMode == 'L') {
    char side = (l < r - 10) ? 'L' : (r < l - 10) ? 'R' : 'B';     // 장애물이 가까운 쪽 코 뉴런 자극
    int a = learner->decide(*worm, side);
    unsigned long us = micros() - t0;
    Serial2.print("ACT "); Serial2.println(LEARN_ACT[a]);
    addTrace('L', f, l, r, learner->nIdx, 0, 0, LEARN_ACT[a]);
    Serial.printf("[학습] %s → 자극 %c, 활성 뉴런 %d → %s (기대 %.2f) | %luus, 연산 %u\n", m.c_str(), side, (int)learner->nIdx,
                  LEARN_ACT_KO[a], learner->lastQ, us, (unsigned)(worm->adds + learner->adds - a0 + worm->cmps + learner->cmps - c0));
    return;
  }
  worm->clearActive();
  worm->stimulateNose();
  int L, R; worm->run(L, R);
  char acts[48]; WormBrain::decide(L, R, acts, sizeof(acts));
  unsigned long us = micros() - t0;
  Serial2.print("ACT "); Serial2.println(acts);
  addTrace(avoidMode, f, l, r, worm->lastFired, L, R, acts);
  Serial.printf("[커넥톰] %s → 발화 %d, 근육 L=%d R=%d → %s | %luus, 연산 %u\n", m.c_str(), worm->lastFired, L, R, acts, us,
                (unsigned)(worm->adds - a0 + worm->cmps - c0));
}
// 학습 모드: 동작 뒤 앞거리 → 보상
void handleDone(const String& m) {
  if (avoidMode == 'C') { fixer.done(millis()); return; }   // 오류 수정: 보상 학습 없이 갇힘 판단용 시각만 기록
  if (!learner) return;
  int f = atoi(m.c_str() + 5);
  float rw = f < TOUCH_CM_ ? -1.0f : (f >= trigCm ? 1.0f : 0.0f);
  learner->reward(rw);
  Serial.printf("[학습] 동작 후 앞 %dcm → 보상 %+.0f%s\n", f, rw, learner->train ? "" : " (학습 꺼짐)");
}

void handleResult(String m) {
  String rest = m.substring(7); rest.replace(' ', ',');
  int k1 = rest.indexOf(',');                                       // 우노는 오류 수정 모드도 'L'로 알림 → 'C'로 바로잡음
  if (avoidMode == 'C' && k1 > 0 && rest.substring(k1 + 1, k1 + 3) == "L,") rest = rest.substring(0, k1 + 1) + "C" + rest.substring(k1 + 2);
  String route = curRoute; route.replace(',', ' ');
  if (learner && learner->updates != savedUpdates) saveLearn();     // 학습한 내용은 주행이 끝날 때 저장
  if (tripDest == "TRAP") {                                          // ㄷ자 실험: 탈출 여부는 사람이 판정
    lastTrapRest = rest;
    Serial.println("[ㄷ자] 시행 " + String(trialNo) + " 끝 (" + rest + ")  → 입구 밖으로 나왔으면 TRAP OK, 못 나왔으면 TRAP FAIL 입력");
    return;
  }
  String csv = String(trialNo) + "," + tripDest + "," + route + "," + rest;
  Serial.println("CSV," + csv);
  httpPost("/carlog", String("{\"line\":\"") + csv + "\"}", nullptr, 6000);
}
void handleUno(String m) {
  m.trim();
  if (!m.length()) return;
  Serial.println("[우노] " + m);
  if (m.startsWith("RESULT")) { handleResult(m); return; }
  if (m.startsWith("NOSE")) { handleNose(m); return; }
  if (m.startsWith("DONE")) { handleDone(m); return; }
  if (state != ST_DRIVING) return;
  if (m.startsWith("STEP")) lcdLine(1, "경로 " + m.substring(5) + "단계 · * = 멈춤");
  else if (m == "BLOCKED") lcdLine(1, "장애물 대응 중");
  else if (m == "CLEAR") lcdLine(1, "이동 중 · * = 멈춤");
  else if (m == "ARRIVED") { state = ST_IDLE; Serial.println("도착: " + destLabel()); lcdLine(0, destName() + " 도착"); lcdLine(1, "다음 목적지 선택"); msgUntil = millis() + 4000; clearDest(); }
  else if (m == "LOST" || m == "STOPPED") { state = ST_IDLE; heading = 0; lcdLine(0, m == "LOST" ? "경로 이탈" : "멈춤"); lcdLine(1, "다음 출발 때 차 방향 다시 입력"); msgUntil = millis() + 3000; }
}

// ===== USB 시리얼 (시험용) =====
//  SCAN        : 들리는 스테이션 신호 표
//  GO 7 N      : 네모방이면 S7로, 신공학관이면 키 '7' 목적지로 (차가 위(N)를 본 상태에서 출발)
//  ROOM / MAP  : 네모방 모드 / 신공학관 모드
//  STOP        : 멈춤
//  BRAIN R|W|H|L|C : 장애물 대응 방식 (규칙 / 커넥톰 / 병합 / 학습 / 오류 수정)
//  LEARN ON|OFF  : 현실 학습 켜기·끄기 (끄면 출력 연결 고정 = 시뮬레이션 그대로 시험)
//  LEARN SIM     : 시뮬레이션 학습값으로 되돌림   LEARN SAVE : 지금 저장
//  TRAP [cm]     : ㄷ자 실험 1회 (막힌 쪽을 보고 놓은 뒤 입력, 기본 120cm 직진 시도)
//  TRAP OK|FAIL  : 방금 시행 판정 (입구 밖으로 나왔는지) → 실험 결과 화면에 기록
void handleUsb(String m) {
  m.trim(); m.toUpperCase();
  if (m == "SCAN") {
    unsigned long now = millis();
    for (int i = 1; i <= MAX_ST; i++)
      if (rssiAt[i]) Serial.printf("  S%-2d %6.1f dBm  (%lus 전)\n", i, rssiAvg[i], (now - rssiAt[i]) / 1000);
    Serial.printf("  가장 가까움: S%d\n", nearestStation());
  } else if (m == "ROOM" || m == "MAP") {
    roomMode = (m == "ROOM"); clearDest(); state = ST_IDLE; showMode();
  } else if (m.startsWith("GO ") && m.length() >= 6) {   // 네모방: GO 12 N (S12로) / 신공학관: GO 7 N (키 '7')
    int sp = m.indexOf(' ', 3); if (sp < 0) return;
    String a = m.substring(3, sp); char d = m.charAt(sp + 1);
    if (!strchr("NESW", d) || state == ST_DRIVING) return;
    if (roomMode) { int n = a.toInt(); if (n >= 1 && n <= ROOM_MAX) { selRoom = n; startTrip(d); } }
    else { int i = findDest(a.charAt(0)); if (i >= 0) { selected = i; startTrip(d); } }
  } else if (m == "STOP") handleKey('*');
  else if (m.startsWith("BRAIN ") && m.length() >= 7 && strchr("RWHLC", m.charAt(6))) setAvoid(m.charAt(6));
  else if (m.startsWith("LEARN ")) {
    if (!brainReady()) return;
    String c = m.substring(6);
    if (c == "ON")  { learner->train = true;  Serial.printf("[학습] 켜짐 (학습률 %.2f)\n", learner->lr); }
    if (c == "OFF") { learner->train = false; Serial.println("[학습] 꺼짐 (출력 연결 고정)"); }
    if (c == "SIM") { learner->loadInit(); learner->updates = 0; prefs.begin("learn", false); prefs.clear(); prefs.end(); savedUpdates = 0; Serial.println("[학습] 시뮬레이션 학습값으로 되돌림"); }
    if (c == "SAVE") saveLearn();
  } else if (m == "TRAP OK" || m == "TRAP FAIL") {
    if (!lastTrapRest.length()) { Serial.println("[ㄷ자] 판정할 시행이 없어요"); return; }
    int c1 = lastTrapRest.indexOf(','), c2 = lastTrapRest.indexOf(',', c1 + 1);
    String mode = c2 > 0 ? lastTrapRest.substring(c1 + 1, c2) : lastTrapRest.substring(c1 + 1), tail = c2 > 0 ? lastTrapRest.substring(c2) : String("");
    String csv = String(trialNo) + ",TRAP,ㄷ자," + (m == "TRAP OK" ? "ARRIVED" : "LOST") + "," + mode + tail;
    Serial.println("CSV," + csv);
    httpPost("/carlog", String("{\"line\":\"") + csv + "\"}", nullptr, 6000);
    lastTrapRest = "";
  } else if (m.startsWith("TRAP")) {
    if (state == ST_DRIVING) return;
    int cm = m.length() > 5 ? m.substring(5).toInt() : 120; if (cm < 30) cm = 120;
    trialNo++; tripDest = "TRAP"; curRoute = String("G") + cm; state = ST_DRIVING; lastTrapRest = "";
    Serial.printf("[ㄷ자] 시행 %d 시작: %s 모드, G%d (막힌 쪽으로 직진 시도)\n", trialNo, modeKo(avoidMode), cm);
    sendToUno(String("MODE ") + unoMode()); delay(50);
    sendToUno("ROUTE " + curRoute);
  }
}

void setup() {
  if (BROWNOUT_OFF) WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);   // RX2=16, TX2=17
  Serial.println("\n[부팅 1] 시리얼 OK");
  Serial.println("[부팅 2] LCD 없음 (화면 글자는 웹으로)");
  lcdLine(0, "켜는 중"); lcdLine(1, CAR_ID);
  // 전원 아끼기: 와이파이 송신 세기를 낮추고(복도·핫스팟이면 충분), 와이파이 → BLE 순서로 시간 차를 두고 켬
  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    Serial.print("WiFi 연결 중");
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print('.'); }
    Serial.println(WiFi.status() == WL_CONNECTED ? String(" 성공: ") + WiFi.localIP().toString() : String(" 실패"));
  }
  delay(800);
  Serial.println("[부팅 3] BLE 켜는 중");
  if (USE_SCANNER) {
    Serial1.begin(115200, SERIAL_8N1, SCANNER_RX, -1);      // ESP32①에서 받기만
    Serial.printf("[ESP32 두 개] 신호 듣기는 ESP32①이 함 → GPIO%d로 받음 (이 보드는 블루투스 안 켬)\n", SCANNER_RX);
  }
  if ((CAR_SCAN && !USE_SCANNER) || CAR_BEACON) BLEDevice::init("");
  delay(300);
  Serial.println("[부팅 4] BLE 켜짐");
  if (CAR_BEACON) startCarBeacon();
  if (CAR_SCAN && !USE_SCANNER) {
    scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(new PeerCB(), true);   // 같은 기기도 매번 보고
    scan->setActiveScan(false);
    scan->setInterval(100);
    scan->setWindow(99);
  }
  Serial.printf("%s 준비: 서버 %s, 스테이션 비콘 Major %u 듣는 중\n", CAR_ID, SERVER, PEER_MAJOR);
  if (CAR_BEACON) Serial.printf("차 비콘 송신: Major %u, Minor %u (폰 비콘과 같은 값)\n", CAR_MAJOR, CAR_MINOR);
  else Serial.println("움직이는 스테이션 모드: 비콘은 안 쏘고, 벽 스테이션 신호로 위치를 잡음");
  if (!CAR_SCAN) Serial.println("스테이션 신호 듣기 끔: 차 위치를 알 수 없어 경로 요청이 실패함 (CAR_BEACON도 켜야 함)");
  delay(500);
  showMode();
  sendToUno(String("MODE ") + unoMode());
  delay(50); sendToUno(paramLine());
  showIdle();
  Serial.println("[부팅 5] 준비 끝, 스캔 시작");
}

// ESP32①(car_scanner)이 보낸 "RSSI 1:-61.5:12 2:-70.0:9" → 번호별 평균에 반영
String fromScanner;
unsigned long scannerAt = 0;
void handleScanner(const String& m) {
  if (!m.startsWith("RSSI")) return;
  scannerAt = millis();
  int i = 4;
  while (i < (int)m.length()) {
    while (i < (int)m.length() && m[i] == ' ') i++;
    int j = m.indexOf(' ', i); if (j < 0) j = m.length();
    String tok = m.substring(i, j); i = j;
    int a = tok.indexOf(':'), b = tok.indexOf(':', a + 1);
    if (a < 1 || b < 0) continue;
    int st = tok.substring(0, a).toInt(); float v = tok.substring(a + 1, b).toFloat(); int c = tok.substring(b + 1).toInt();
    if (st < 1 || st > MAX_ST || c < 1 || v > -20 || v < -110) continue;
    scanSum[st] += (long)lround(v * c); scanCnt[st] += c;
  }
}

void loop() {
  if (USE_SCANNER) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (c == '\n') { handleScanner(fromScanner); fromScanner = ""; }
      else if (c != '\r' && fromScanner.length() < 200) fromScanner += c;
    }
    static unsigned long lastCollect = 0, lastWarn = 0;
    if (millis() - lastCollect > 2000) {                 // 예전 2초 스캔과 같은 박자로 평균
      lastCollect = millis(); collectScan();
      if (state == ST_IDLE && !msgUntil) showIdle();
    }
    if (millis() - scannerAt > 5000 && millis() - lastWarn > 10000) {
      lastWarn = millis();
      Serial.printf("[ESP32 두 개] ESP32①에서 5초 넘게 신호가 안 옴 → 전원, GPIO17→GPIO%d 선, GND 연결 확인\n", SCANNER_RX);
    }
  }
  if (CAR_SCAN && !USE_SCANNER && scanDone) {                       // 스캔은 뒤에서 2초씩 계속 (키패드가 멈추지 않게)
    collectScan(); scan->clearResults();
    scanDone = false; scan->start(2, onScanEnd, false);
    if (state == ST_IDLE && !msgUntil) showIdle();
  }
  char k = keypad.getKey();
  if (k) handleKey(k);
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') { handleUno(fromUno); fromUno = ""; }
    else if (c != '\r' && fromUno.length() < 80) fromUno += c;
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleUsb(fromUsb); fromUsb = ""; }
    else if (c != '\r' && fromUsb.length() < 40) fromUsb += c;
  }
  if (msgUntil && millis() > msgUntil) { msgUntil = 0; if (state == ST_IDLE) showIdle(); }
  // 장애물 대응 중(마지막 NOSE 후 2.5초 안)에는 보고를 미룸: 보고(HTTPS)가 길어지면 우노가 ACT를 기다리다 시간 초과됨
  //  (단, 15초 넘게 못 보냈으면 그냥 보냄)
  bool inEpisode = millis() - lastNoseAt < 2500;
  if (reportAt && millis() > reportAt && state != ST_DRIVING) { reportAt = 0; lastReport = millis(); reportPos(); }   // 키패드로 화면이 바뀜 → 웹에 바로 표시
  if (millis() - lastReport > (inEpisode ? 15000UL : REPORT_MS) && state != ST_FACING) { lastReport = millis(); reportAt = 0; reportPos(); }
  // 와이파이가 끊겼거나 켤 때 핫스팟이 없었으면 15초마다 다시 연결 시도
  static unsigned long lastWifiTry = 0;
  if (strlen(WIFI_SSID) && WiFi.status() != WL_CONNECTED && millis() - lastWifiTry > 15000) {
    lastWifiTry = millis();
    Serial.printf("[와이파이] 연결 안 됨 → '%s'에 다시 연결 시도\n", WIFI_SSID);
    WiFi.disconnect(); delay(100);
    WiFi.begin(WIFI_SSID, WIFI_PASS); WiFi.setTxPower(WIFI_POWER_8_5dBm);
  }
  static bool wasOn = false;
  bool on = WiFi.status() == WL_CONNECTED;
  if (on && !wasOn) Serial.println("[와이파이] 연결됨: " + WiFi.localIP().toString());
  wasOn = on;
}
