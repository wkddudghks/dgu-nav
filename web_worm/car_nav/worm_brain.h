// 선충 커넥톰 뇌 — Busbice 외(2014) GoPiGo Connectome 동작 방식을 그대로 옮김 (GNU GPL v2)
//  1) 감각 뉴런 자극: 그 뉴런의 연결 대상에 가중치를 더함 (dendriteAccumulate)
//  2) 실행: 누적값 |값| > 문턱(기본 30) 인 뉴런이 발화 → 연결 대상에 가중치 더하고 자기 값은 0 (runconnectome)
//  3) 왼쪽/오른쪽 몸통 근육 누적값을 합산 → 바퀴 동작 결정 (motorcontrol)
//  + 학습 모드용: 활성 뉴런 표시(active), 연산량 계측(adds, cmps)
// 순수 C++ — ESP32와 PC 테스트에서 똑같이 사용
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "worm_connectome.h"

// 웹 설정 화면에서 바꿀 수 있는 값 (car_nav가 서버에서 받아 넣음). 기본값 = 원본 GoPiGo 코드
int WORM_THRESHOLD = 30;      // 발화 문턱 (작을수록 뉴런이 잘 발화 → 더 예민)
int WORM_TURN_MS   = 800;     // 회전 동작 시간
int WORM_MOVE_MS   = 500;     // 전진·후진 동작 시간
int WORM_HOLD_MS   = 500;     // 동작 뒤 멈춤 시간

class WormBrain {
public:
  int16_t ps[WORM_N][2];
  uint8_t cur = 0, nxt = 1;
  int lastL = 0, lastR = 0, lastFired = 0;
  uint8_t active[WORM_N];        // 학습 모드: 이번 판단에서 활성화된 뉴런(자극 + 발화) 표시
  uint32_t adds = 0, cmps = 0;   // 연산량 계측: 가중치 덧셈 / 비교 횟수 (누적)

  WormBrain() { reset(); }
  void reset() { memset(ps, 0, sizeof(ps)); cur = 0; nxt = 1; clearActive(); }
  void clearActive() { memset(active, 0, sizeof(active)); }

  // 원본과 같이: 다음 상태 = 가중치 + 현재 상태 (덮어쓰기)
  void accumulate(uint16_t n) {
    for (uint16_t e = WORM_OFF[n]; e < WORM_OFF[n + 1]; e++) {
      uint16_t t = WORM_TGT[e];
      ps[t][nxt] = (int16_t)(WORM_W[e] + ps[t][cur]);
    }
    adds += WORM_OFF[n + 1] - WORM_OFF[n];
  }
  void stimulateNose() { for (int i = 0; i < WORM_NOSE_N; i++) accumulate(WORM_NOSE[i]); }
  // 학습 모드: side = 'L'이면 왼쪽(이름 끝 L) 코 뉴런만, 'R'이면 오른쪽만, 그 밖엔 전부 자극
  void stimulateNoseSide(char side) {
    for (int i = 0; i < WORM_NOSE_N; i++) {
      uint16_t n = WORM_NOSE[i];
      const char* nm = WORM_NAME[n]; char last = nm[strlen(nm) - 1];
      if (side == 'L' && last != 'L') continue;
      if (side == 'R' && last != 'R') continue;
      accumulate(n); active[n] = 1;
    }
  }
  void stimulateFood() { for (int i = 0; i < WORM_FOOD_N; i++) accumulate(WORM_FOOD[i]); }

  // 한 번 실행 → 왼쪽/오른쪽 근육 합
  void run(int& L, int& R) {
    lastFired = 0;
    for (uint16_t n = 0; n < WORM_N; n++) {
      if (WORM_KIND[n] == 0) cmps++;
      if (WORM_KIND[n] == 0 && abs(ps[n][cur]) > WORM_THRESHOLD) {
        accumulate(n); ps[n][0] = 0; ps[n][1] = 0; lastFired++; active[n] = 1;
      }
    }
    L = 0; R = 0;
    for (uint16_t n = 0; n < WORM_N; n++) {
      if (WORM_KIND[n] == 1) { L += ps[n][cur]; ps[n][cur] = 0; adds++; }
      else if (WORM_KIND[n] == 2) { R += ps[n][cur]; ps[n][cur] = 0; adds++; }
    }
    uint8_t t = cur; cur = nxt; nxt = t;
    lastL = L; lastR = R;
  }

  // 원본 motorcontrol 판단 → 동작 목록 "L800,B500,H500"
  //  F=전진 B=후진 L=왼쪽 제자리 회전 R=오른쪽 제자리 회전 H=정지 대기 (숫자 = ms)
  static void decide(int L, int R, char* out, size_t n) {
    out[0] = 0;
    auto add = [&](char c, int ms) {
      size_t k = strlen(out);
      snprintf(out + k, n - k, "%s%c%d", k ? "," : "", c, ms);
    };
    if (L == 0 && R == 0) { add('H', WORM_HOLD_MS); return; }
    if (R <= 0 && L < 0) {
      float tr = (float)R / (float)L;
      if (tr <= 0.6f) add('L', WORM_TURN_MS); else if (tr >= 2) add('R', WORM_TURN_MS);
      add('B', WORM_MOVE_MS); add('H', WORM_HOLD_MS); return;
    }
    if (R <= 0 && L >= 0) { add('R', WORM_TURN_MS); add('H', WORM_HOLD_MS); return; }
    if (R >= 0 && L <= 0) { add('L', WORM_TURN_MS); add('H', WORM_HOLD_MS); return; }
    float tr = (float)R / (float)L;
    if (tr <= 0.6f) add('L', WORM_TURN_MS); else if (tr >= 2) add('R', WORM_TURN_MS);
    add('F', WORM_MOVE_MS); add('H', WORM_HOLD_MS);
  }
};
