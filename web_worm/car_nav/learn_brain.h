// 학습 모드 (초파리 버섯체 방식) — 커넥톰 연결은 그대로 두고, 마지막 출력 연결만 보상으로 수정
//  1) 장애물이 가까운 쪽 코 감각뉴런 자극 → 커넥톰 3단계 실행 → 활성 뉴런 목록 (희소한 패턴)
//  2) 동작별 출력 연결 W[동작][뉴런]의 평균 = 그 동작의 기대 보상 → 가장 큰 동작 선택
//  3) 동작 후 보상(접촉 -1 / 앞이 트임 +1 / 그 밖 0)으로 고른 동작의 W만 수정: W += lr × (보상 − 기대)
// 시뮬레이션(worm/compare3.py의 Learner)과 같은 규칙 — 순수 C++
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "worm_brain.h"
#include "learn_init.h"

static const char* const LEARN_ACT[LEARN_A] = {"B300,L600,F400", "B300,R600,F400", "L800,F400", "R800,F400"};
static const char* const LEARN_ACT_KO[LEARN_A] = {"물러나 왼쪽", "물러나 오른쪽", "제자리 왼쪽", "제자리 오른쪽"};

class Learner {
public:
  static const int TICKS = 3;          // 판단 1회에 커넥톰 실행 단계 수
  float W[LEARN_A][WORM_N];
  float lr = 0.1f, eps = 0.1f;
  bool train = true;                   // false면 W를 고정하고 가장 좋은 동작만 고름
  int lastA = -1; float lastQ = 0;
  uint16_t idx[WORM_N]; uint16_t nIdx = 0;
  uint32_t adds = 0, cmps = 0, updates = 0;

  Learner() { loadInit(); }
  void loadInit() { memcpy(W, LEARN_W0, sizeof(W)); }   // 시뮬레이션에서 학습한 값으로 시작
  void zero() { memset(W, 0, sizeof(W)); }              // 학습 전 상태(동작을 무작위로 고름)

  // 커넥톰 실행부터 동작 선택까지. side: 'L' 'R' 또는 그 밖(양쪽)
  int decide(WormBrain& b, char side) {
    b.clearActive();
    b.stimulateNoseSide(side);
    int L, R;
    for (int k = 0; k < TICKS; k++) b.run(L, R);
    nIdx = 0;
    for (uint16_t n = 0; n < WORM_N; n++) if (b.active[n]) idx[nIdx++] = n;
    float q[LEARN_A];
    for (int a = 0; a < LEARN_A; a++) {
      float s = 0; for (uint16_t i = 0; i < nIdx; i++) s += W[a][idx[i]];
      q[a] = nIdx ? s / nIdx : 0;
    }
    adds += LEARN_A * nIdx; cmps += LEARN_A - 1;
    int a;
    if (train && (rand() % 1000) < (int)(eps * 1000)) a = rand() % LEARN_A;
    else {
      float best = q[0]; for (int i = 1; i < LEARN_A; i++) if (q[i] > best) best = q[i];
      int ties[LEARN_A], nt = 0;
      for (int i = 0; i < LEARN_A; i++) if (q[i] == best) ties[nt++] = i;
      a = ties[rand() % nt];
    }
    lastA = a; lastQ = q[a];
    return a;
  }

  // 동작이 끝난 뒤 보상으로 고른 동작의 출력 연결만 수정
  void reward(float r) {
    if (lastA < 0) return;
    if (train) {
      float d = lr * (r - lastQ);
      for (uint16_t i = 0; i < nIdx; i++) W[lastA][idx[i]] += d;
      adds += nIdx + 1; updates++;
    }
    lastA = -1;
  }
};
