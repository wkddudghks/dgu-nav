// 오류 수정 모드 (C) — 규칙을 모방 학습한 커넥톰 + 반복 갇힘 대응
//  1) 장애물이 가까운 쪽 코 뉴런만 자극 (좌우를 항상 구분: 학습 모드의 10cm 양쪽 자극 때문에 생기던 불일치 제거)
//  2) 동작이 끝나고 곧바로 또 막히는 일이 3번 연속이면 "반복 갇힘" → 앞쪽 촉각 뉴런(ALML, ALMR, AVM)도 자극
//  3) 커넥톰 3단계 실행 → 활성 뉴런 패턴 → 출력 연결 FIX_W 평균이 가장 큰 동작
//  출력 연결은 worm/imitate_rule.py(시뮬레이션)에서 학습한 값을 그대로 씀. 차에서는 고정
// 순수 C++
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "worm_brain.h"
#include "fix_init.h"

// 0~3 = 학습 모드와 같은 동작, 4~5 = 뒤돌아 탈출 (우노는 한 동작 최대 2000ms라 F3000을 F2000,F1000으로 나눔)
static const char* const FIX_ACT[FIX_A] = {"B300,L600,F400", "B300,R600,F400", "L800,F400", "R800,F400",
                                           "B300,L2000,F2000,F1000", "B300,R2000,F2000,F1000"};
static const char* const FIX_ACT_KO[FIX_A] = {"물러나 왼쪽", "물러나 오른쪽", "제자리 왼쪽", "제자리 오른쪽",
                                              "뒤돌아 탈출 왼쪽", "뒤돌아 탈출 오른쪽"};

class Fixer {
public:
  static const int TICKS = 3;
  static const int STUCK_N = 3;                 // 연속 몇 번이면 갇힘
  unsigned long stuckGapMs = 800;               // DONE 뒤 이 시간 안에 또 NOSE면 "연속" (시뮬레이션 0.3초 + 우노 초음파·시리얼 시간)
  uint16_t idx[WORM_N]; uint16_t nIdx = 0;
  uint16_t touch[3] = {0, 0, 0}; uint8_t nTouch = 0;
  int consec = 0; bool stuck = false; char side = 'R';
  unsigned long lastDone = 0;
  int lastA = -1, ruleA = 0; float lastQ = 0;
  uint32_t adds = 0, cmps = 0, decisions = 0, stuckCount = 0;

  Fixer() {
    const char* names[3] = {"ALML", "ALMR", "AVM"};
    for (int k = 0; k < 3; k++)
      for (uint16_t n = 0; n < WORM_N; n++)
        if (strcmp(WORM_NAME[n], names[k]) == 0) { touch[nTouch++] = n; break; }
  }
  void done(unsigned long now) { lastDone = now; }   // 우노가 동작을 끝냄 (DONE)

  int decide(WormBrain& b, int l, int r, unsigned long now) {
    consec = (lastDone && now - lastDone < stuckGapMs) ? consec + 1 : 1;
    stuck = consec >= STUCK_N;
    if (stuck) stuckCount++;
    side = l < r ? 'L' : 'R';
    ruleA = l >= r ? 0 : 1;                      // 규칙이었다면 고를 동작 (비교 기록용)

    b.clearActive();
    b.stimulateNoseSide(side);
    if (stuck) for (uint8_t k = 0; k < nTouch; k++) { b.accumulate(touch[k]); b.active[touch[k]] = 1; }
    int L, R;
    for (int k = 0; k < TICKS; k++) b.run(L, R);
    nIdx = 0;
    for (uint16_t n = 0; n < WORM_N; n++) if (b.active[n]) idx[nIdx++] = n;

    float q[FIX_A];
    for (int a = 0; a < FIX_A; a++) {
      float s = 0; for (uint16_t i = 0; i < nIdx; i++) s += FIX_W[a][idx[i]];
      q[a] = nIdx ? s / nIdx : 0;
    }
    adds += FIX_A * nIdx; cmps += FIX_A - 1;
    float best = q[0]; for (int i = 1; i < FIX_A; i++) if (q[i] > best) best = q[i];
    int ties[FIX_A], nt = 0;
    for (int i = 0; i < FIX_A; i++) if (q[i] == best) ties[nt++] = i;
    lastA = ties[rand() % nt]; lastQ = best; decisions++;
    return lastA;
  }
};
