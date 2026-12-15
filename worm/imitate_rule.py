# 규칙 모방 커넥톰: 커넥톰이 규칙 방식을 최대한 똑같이 따라 하게 만든 뒤,
# 시뮬레이션에서 오류가 생기는 상황을 찾아내고 그 상황만 고쳐서 다시 가르치는 코드
#
#  1단계 (모방): 규칙 차가 장애물을 만날 때마다 커넥톰 활성 패턴과 "규칙이 고른 동작"을 모아 출력 연결 W를 학습
#  2단계 (오류 찾기): 커넥톰 차를 직접 달리게 하고, 장애물 대응 1번마다 아래 오류를 기록
#     - 불일치: 같은 상황에서 규칙과 다른 동작을 고름
#     - 충돌: 고른 동작 중에 벽에 부딪힘
#     - 반복 갇힘: 장애물 대응이 끝나자마자 또 막히는 일이 3번 연속 (ㄷ자에서 규칙이 실패하는 상황)
#  3단계 (해결): 오류 종류마다 원인을 고치고, 오류 난 상황을 정답과 함께 다시 학습 (DAgger 방식, 3회 반복)
#     - 불일치 → 입력 구분 문제: 좌우 거리 차이가 10cm 미만이면 코 뉴런을 양쪽 다 자극해서 패턴이 같아짐
#                → 좌우 중 가까운 쪽을 항상 구분해서 자극
#     - 반복 갇힘 → 규칙에 없는 상황: 갇힘을 감지하면 앞쪽 촉각 뉴런(ALML, ALMR, AVM)을 함께 자극해 다른 패턴을 만들고,
#                → 그 상황에서는 "동작마다 미리 굴려 보고(가상 시행) 가장 잘 빠져나간 동작"을 정답으로 가르침
#                → 뒤로 돌아 나가는 탈출 동작 2개를 추가
#     - 충돌 → 같은 방법(미리 굴려 보기)으로 부딪히지 않는 동작을 정답으로 다시 가르침
#
#  커넥톰 계산은 차 ESP32(car_nav/worm_brain.h, learn_brain.h)와 같은 방식 (연결 덮어쓰기, 문턱 30, 3단계 실행)
#  사용: python3 imitate_rule.py [평가 시행 수=100] [학습용 주행 수=60]
import copy, json, math, os, random, sys, time
from collections import deque
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NET_PATH = os.path.join(HERE, "..", "public", "worm_net.json")

# ---------------- 커넥톰 (ESP32 worm_brain.h와 같은 계산) ----------------
NET = json.load(open(NET_PATH, encoding="utf-8"))
NAME, KIND, OFF, TGT, WGT = NET["name"], NET["kind"], NET["off"], NET["tgt"], NET["w"]
N = len(NAME)
NOSE = NET["nose"]
TOUCH = [NAME.index(n) for n in ("ALML", "ALMR", "AVM")]     # 앞쪽 촉각 뉴런: "갇힘" 신호로 사용
THRESHOLD, TICKS = 30, 3

def i16(v): return ((v + 32768) & 0xFFFF) - 32768

class Brain:
    def __init__(self):
        self.ps = [[0, 0] for _ in range(N)]; self.cur, self.nxt = 0, 1
        self.active = set()
    def accumulate(self, n):
        ps, cur, nxt = self.ps, self.cur, self.nxt
        for e in range(OFF[n], OFF[n + 1]):
            t = TGT[e]; ps[t][nxt] = i16(WGT[e] + ps[t][cur])
    def stimulate(self, side, stuck):
        for n in NOSE:
            last = NAME[n][-1]
            if side == "L" and last != "L": continue
            if side == "R" and last != "R": continue
            self.accumulate(n); self.active.add(n)
        if stuck:
            for n in TOUCH: self.accumulate(n); self.active.add(n)
    def run(self):
        ps = self.ps
        for n in range(N):
            if KIND[n] == 0 and abs(ps[n][self.cur]) > THRESHOLD:
                self.accumulate(n); ps[n][0] = ps[n][1] = 0; self.active.add(n)
        for n in range(N):
            if KIND[n] in (1, 2): ps[n][self.cur] = 0
        self.cur, self.nxt = self.nxt, self.cur
    def pattern(self, side, stuck):
        """판단 1회: 자극 → 3단계 실행 → 활성 뉴런 목록 (learn_brain.h의 decide 앞부분)"""
        self.active = set(); self.stimulate(side, stuck)
        for _ in range(TICKS): self.run()
        return sorted(self.active)

# ---------------- 동작 ----------------
# 0, 1 = 규칙과 똑같은 동작 (후진 0.3초 → 넓은 쪽으로 0.6초 회전 → 전진 0.4초)
# 2, 3 = 기존 학습 모드의 제자리 회전, 4, 5 = 새 탈출 동작 (뒤로 돌아 입구 쪽으로 나가기)
ACTS = [
    ("물러나 왼쪽",    "B300,L600,F400"),
    ("물러나 오른쪽",  "B300,R600,F400"),
    ("제자리 왼쪽",    "L800,F400"),
    ("제자리 오른쪽",  "R800,F400"),
    ("뒤돌아 탈출 왼쪽",  "B300,L2000,F3000"),
    ("뒤돌아 탈출 오른쪽", "B300,R2000,F3000"),
]
def parse(s):
    return [({"F": "fwd", "B": "back", "L": "left", "R": "right", "H": "stop"}[p[0]], int(p[1:]) / 1000) for p in s.split(",")]
ACT_STEPS = [parse(s) for _, s in ACTS]

# ---------------- 환경 (compare3.py와 같은 복도·ㄷ자) ----------------
RES, V, OMEGA, DT, R_ROBOT, TRIG = 0.02, 0.15, math.radians(90), 0.05, 0.08, 30

def make_world(kind, rnd):
    if kind == "course":       # ㄱ자 복도(폭 0.9m) + 무작위 장애물 2개, 끝까지 가면 성공
        W, H = 5.4, 4.2
        free = np.zeros((int(W / RES), int(H / RES)), bool)
        def carve(x1, y1, x2, y2): free[int(x1/RES):int(x2/RES), int(y1/RES):int(y2/RES)] = True
        carve(0.2, 0.2, 5.0, 1.1); carve(4.1, 0.2, 5.0, 4.0)
        obs = []
        x = rnd.uniform(1.5, 3.4); side = rnd.random() < .5
        obs.append((x, 0.2 if side else 0.6, x + .3, 0.7 if side else 1.1))
        y = rnd.uniform(1.6, 3.0); side = rnd.random() < .5
        obs.append((4.1 if side else 4.5, y, 4.6 if side else 5.0, y + .3))
        for (a, b, c, d) in obs: free[int(a/RES):int(c/RES), int(b/RES):int(d/RES)] = False
        return dict(kind=kind, free=free, start=(0.5, 0.65, math.radians(rnd.uniform(-10, 10))),
                    wps=[(4.55, 0.65), (4.55, 3.6)], limit=150, goal_r=0.25)
    # ㄷ자(안쪽 폭 0.44m, 깊이 0.82m, 오른쪽이 막힘). 막힌 쪽을 보고 출발, 입구(x=1.0) 밖으로 나오면 성공 (실제 실험 판정과 같음)
    W, H = 3.0, 2.4
    free = np.zeros((int(W / RES), int(H / RES)), bool)
    free[int(.2/RES):int(2.8/RES), int(.2/RES):int(2.2/RES)] = True
    for (a, b, c, d) in [(1.0, 0.9, 1.9, 0.98), (1.0, 1.42, 1.9, 1.5), (1.82, 0.9, 1.9, 1.5)]:
        free[int(a/RES):int(c/RES), int(b/RES):int(d/RES)] = False
    return dict(kind=kind, free=free, start=(1.45, 1.2, math.radians(rnd.uniform(-15, 15))),
                wps=[(2.5, 1.2)], limit=60, goal_r=0.25, exit_x=0.95)

def is_free(w, x, y):
    i, j = int(x / RES), int(y / RES)
    f = w["free"]
    return 0 <= i < f.shape[0] and 0 <= j < f.shape[1] and f[i, j]
_ANG = [(math.cos(a), math.sin(a)) for a in np.linspace(0, 2 * math.pi, 10, endpoint=False)]
def body_free(w, x, y):
    return is_free(w, x, y) and all(is_free(w, x + R_ROBOT * c, y + R_ROBOT * s) for c, s in _ANG)
def ray(w, x, y, th, maxd=1.0):
    c, s = math.cos(th), math.sin(th); d = R_ROBOT
    while d < maxd:
        if not is_free(w, x + d * c, y + d * s): return d - R_ROBOT
        d += RES
    return maxd
def sonar(w, x, y, th, rnd, rel=0):
    d = min(ray(w, x, y, th + math.radians(rel + a)) for a in (-15, 0, 15))
    return max(0, d * 100 + rnd.gauss(0, 2))

def geo_field(w):
    """벽을 돌아가는 실제 거리(격자 BFS): 복도는 목표까지, ㄷ자는 입구 밖까지"""
    f = w["free"]; D = np.full(f.shape, 1e9); q = deque()
    if w["kind"] == "trap":
        ex = int(w["exit_x"] / RES)
        for i in range(ex):
            for j in range(f.shape[1]):
                if f[i, j]: D[i, j] = 0; q.append((i, j))
    else:
        gx, gy = w["wps"][-1]; i, j = int(gx / RES), int(gy / RES); D[i, j] = 0; q.append((i, j))
    while q:
        i, j = q.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < f.shape[0] and 0 <= b < f.shape[1] and f[a, b] and D[a, b] > D[i, j] + 1:
                D[a, b] = D[i, j] + 1; q.append((a, b))
    return D * RES

# ---------------- 로봇 ----------------
STUCK_N, STUCK_GAP = 3, 0.3     # 대응이 끝나고 0.3초 안에 또 막히는 일이 3번 연속이면 "반복 갇힘" (차에서도 NOSE 간격으로 셀 수 있음)

class Robot:
    def __init__(self, w, policy, rnd):
        self.w, self.policy, self.rnd = w, policy, rnd
        self.x, self.y, self.th = w["start"]; self.t = 0.0
        self.wp = 0; self.collisions = 0; self._blk = False
        self.hist = []; self.done = False; self.last_end = -9.0; self.consec = 0
    def step(self, kind):
        nx, ny = self.x, self.y
        if kind == "fwd":  nx += V * DT * math.cos(self.th); ny += V * DT * math.sin(self.th)
        if kind == "back": nx -= V * DT * math.cos(self.th); ny -= V * DT * math.sin(self.th)
        if kind == "left":  self.th += OMEGA * DT
        if kind == "right": self.th -= OMEGA * DT
        if kind in ("fwd", "back"):
            if body_free(self.w, nx, ny): self.x, self.y = nx, ny; self._blk = False
            else:
                if not self._blk: self.collisions += 1
                self._blk = True
        self.t += DT; self.hist.append((self.x, self.y))
        if self.w["kind"] == "trap": self.done = self.x < self.w["exit_x"]
        else:
            gx, gy = self.w["wps"][-1]
            self.done = math.hypot(self.x - gx, self.y - gy) < self.w["goal_r"]
    def do(self, steps):
        for kind, dur in steps:
            for _ in range(int(round(dur / DT))):
                if self.done or self.t >= self.w["limit"]: return
                self.step(kind)
    def nav(self):
        wx, wy = self.w["wps"][self.wp]
        if math.hypot(self.x - wx, self.y - wy) < 0.2 and self.wp < len(self.w["wps"]) - 1:
            self.wp += 1; wx, wy = self.w["wps"][self.wp]
        err = (math.atan2(wy - self.y, wx - self.x) - self.th + math.pi) % (2 * math.pi) - math.pi
        self.do([("left" if err > 0 else "right", 0.1)] if abs(err) > math.radians(20) else [("fwd", 0.1)])
    def run(self):
        while not self.done and self.t < self.w["limit"]:
            f = sonar(self.w, self.x, self.y, self.th, self.rnd)
            if f < TRIG:
                l = sonar(self.w, self.x, self.y, self.th, self.rnd, 60)
                r = sonar(self.w, self.x, self.y, self.th, self.rnd, -60)
                self.consec = self.consec + 1 if self.t - self.last_end < STUCK_GAP else 1
                stuck = self.consec >= STUCK_N
                a = self.policy.act(self, f, l, r, stuck)
                c0 = self.collisions
                self.do(ACT_STEPS[a])
                self.last_end = self.t
                self.policy.after(self, a, self.collisions - c0)
            else:
                self.nav()
        return dict(success=self.done, time=round(self.t, 1), collisions=self.collisions)
    def clone(self):
        c = copy.copy(self); c.hist = []; c.rnd = random.Random(1)
        return c

def rule_action(l, r): return 0 if l >= r else 1      # 규칙: 더 넓은 쪽으로 (compare3.py react_rule)

class RulePolicy:
    name = "규칙"
    def act(self, rb, f, l, r, stuck): return rule_action(l, r)
    def after(self, rb, a, col): pass

# ---------------- 규칙 모방 커넥톰 ----------------
class ImitationBrain:
    """encode: 'v0' = 지금 학습 모드와 같은 입력 (좌우 차이 10cm 미만이면 양쪽 자극)
               'v1' = 좌우를 항상 구분해서 자극
               'v2' = v1 + 갇힘이면 앞쪽 촉각 뉴런 추가 자극, 탈출 동작 사용"""
    def __init__(self, encode, n_act, lr=0.1, seed=0):
        self.encode, self.n_act, self.lr = encode, n_act, lr
        self.W = np.zeros((n_act, N)); self.rng = random.Random(seed)
        self.brain = Brain()
    def inputs(self, l, r, stuck):
        if self.encode == "v0": side = "L" if l < r - 10 else "R" if r < l - 10 else "B"
        else: side = "L" if l < r else "R"            # 가까운 쪽 코 뉴런 (같으면 오른쪽 = 규칙이 왼쪽으로 도는 경우)
        return side, (stuck if self.encode == "v2" else False)
    def q(self, idx): return self.W[:, idx].mean(axis=1) if idx else np.zeros(self.n_act)
    def choose(self, idx):
        q = self.q(idx); best = np.flatnonzero(q == q.max())
        return int(self.rng.choice(list(best)))
    def fit(self, data, epochs=8):
        """오차 학습: 정답 동작 1, 나머지 0이 되도록 출력 연결만 조정 (learn_brain.h의 reward와 같은 꼴)"""
        order = list(range(len(data)))
        for _ in range(epochs):
            self.rng.shuffle(order)
            for k in order:
                idx, a = data[k]
                if not idx: continue
                tgt = np.zeros(self.n_act); tgt[a] = 1
                d = self.lr * (tgt - self.q(idx))
                self.W[:, idx] += d[:, None]

class ImitationPolicy:
    """커넥톰 차: 학습한 출력 연결로 동작 선택. collect=True면 장애물마다 (패턴, 정답, 오류) 기록"""
    def __init__(self, ib, teacher="rule", collect=False, drive="brain"):
        self.ib, self.teacher, self.collect, self.drive = ib, teacher, collect, drive
        self.data, self.log = [], []
        self.name = "규칙 모방 커넥톰"
    def label(self, rb, l, r, stuck):
        """정답: 평소엔 규칙의 동작, (v2) 갇힘이면 동작마다 가상 시행해서 가장 잘 빠져나간 동작"""
        if self.teacher == "oracle" and stuck: return oracle(rb, self.ib.n_act)
        return rule_action(l, r)
    def act(self, rb, f, l, r, stuck):
        side, st = self.ib.inputs(l, r, stuck)
        idx = self.ib.brain.pattern(side, st)
        a = self.ib.choose(idx)
        self._cur = dict(idx=idx, stuck=stuck, rule=rule_action(l, r), chosen=a, side=side)
        if self.collect:
            y = self.label(rb, l, r, stuck); self._cur["label"] = y
            self.data.append((idx, y))
        if self.drive == "rule": a = rule_action(l, r)       # 1단계: 규칙이 운전하며 데이터만 모음
        return a
    def after(self, rb, a, col):
        self._cur["collision"] = col > 0
        self.log.append(self._cur)
        if self.collect and col > 0 and self.teacher == "oracle":
            pass

def oracle(rb, n_act, horizon=5.0):
    """가상 시행: 지금 상태에서 동작 a를 하고 규칙으로 5초 더 달린 뒤, 목표(ㄷ자는 입구 밖)까지 남은 실제 거리 + 충돌 벌점이 가장 작은 동작"""
    D = rb.w.setdefault("_geo", geo_field(rb.w))
    best, best_s = 0, 1e9
    for a in range(n_act):
        c = rb.clone(); c.policy = RulePolicy(); c0 = c.collisions
        c.do(ACT_STEPS[a])
        end = min(c.t + horizon, c.w["limit"])
        while not c.done and c.t < end:
            f = sonar(c.w, c.x, c.y, c.th, c.rnd)
            if f < TRIG:
                l = sonar(c.w, c.x, c.y, c.th, c.rnd, 60); r = sonar(c.w, c.x, c.y, c.th, c.rnd, -60)
                c.do(ACT_STEPS[rule_action(l, r)])
            else: c.nav()
        s = 0 if c.done else D[int(c.x / RES), int(c.y / RES)]
        s += 1.0 * (c.collisions - c0)          # 충돌 1번 = 1m 손해로 계산
        if s < best_s: best, best_s = a, s
    return best

# ---------------- 실행 ----------------
def episode(kind, seed, policy):
    rnd = random.Random(seed); w = make_world(kind, rnd)
    rb = Robot(w, policy, random.Random(seed * 7 + 1))
    return rb.run()

def evaluate(make_policy, seeds):
    out = {}
    for kind in ("course", "trap"):
        rs, logs = [], []
        for s in seeds:
            p = make_policy(); rs.append(episode(kind, s, p)); logs += getattr(p, "log", [])
        ok = [r for r in rs if r["success"]]
        e = dict(success=round(100 * len(ok) / len(rs), 1),
                 collisions=round(sum(r["collisions"] for r in rs) / len(rs), 2),
                 time=round(sum(r["time"] for r in ok) / len(ok), 1) if ok else None)
        if logs:   # 오류 집계 (장애물 대응 1번 기준)
            n = len(logs)
            e["events"] = n
            e["mismatch_%"] = round(100 * sum(g["chosen"] != g["rule"] and not g["stuck"] for g in logs) / n, 1)
            e["collision_%"] = round(100 * sum(g["collision"] for g in logs) / n, 1)
            e["stuck_%"] = round(100 * sum(g["stuck"] for g in logs) / n, 1)
        out[kind] = e
    return out

def train(encode, n_act, teacher, n_train, rounds=3, seed=0):
    ib = ImitationBrain(encode, n_act, seed=seed)
    data = []
    # 1단계: 규칙이 운전하는 동안 커넥톰 패턴과 규칙의 동작을 모음
    for s in range(n_train):
        for kind in ("course", "trap"):
            ib.brain = Brain()
            p = ImitationPolicy(ib, teacher, collect=True, drive="rule")
            episode(kind, 50000 + s, p); data += p.data
    ib.fit(data)
    # 2~3단계: 커넥톰이 직접 운전 → 오류 난 상황에 정답을 붙여 다시 학습 (DAgger)
    for r in range(rounds):
        new = []
        for s in range(n_train):
            for kind in ("course", "trap"):
                ib.brain = Brain()
                p = ImitationPolicy(ib, teacher, collect=True, drive="brain")
                episode(kind, 60000 + r * 1000 + s, p)
                for g, (idx, y) in zip(p.log, p.data):
                    if g["chosen"] != y or g["collision"] or g["stuck"]: new.append((idx, y))   # 오류 상황만 추가
        data += new
        ib.fit(data)
        print(f"    수정 {r + 1}회차: 오류 상황 {len(new)}개 추가 (누적 {len(data)}개)", flush=True)
    return ib

if __name__ == "__main__":
    NT = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    NTR = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    TEST = list(range(NT)); t0 = time.time()
    res = {"n_test": NT, "n_train": NTR, "trap_success": "ㄷ자 입구 밖으로 나오면 성공", "stages": {}}
    def show(name, e):
        print(f"  {name:28s} 복도 {e['course']['success']:5.1f}% (충돌 {e['course']['collisions']})  "
              f"ㄷ자 탈출 {e['trap']['success']:5.1f}% (충돌 {e['trap']['collisions']})", flush=True)
        for k in ("course", "trap"):
            if "events" in e[k]:
                print(f"      {'복도' if k == 'course' else 'ㄷ자'} 오류: 규칙과 불일치 {e[k]['mismatch_%']}%  "
                      f"충돌 {e[k]['collision_%']}%  반복 갇힘 {e[k]['stuck_%']}%  (장애물 대응 {e[k]['events']}번 중)")
    print("[기준] 규칙 방식")
    res["stages"]["rule"] = evaluate(lambda: RulePolicy(), TEST); show("규칙", res["stages"]["rule"])
    stages = [("v0", "v0", 4, "rule", "1) 모방: 지금 학습 모드 입력 그대로"),
              ("v1", "v1", 4, "rule", "2) 불일치 해결: 좌우 항상 구분"),
              ("v2", "v2", 6, "oracle", "3) 갇힘 해결: 촉각 뉴런 + 탈출 동작")]
    for key, enc, na, teacher, title in stages:
        print(f"[{title}] 학습 중…", flush=True)
        ib = train(enc, na, teacher, NTR)
        def mk(ib=ib):
            ib.brain = Brain(); return ImitationPolicy(ib, teacher, collect=False)
        e = evaluate(mk, TEST); res["stages"][key] = e; show(title, e)
        np.save(os.path.join(HERE, f"imitate_W_{key}.npy"), ib.W)
    json.dump(res, open(os.path.join(HERE, "imitate_rule.json"), "w"), ensure_ascii=False, indent=1)
    # 웹 시뮬레이션(public/sim.html)이 쓰는 출력 연결과 결과
    web = {"acts": [s for _, s in ACTS], "acts_ko": [k for k, _ in ACTS], "touch": TOUCH, "results": res["stages"],
           "W": {k: np.round(np.load(os.path.join(HERE, f"imitate_W_{k}.npy")), 4).tolist() for k in ("v0", "v1", "v2")}}
    json.dump(web, open(os.path.join(HERE, "..", "public", "imitate_data.json"), "w"), ensure_ascii=False, separators=(",", ":"))
    print(f"저장: imitate_rule.json, imitate_W_v0~v2.npy · {time.time() - t0:.0f}초")
