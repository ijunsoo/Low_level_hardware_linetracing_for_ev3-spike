from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait, StopWatch

# =============================================================
#  ev3_motor_check: 모터 4개 점검 (EV3 · Pybricks v4, 2026-11-01)
#  ★ 로봇을 들어 바퀴가 바닥에 안 닿게 한 채 실행 (바퀴가 돎) ★
#  재는 것
#   [1] 배터리 전압 (쉴 때 · 네 모터를 돌릴 때)
#   [2] 모터마다 혼자: 듀티 +40 · −40 · +80에서 실제 속도(°/s), 방향, 고르게 도는지(40ms마다 속도 흔들림)
#   [3] 네 모터 함께 +40 · +80: 좌우 쪽 속도 차
#  방향은 elf_best와 같게 (A 역방향 · B 정방향 = 왼쪽, C 정방향 · D 역방향 = 오른쪽) → 듀티 + = 로봇 전진
#  정상이면: 같은 듀티에서 네 모터 속도가 서로 약 10% 안, 방향 모두 +, 흔들림 작음
#  출력 전체를 그대로 붙여 주면 PC에서 봄 (맨 끝 '판정' 줄에 요약)
# =============================================================

ev3 = EV3Brick()
PORTS = (("A", Port.A, Direction.COUNTERCLOCKWISE, "좌"), ("B", Port.B, Direction.CLOCKWISE, "좌"),
         ("C", Port.C, Direction.CLOCKWISE, "우"), ("D", Port.D, Direction.COUNTERCLOCKWISE, "우"))
DUTIES = (40, -40, 80)
SPIN_MS = 400           # 듀티를 준 뒤 속도가 자리 잡을 때까지
MEAS_MS = 600           # 그다음 이만큼 동안 40ms마다 각도를 읽어 속도를 잼
SAMPLE_MS = 40
SLOW = 0.85             # 같은 듀티의 네 모터 평균보다 이 배 밑이면 '느림'
JERK = 0.15             # 40ms 속도들의 흔들림(표준편차 ÷ 평균)이 이보다 크면 '고르지 않음' (기어 걸림·축 마찰)
FREE_MIN = 150          # 듀티 +40 혼자 속도가 모두 이보다 느리면 바퀴가 바닥에 닿아 있었던 것 (들어서 다시)


def show(*a):
    try:
        ev3.screen.print(*a)
    except Exception:
        pass


def volt():
    try:
        return ev3.battery.voltage()
    except Exception:
        return -1


def measure(ms):
    # 돌고 있는 모터들의 [평균 속도 °/s, 흔들림] — SAMPLE_MS마다 각도를 읽음
    a0 = [m.angle() if m else 0 for m in M]
    prev = list(a0)
    sp = [[] for _ in M]
    t = StopWatch()
    last = 0
    while t.time() < ms:
        wait(SAMPLE_MS)
        now = t.time()
        for i, m in enumerate(M):
            if m:
                a = m.angle()
                sp[i].append((a - prev[i]) * 1000 / max(1, now - last))
                prev[i] = a
        last = now
    out = []
    for i, m in enumerate(M):
        if not m or not sp[i]:
            out.append(None)
            continue
        v = (prev[i] - a0[i]) * 1000 / max(1, last)
        mean = sum(sp[i]) / len(sp[i])
        var = sum((x - mean) ** 2 for x in sp[i]) / len(sp[i])
        out.append((v, (var ** 0.5) / abs(mean) if abs(mean) > 20 else 0.0))
    return out


def stop_all():
    for m in M:
        if m:
            m.brake()
    wait(300)


# ---- 연결 ---- #
M = []
for name, port, dr, side in PORTS:
    try:
        M.append(Motor(port, dr))
    except OSError:
        M.append(None)
        print("모터", name, "연결 안 됨 (포트·케이블 확인)")
print("MCHK,v1")
print("배터리 쉴 때 %d mV" % volt())

show("MOTOR CHECK", "LIFT ROBOT!")
for k in (3, 2, 1):
    show(k)
    try:
        ev3.speaker.beep()
    except Exception:
        pass
    wait(700)

# ---- [2] 모터마다 혼자 ---- #
solo = {}                                   # (모터 번호, 듀티) → (속도, 흔들림)
for i, (name, port, dr, side) in enumerate(PORTS):
    if not M[i]:
        continue
    for duty in DUTIES:
        show(name, duty)
        M[i].dc(duty)
        wait(SPIN_MS)
        r = measure(MEAS_MS)[i]
        vv = volt()
        stop_all()
        solo[(i, duty)] = r
        print("혼자 %s(%s) 듀티 %+d: 속도 %+5d °/s · 흔들림 %3d%% · 배터리 %d mV" % (
            name, side, duty, int(r[0]), int(r[1] * 100), vv))

# ---- [3] 네 모터 함께 ---- #
both = {}
for duty in (40, 80):
    show("ALL", duty)
    for m in M:
        if m:
            m.dc(duty)
    wait(SPIN_MS)
    r = measure(MEAS_MS)
    vv = volt()
    stop_all()
    both[duty] = r
    print("함께 듀티 %+d: " % duty + " · ".join(
        "%s %+5d" % (PORTS[i][0], int(r[i][0])) if r[i] else "%s 없음" % PORTS[i][0] for i in range(4))
        + " °/s · 배터리 %d mV" % vv)

# ---- 판정 ---- #
bad = []
v40 = [abs(solo[(i, 40)][0]) for i in range(4) if (i, 40) in solo]
if v40 and max(v40) < FREE_MIN:
    print("판정: 바퀴가 바닥에 닿아 있었던 것 같음 (혼자 듀티 +40이 모두 %d°/s 밑) — 로봇을 들어서 다시 실행" % FREE_MIN)
    show("LIFT & RETRY")
    raise SystemExit
for duty in DUTIES:
    vs = [(i, solo[(i, duty)][0]) for i in range(4) if (i, duty) in solo]
    if not vs:
        continue
    mean = sum(abs(v) for i, v in vs) / len(vs)
    for i, v in vs:
        name = PORTS[i][0]
        if v * duty <= 0 or abs(v) < 30:
            bad.append("%s 듀티 %+d에서 %s" % (name, duty, "안 돎" if abs(v) < 30 else "거꾸로 돎"))
        elif abs(v) < SLOW * mean:
            bad.append("%s 듀티 %+d에서 느림 (평균의 %d%%)" % (name, duty, int(100 * abs(v) / mean)))
        if solo[(i, duty)][1] > JERK:
            bad.append("%s 듀티 %+d에서 고르지 않게 돎 (흔들림 %d%%)" % (name, duty, int(100 * solo[(i, duty)][1])))
for duty, r in both.items():
    L = [r[i][0] for i in (0, 1) if r[i]]
    R = [r[i][0] for i in (2, 3) if r[i]]
    if L and R:
        l, rr = sum(L) / len(L), sum(R) / len(R)
        if abs(l - rr) > 0.1 * max(abs(l), abs(rr)):
            bad.append("함께 듀티 %+d에서 좌 %d · 우 %d °/s (%s쪽이 느림)" % (duty, int(l), int(rr), "좌" if abs(l) < abs(rr) else "우"))
print("판정:", "이상 없음" if not bad else " / ".join(bad))
show("DONE")
