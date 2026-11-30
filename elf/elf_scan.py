from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait, StopWatch

# =============================================================
#  센서 스캔 (2026-10-31) — 실기 센서가 라인 가장자리에서 어떻게 변하는지 재기
#  로봇을 라인 위에 곧게 놓고(가운데 센서가 라인 위) 실행 → 제자리에서 천천히 오른쪽 25° → 왼쪽 25° → 가운데로
#  돌며 세 센서 값(RGB 반사광)과 엔코더 방향을 기록하고 SCAN/SD 줄로 출력 → 출력 전체를 붙여 넣기
#  (시뮬의 센서 모형을 실기에 맞추는 데 씀 — elf_edge.py가 실기에서 가장자리를 너무 쉽게 놓치는 원인 찾기)
#  배선은 elf_edge.py와 같음: 컬러센서 S1 좌 · S2 가운데 · S3 우 / 모터 A·B 좌 · C·D 우
# =============================================================
YAW_K = 220             # elf_edge.py의 YAW_ENC_K와 같게 (모터 각도 → 몸 회전)
SCAN_DEG = 25           # 좌우로 도는 각도
SCAN_POWER = 30         # 천천히 (이보다 약하면 제자리에서 안 돎 — 스키드 문턱)

ev3 = EV3Brick()


def dev(make, port, *a):
    # 장치 연결: 실패하면 최대 5초 다시 시도
    for _ in range(50):
        try:
            return make(port, *a)
        except OSError:
            wait(100)
    return make(port, *a)


LM = (dev(Motor, Port.A, Direction.COUNTERCLOCKWISE), dev(Motor, Port.B))
RM = (dev(Motor, Port.C), dev(Motor, Port.D, Direction.COUNTERCLOCKWISE))
cL = dev(ColorSensor, Port.S1)
cF = dev(ColorSensor, Port.S2)
cR = dev(ColorSensor, Port.S3)
encL, encR = LM[0], RM[0]

# 센서가 깨어날 때까지 (처음 1~3초는 0만 읽힐 수 있음)
t = StopWatch()
while int(cL.reflection()) + int(cR.reflection()) <= 4 and t.time() < 8000:
    wait(50)
wait(200)
print("SCAN 시작: 좌", int(cL.reflection()), "가운데", int(cF.reflection()), "우", int(cR.reflection()))

H, L, F, R = [], [], [], []
hp = None
a0 = encR.angle() - encL.angle()
lim = SCAN_DEG * 1000 // YAW_K
for tgt, sgn in ((-lim, 1), (lim, -1), (0, 1)):
    t = StopWatch()
    while t.time() < 4000:
        h = encR.angle() - encL.angle() - a0
        if (sgn > 0 and h <= tgt) or (sgn < 0 and h >= tgt):
            break
        for m in LM:
            m.dc(sgn * SCAN_POWER)              # sgn +1 = 오른쪽으로 제자리 회전
        for m in RM:
            m.dc(-sgn * SCAN_POWER)
        if h != hp:                             # 방향이 바뀐 때만 (센서가 옆으로 약 0.6mm 움직일 때마다)
            hp = h
            H.append(h)
            L.append(int(cL.reflection()))
            F.append(int(cF.reflection()))
            R.append(int(cR.reflection()))
for m in LM + RM:
    m.brake()

# 출력: 기록마다 [방향(우−좌 모터 각도)+32768 2바이트, 좌, 가운데, 우] 16진수
print("SCAN,%d,%d" % (YAW_K, len(H)))
hx = "0123456789abcdef"
s = ""
for i in range(len(H)):
    v = H[i] + 32768
    for b in (v >> 8, v & 255, min(L[i], 255), min(F[i], 255), min(R[i], 255)):
        s += hx[b >> 4] + hx[b & 15]
    if len(s) >= 200:
        print("SD," + s)
        s = ""
        wait(30)
if s:
    print("SD," + s)
print("SCAN 끝")
