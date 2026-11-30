from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Color
from pybricks.tools import wait, StopWatch
try:
    from umath import sin, cos, atan2, sqrt, exp, pi
except ImportError:
    from math import sin, cos, atan2, sqrt, exp, pi
try:
    from pybricks.iodevices import LUMPDevice   # 센서 모드를 직접 골라 읽음 (빨간 불 반사광)
except ImportError:
    LUMPDevice = None

# =============================================================
#  Robotex Line Following Enhanced — EV3 · elf_pro (2026-10-31, 새로 설계한 실험판) · Pybricks v4
#  ※ 실험판 — 대회·연습 주행용은 elf_best.py. 시뮬(바퀴 미끄러짐 포함)에서 곧은 라인 흔들림은 8~14°/m로 elf_merge 계열
#    (26~49°/m)보다 훨씬 적지만, Y자 갈림길에서 오른쪽 갈래로 못 가고(라인 하나로 보는 추정이 갈라지는 검정 덩어리를
#    따라가지 못함) ㄷ자의 연달은 코너도 아직 자주 틀려서 전체 진행은 1~1.5m로 elf_merge3(5m)보다 짧음
#  배선·장치·스윕 보정은 elf_merge와 같음
#
#  왜 새로 짰나: 지금까지 코드는 "센서 값 → 조향" 규칙을 덧붙여 와서, 가운데 센서가 라인 안(값이 안 변하는 곳)에
#  있으면 아무것도 모르다가 가장자리에 닿으면 세게 꺾어 좌우로 출렁였다. 이 코드는 논문·대회 로봇에서 쓰는 방식대로
#  ① 라인이 로봇에 대해 어디에 어떤 방향으로 있는지를 "추정"하고 ② 그 추정에 맞춰 조향한다.
#
#  ① 라인 추정 (관측기, 엔코더 주행거리 + 센서) — 상태 3개:
#     ys = 가운데 센서가 라인 중심에서 왼쪽으로 떨어진 거리(mm), th = 로봇 방향 − 라인 방향(왼쪽 +, rad),
#     xs = 라인을 따라 센서가 온 거리(mm). 매 루프 엔코더로 움직인 만큼 먼저 옮기고(예측: 곧은 라인이면 정확),
#     센서 3개 값으로 고친다(보정). 센서 모양(가우스 σ 3.9mm, 실기 스캔)으로 값 → 거리 표를 만들어 쓰므로
#     가운데 센서가 가장자리에 있을 때는 1mm 단위로 정확하고, 라인 한가운데(값이 안 변함)에서는 엔코더 예측으로 곧게 감
#     → 가운데에서 갈팡질팡하지 않음. 끊긴 선·장애물을 돌아가는 동안에도 라인이 어디 있는지 엔코더로 계속 앎
#  ② 조향 = 앞 센서점 피드백 선형화 (센서가 바퀴축 앞 L=164mm에 있는 로봇의 표준 해법, De Luca 등):
#     센서점이 라인 방향으로 vs, 옆으로 ws = −k·(ys − 목표)로 움직이게 하는 전진·회전을 바로 풂
#       v = vs·cos th + ws·sin th,   ω = (ws·cos th − vs·sin th) / L,   k = vs / E_MM (속도에 비례 → 같은 길)
#     → 센서는 E_MM 거리 안에 라인으로 오고, 몸은 L 거리 안에 라인과 나란해짐 (th가 저절로 0으로).
#     로봇 방향(th)을 직접 쓰므로 미분으로 흉내 내던 감쇠가 필요 없고, 몸이 90°로 꺾여 있어도 풀림
#     (그땐 v ≈ 0, 제자리에서 돌며 센서가 새 라인을 따라 미끄러짐 = 코너 회전이 따로 필요 없음)
#  ③ 회전 명령 → 좌우 파워 차: 4바퀴 스키드 문턱(실기 좌우 파워 차 약 25)을 부드럽게 보태서(DB) 작은 조향도 실제로
#     돌게 하고, 엔코더 회전속도와의 차이를 조금 더함(KW). 파워가 100을 넘으면 회전을 지키고 전진을 줄임
#  ④ 속도: 곧고 잘 맞을 때 V_MAX, 비스듬하거나 옆 센서에 무언가 보이면(코너·표시 예고) 줄이고, 코너는 미리 감속
#  ⑤ 라인이 끝남(세 센서 흰색, 끝나기 직전 센서가 라인 가운데 근처):
#     · 직전에 한쪽 옆 센서가 꺾인 선을 봄 → 코너: 라인 좌표를 "그 꺾인 선 위치 P를 지나 ±90°인 새 라인"으로
#       바꾸기만 하면 ②가 알아서 제자리에서 돌며(센서는 새 라인을 따라 미끄러짐) 몸을 폄. 60°·30°면 센서 보정이
#       방향을 고침(코너 직후 BOOST_MM 동안 관측기를 빠르게). 새 라인을 이미 추정하므로 코너 바로 뒤가
#       끊겨 있어도(오른쪽 아래 코너, 왼쪽 점선) 그대로 감
#     · 옆에 아무것도 없었음 → 끊긴 선: 추정한 라인을 GAP_MAX mm까지 그대로 따라감
#     · 라인이 옆으로 빠져나감(직전 센서가 가장자리) → 추정한 라인 쪽으로 돌아옴, 오래 못 찾으면 찾기(제자리 좌우)
#  ⑥ 갈림길 표시(15×30mm, 선 옆 15mm): 옆 센서에만 18~50mm 검정 → MARK_KEEP mm 동안 그쪽 가장자리를 따라감
#     (가운데 센서를 그쪽 가장자리 EDGE_OFF mm에) → 갈림·합류에서 그쪽 갈래로. 양쪽 표시(60mm) = 속도 제한 → V_ZONE
#     교차로(세 센서 모두 검정)·한쪽 직각 갈래(짧은 검정)·굵은 선은 무시하고 곧게
#  ⑦ 장애물: 초음파가 US_MM 안을 US_N번 연속 보면 라인 좌표에 "옆으로 AV_A mm 비켜 가는 가상 경로"를 만들어
#     같은 조향으로 따라감(옆으로 돌아 장애물을 지나 라인으로 돌아옴). 라인 위치를 계속 알고 있어 정확히 복귀
#  ⑧ 블랙박스(정지 직전 2초, 10바이트)와 사건 기록(코너·표시·끊김·장애물이 몇 mm에서 있었나)을 출력 → 실기 진단
#  값은 실기에 맞춘 시뮬(루프·스키드 문턱·센서 모양·몸체 미끄러짐·장애물)과 무작위 월드로 맞춘 것 — 실기에서는 다를 수 있음
#
#  사용법: elf_merge와 같음 (로봇을 라인 위에 곧게 놓고 실행 → 센서 확인 → 제자리 좌우 스윕 보정 → 출발)
#   AUTO_STOP=True면 라인을 끝내 못 찾을 때 스스로 멈추고 블랙박스·사건 기록을 출력 (python3 sim/bb_parse.py 로그.txt)
#  배선: 컬러센서 S1 좌 · S2 가운데 · S3 우 (일렬 24.2mm 간격, 바퀴축 앞 16.4cm) / 초음파 S4 / 모터 A·B 좌 · C·D 우
# =============================================================

# ======= 고급 설정 (보통은 그대로. 바꿀 값은 맨 아래 한 줄) ======= #
RED_LIGHT = False       # 센서 빛: False = RGB 반사광(기본) / True = 빨간 불 반사광 → 아래 세 줄을 씀
VALUE_RED = [87, 17, 121, 21, 121, 19]
RAW_MODE = True
VALUE0 = [22, 2, 22, 2, 37, 4]
AUTO_CAL = True         # 출발 자세(가운데 = 라인, 좌우 = 흰 바닥)에서 흰색을 다시 재서 VALUE 보정
SWEEP_CAL = True        # 출발 전 제자리 좌우 스윕으로 세 센서의 흰·검을 직접 잼 (실기에서 확인된 방식)
SWEEP_DEG = 20
SWEEP_POWER = 35
SWEEP_MIN = 8
LOG_MS = 4              # 블랙박스 기록 간격 (ms)
LOG_N = 500             # 블랙박스 기록 수 (2초)
EV_N = 80               # 사건 기록 수
# ---- 로봇·센서 모양 ---- #
WHEEL_MM = 81.6
L_MM = 164.0            # 센서 줄이 바퀴축 앞에 있는 거리
SP = 24.2               # 센서 간격
LINE_W = 15.0           # 라인 굵기
SIGMA = 3.9             # 센서 발자국 (가우스 σ, 실기 스캔 2026-10-31)
US_FWD = 150.0          # 초음파 센서가 바퀴축 앞에 있는 거리 (대략)
V_SLOPE = 8.89          # 평지 속도(mm/s) = V_SLOPE × (파워 − DC0)  (실측: 50 → 359, 70 → 536 mm/s)
DC0 = 9.6
B_EFF = 185.0           # 회전에 쓰는 실제 윤거(mm) = 바퀴 1도 거리 × 1000 ÷ (YAW_ENC_K × π/180)  (윤거 176 + 미끄러짐 5%)
# ---- 센서 판정 (정규화 어둠 0 = 흰 ~ 100 = 라인 한가운데) ---- #
D_IN = 93               # 이보다 어두우면 센서가 라인 안 (어디쯤인지는 모름)
D_OUT = 7               # 이보다 밝으면 센서 밑에 라인 없음
D_X = 30                # 옆 센서: 라인으로 설명이 안 되는 어둠이 이보다 크면 '옆에 무언가'(코너·표시·갈래) 시작
D_XOFF = 15             #  … 이보다 작아지면 끝
# ---- 관측기 ---- #
L1 = 0.08               # 센서로 ys를 고치는 비율 (주행 1mm당) — 관측기 거리 상수 2/L1 = 25mm
L2 = 0.0016             # 센서로 th를 고치는 비율 (rad / mm 오차 / mm 주행) = 1/25²  (임계 감쇠)
KY_MIN = 0.12           # 제자리 회전 중에도 ys는 매 루프 이만큼은 고침
GATE = 14.0             # 예측과 이보다 많이 다르면 1/4만 믿음
BOOST_MM = 70           # 코너 회전·끊긴 선 뒤 이 거리(mm) 동안은 관측기를 빠르게 (방향을 새로 잡는 중)
INC_MM = 25.0           # 보정이 예측과 계속 어긋나는지 보는 거리 (mm) …
INC_ON = 9.0            #  … 그 평균 어긋남(mm)이 이보다 크면 추정이 틀린 것 → 센서를 그대로 믿고 다시 잡음
GATE_SIDE = 9.0         # 가운데가 흰색일 때(옆 센서로만 잼) 예측과 이보다 다르면 안 믿음 (코너의 꺾인 선을 라인으로 착각하지 않게)
# ---- 조향 ---- #
E_MM = 70.0             # 센서가 라인으로 오는 거리 (k = v / E_MM)
K_MAX = 6.0             # k 최대 (1/s) — 빠를 때 너무 세지 않게
W_MAX = 320.0           # 회전 명령 최대 (°/s)
DB = 22.0               # 스키드 문턱 보정 (좌우 파워 차) — 덜덜 떨면 ↓, 직선에서 천천히 흘러가면 ↑
DB_W = 25.0             #  회전 명령이 이 °/s보다 작으면 보정도 비율만큼 (0 근처에서 좌우로 튀지 않게)
KW = 12.0               # (회전 명령 − 엔코더 회전속도) rad/s당 더할 바퀴 속도 차의 절반 (mm/s)
VZ = 25.0               # 모터 문턱(DC0) 보정을 이 바퀴 속도(mm/s) 안에서는 비율만큼 (멈춤 근처에서 튀지 않게)
# ---- 속도 (mm/s) ---- #
V_SLOW_TH = 1.4         # |th|(rad) × 이 값만큼 속도 비율을 줄임
V_SLOW_E = 0.02         # |ys − 목표|(mm) × 이 값만큼 줄임
V_FEAT = 330            # 옆 센서에 무언가 보이면 FEAT_MM 동안 이 속도 이하
FEAT_MM = 120
A_UP = 1600             # 가속 한도 (mm/s²)
K_BRK = 0.08            # 실제 속도가 목표보다 1 mm/s 빠를 때마다 줄일 파워 (감속)
V_GAP = 300             # 끊긴 선
V_DRIFT = 260           # 옆으로 빠진 라인으로 돌아올 때
BRK_P = 60              # 감속할 때 거꾸로 걸 수 있는 파워 한도
V_TURN = 300            # 코너: 센서가 새 라인을 따라 미끄러지는 속도 (몸은 그동안 돌아서 펴짐)
CORNER_MM = 140         # 코너로 바꾼 뒤 이 거리(mm) 동안은 코너 처리 (빠른 관측기·V_TURN)
CORNER_ARM = 35         #  … 그중 처음 이 거리(mm)는 라인 끝 판정·옆 센서 구간을 안 봄 (옛 라인 끝자락)
W_SRCH = 160            # 찾기 회전 속도 (°/s)
K_FLOOR = 150           # 조향 세기 계산에 쓰는 최소 속도 (mm/s)
V_ZONE = 330            # 속도 제한 구역 (0.5 m/s 이하)
# ---- 사건 ---- #
END_Y = 8.0             # 가운데 센서가 흰색이 될 때 |ys|가 이보다 작으면 '라인이 끝남'(코너·끊김), 크면 '옆으로 빠짐'
END_Y2 = 22.0           #  … 이보다 작고 옆 센서가 막 짧은 검정(꺾인 선)을 봤으면 그래도 코너 (돌던 중 다음 코너, ㄷ자)
PERP_MAX = 40           # 옆 센서의 짧은 검정 = 이 길이(mm)보다 짧음 (나란한 선은 길게 보임)
PEND_MM = 30            # 라인이 끝났는데 옆에 아무것도 없으면 이만큼 더 가며 봄 → 그래도 없으면 끊긴 선
V_PEND = 160            #  그동안 속도
CORNER_WIN = 45         # 라인이 끝나기 전 이 거리(mm) 안에 옆 센서가 무언가 봤으면 코너
GAP_MAX = 190           # 끊긴 선: 이 거리(mm)까지 추정한 라인을 따라감
DRIFT_MAX = 150         # 옆으로 빠진 라인: 이 거리(mm) 안에 못 찾으면 찾기
MARK_MIN = 18           # 표시: 옆 센서에만 이 길이(mm) 이상 …
MARK_MAX = 50           #  … 이하 검정 (갈림길 표시 30mm)
MARK_KEEP = 330         # 표시를 본 뒤 이 거리(mm) 동안 그쪽 가장자리를 따라감
EDGE_OFF = 6.0          # 그때 가운데 센서를 라인 중심에서 이만큼(mm) 그쪽으로
BIAS = 5.0              # 평소에도 가운데 센서를 라인 중심에서 오른쪽으로 이만큼(mm): 가운데 센서 값이 늘 가장자리 쪽에서 변해
                        #  라인이 어느 쪽인지 헷갈리지 않고(라인 한가운데는 값이 안 변해 좌우를 모름), 오른쪽 표시는 확실히,
                        #  왼쪽 표시도 보임 (조사: 가운데 3.5mm 안쪽이면 오른쪽 0.92 · 왼쪽 0.28)
B_SIDE = 150            # 좌우가 헷갈릴 때 목표 쪽(평소 오른쪽)으로 기우는 정도
ZONE_MIN = 40           # 양쪽 옆 센서가 함께 이 길이(mm) 넘게 검정 = 속도 제한 표시 (60mm)
SEARCH_DEG = 100        # 찾기: 추정한 라인 쪽으로 이 각도까지 돌고, 반대로도
# ---- 장애물 ---- #
US_MS = 25              # 초음파 읽는 간격
US_MM = 330             # 이보다 가까우면 장애물 후보
US_N = 2                # 연속 이만큼 보면 피함
AV_SIDE = 1             # 비켜 갈 쪽 (1 = 왼쪽, −1 = 오른쪽)
AV_A = 250.0            # 센서를 라인에서 이만큼(mm) 옆으로
AV_UP = 230.0           # 옆으로 나가는 거리 (라인 방향, mm)
AV_LEN = 330.0          # 장애물 앞면부터 옆으로 나가 있는 거리
AV_DN = 300.0           # 라인으로 돌아오는 거리
V_AV = 280              # 피하는 동안 속도
# ---- 산·시소 (elf_base 그대로) ---- #
UP_ON = 0.7
UP_CRUISE_MS = 50
UP_ON_MS = 400
UP_STALL = 0.3
UP_STALL_MS = 150
UP_OFF = 0.85
UP_OFF_MS = 200
K_BOOST = 0.15
DOWN_MM = 600
DOWN_SPEED = 0.9
K_DOWN = 0.5
DOWN_BRAKE = 20
OFF_STOP_MS = 2500      # AUTO_STOP: 세 센서가 모두 흰색으로 이만큼 지속되면 멈춤
DARK_STOP_MS = 600      #            모두 검정
GRAY_STOP_MS = 800      #            모두 회색 (매트 밖·들어 올림)

# ============================= 장치 설정 ============================= #
ev3 = EV3Brick()


def show(*a):
    try:
        ev3.screen.print(*a)
    except Exception:
        pass


show("START")


def dev(make, port, *a):
    for _ in range(50):
        try:
            return make(port, *a)
        except OSError:
            show("PORT WAIT")
            wait(100)
    return make(port, *a)


LM = (dev(Motor, Port.A, Direction.COUNTERCLOCKWISE), dev(Motor, Port.B))   # 좌 모터 2개
RM = (dev(Motor, Port.C), dev(Motor, Port.D, Direction.COUNTERCLOCKWISE))   # 우 모터 2개
RED = RED_LIGHT and LUMPDevice is not None
if RED:
    cL = dev(LUMPDevice, Port.S1)
    cF = dev(LUMPDevice, Port.S2)
    cR = dev(LUMPDevice, Port.S3)
else:
    cL = dev(ColorSensor, Port.S1)
    cF = dev(ColorSensor, Port.S2)
    cR = dev(ColorSensor, Port.S3)
ul = dev(UltrasonicSensor, Port.S4)
encL, encR = LM[0], RM[0]
MM_PER_DEG = 3.1416 * WHEEL_MM / 360
YAW_K = 220             # 맨 아래 YAW_ENC_K로 바뀜
DEG = pi / 180


# ---- 센서 모양 표: 라인 중심에서 거리 x(mm)의 센서가 읽는 어둠 DN, 그 반대(어둠 → 거리) RI ---- #
def _phi(z):
    # 표준 정규분포 누적 (Abramowitz–Stegun 26.2.17, 오차 < 1e-7)
    a = z if z >= 0 else -z
    t = 1.0 / (1.0 + 0.2316419 * a)
    p = 1.0 - 0.3989423 * exp(-0.5 * a * a) * t * (0.31938153 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))))
    return p if z >= 0 else 1.0 - p


def _dark(x, w):
    return _phi((x + w / 2) / SIGMA) - _phi((x - w / 2) / SIGMA)


D0 = _dark(0.0, LINE_W)
DN = [min(100.0, 100.0 * _dark(k * 0.25, LINE_W) / D0) for k in range(241)]   # 0.25mm 칸, 0~60mm
RI = [0.0] * 101                                                             # 어둠 % → 라인 중심까지 거리(mm)
for _d in range(101):
    _k = 0
    while _k < 240 and DN[_k] > _d:
        _k += 1
    RI[_d] = _k * 0.25
R_IN = RI[D_IN]         # 라인 안 판정의 거리 한계
R_OUT = RI[D_OUT]       # 라인 없음 판정의 거리 한계


def dn(x):
    # 라인 중심에서 x(mm) 떨어진 센서의 어둠 (0~100)
    if x < 0:
        x = -x
    k = int(x * 4)
    return DN[k] if k < 240 else 0.0


# ---- 산·시소: elf_base.py의 오르막·내리막 그대로 ---- #
HILL = [False, False, False, -10000.0]
HILL_T = StopWatch()
_YV = [0.0, 0.0]        # [좌, 우] 바퀴 속도 (모터 °/s)
_YA = [0, 0]            # [좌, 우] 모터 각도


def flat_speed(p):
    if p > DC0:
        return V_SLOPE * (p - DC0)
    if p < -DC0:
        return V_SLOPE * (p + DC0)
    return 0


def hills(left, right, straight):
    need_l = flat_speed(left)
    need_r = flat_speed(right)
    real_l = _YV[0] * MM_PER_DEG
    real_r = _YV[1] * MM_PER_DEG
    up = HILL[0]
    was_up = up
    straight = straight and left > 0 and right > 0
    if straight:
        if not up and real_l > need_l * UP_OFF and real_r > need_r * UP_OFF:
            HILL[1] = True
        if up:
            cond = real_l > need_l * UP_OFF and real_r > need_r * UP_OFF
        else:
            cond = real_l < need_l * UP_ON and real_r < need_r * UP_ON
        if cond and not HILL[2]:
            HILL_T.reset()
        HILL[2] = cond
        if up:
            wms = UP_OFF_MS
        elif HILL[1]:
            wms = UP_CRUISE_MS
        elif real_l < need_l * UP_STALL and real_r < need_r * UP_STALL:
            wms = UP_STALL_MS
        else:
            wms = UP_ON_MS
        if cond and HILL_T.time() >= wms:
            up = not up
            HILL[2] = False
    else:
        HILL[1] = False
        HILL[2] = False
    if up and real_l + real_r > need_l + need_r:
        up = False
    HILL[0] = up
    d = (_YA[0] + _YA[1]) * MM_PER_DEG / 2
    if was_up and not up:
        HILL[3] = d + DOWN_MM
    if up:
        if straight:
            left = min(100, left + K_BOOST * max(0, need_l - real_l))
            right = min(100, right + K_BOOST * max(0, need_r - real_r))
    elif d < HILL[3]:
        over = (real_l + real_r - (need_l + need_r) * DOWN_SPEED) / 2
        if over > 0:
            cut = K_DOWN * over
            left = max(min(left, -DOWN_BRAKE), left - cut)
            right = max(min(right, -DOWN_BRAKE), right - cut)
    return left, right


STAT = [0, 0, 0]        # [제어 횟수, 블랙박스 기록 수, 사건 수]
RUN_VAL = [None, 0]
LOG = bytearray(LOG_N * 10)   # [좌·우·가운데 생값, 파워 차+128, 파워, 상태, 엔코더 회전/8+128, 간격 ms, ys+128, th°+128]
EV = []                 # 사건 (시각 ms, 거리 mm, 종류, 값)
DBG = None              # 시뮬 진단용 (실기에서는 None)
EV_NAMES = ["corner", "gap", "drift", "search", "found", "mark", "zone", "cross", "obst", "back", "pivot", "lost", "end", "reset"]


def event(t, d, kind, val):
    if len(EV) < EV_N:
        EV.append((t, int(d), kind, int(val)))
    STAT[2] += 1


def run(VALUE, V_MAX, AUTO_STOP):
    if RED:
        rdL, rdR, rdF = cL.read, cR.read, cF.read
        md = 3 if RAW_MODE else 0
        RUN_VAL[0] = VALUE_RED if RAW_MODE else VALUE0
    else:
        md = -1
        RUN_VAL[0] = VALUE
    wL, bL, wR, bR, wF, bF = RUN_VAL[0]
    sh = 2 if md == 3 else 0
    RUN_VAL[1] = sh

    def rd3():
        if md < 0:
            return int(cL.reflection()), int(cR.reflection()), int(cF.reflection())
        if md:
            a = rdL(3)
            b = rdR(3)
            c = rdF(3)
            return abs(a[0] - a[1]), abs(b[0] - b[1]), abs(c[0] - c[1])
        return rdL(0)[0], rdR(0)[0], rdF(0)[0]

    # ---- 출발 대기: 센서가 0만 읽히는 동안은 출발하지 않음 ---- #
    print("출발 준비: 센서 확인 중")
    show("SENSOR CHECK")
    t_rdy = StopWatch()
    waited = False
    t_msg = 0
    while True:
        try:
            a, b, c = rd3()
        except OSError:
            a = b = c = 0
        if a + b > 4:
            break
        if not waited:
            ev3.light.on(Color.ORANGE)
        waited = True
        tt = t_rdy.time()
        if tt >= t_msg:
            print("센서 값 0 — 기다리는 중: 좌", a, "우", b, "가운데", c, "(케이블·포트 S1 좌·S2 가운데·S3 우 확인)")
            show("WAIT", a, b, c)
            if tt >= 1000:
                try:
                    if md < 0:
                        cL.ambient()
                        cR.ambient()
                        cF.ambient()
                    elif md:
                        rdL(0)
                        rdR(0)
                        rdF(0)
                except OSError:
                    pass
            if md > 0 and tt >= 3000:
                md = 0
                sh = 0
                RUN_VAL[0] = VALUE0
                RUN_VAL[1] = 0
                wL, bL, wR, bR, wF, bF = VALUE0
                print("raw 모드 응답 없음 → 반사광 %(모드 0)로 전환 (VALUE0)")
            t_msg += 1000
        wait(10)
    if waited:
        wait(100)
    print("센서 준비됨: 좌", a, "우", b, "가운데", c)
    show("READY", a, b, c)
    if AUTO_CAL:
        tL = tR = tF = 0
        for _ in range(20):
            a, b, c = rd3()
            tL += a
            tR += b
            tF += c
            wait(5)
        mL, mR, mF = tL // 20, tR // 20, tF // 20
        if mL - bL > 8 and mR - bR > 8 and 2 * (mL - bL) > wL - bL and 2 * (mR - bR) > wR - bR:
            if 10 * (mF - bF) > 8 * (wF - bF) and 2 * mF >= min(mL, mR):
                wF = mF
            else:
                wF = wF * (mL + mR) // (wL + wR)
            wL, wR = mL, mR
            print("자동보정 VALUE", [wL, bL, wR, bR, wF, bF])
        else:
            print("자동보정 안 함 (좌우 센서를 흰 바닥에 두고 출발할 것) — VALUE 그대로")
    side0 = -1
    if SWEEP_CAL:
        show("SWEEP")
        buf = ([], [], [])
        a0 = encR.angle() - encL.angle()
        lim = SWEEP_DEG * 1000 // YAW_K
        hmin = [0, 0]                               # 오른쪽·왼쪽으로 돌 때 가운데 센서가 가장 어두웠던 방향 (엔코더)
        for leg, (tgt, sgn) in enumerate(((-lim, 1), (lim, -1), (0, 1))):
            t_sw = StopWatch()
            vmin = 9999
            while t_sw.time() < 1500:
                h = encR.angle() - encL.angle() - a0
                if (sgn > 0 and h <= tgt) or (sgn < 0 and h >= tgt):
                    break
                for m in LM:
                    m.dc(sgn * SWEEP_POWER)
                for m in RM:
                    m.dc(-sgn * SWEEP_POWER)
                v = rd3()
                for i in range(3):
                    buf[i].append(v[i])
                if leg < 2 and v[2] < vmin:
                    vmin = v[2]
                    hmin[leg] = h
        for m in LM + RM:
            m.brake()
        wait(200)
        cal = []
        for q in buf:
            hi, lo = max(q), min(q)
            if len(q) < 10 or hi - lo < SWEEP_MIN:
                break
            mid = (hi + lo) // 2
            up = sorted([x for x in q if x > mid])
            dw = sorted([x for x in q if x <= (lo + mid) // 2])
            w = up[len(up) // 2]
            b = dw[len(dw) // 2]
            if w - b < SWEEP_MIN:
                break
            cal += [w, b]
        if len(cal) == 6:
            wL, bL, wR, bR, wF, bF = cal
            print("스윕 보정 VALUE", cal)
            # 가운데 센서가 라인에 들어오는 방향으로 천천히 돌다가, 가운데가 충분히 어두워지면 멈춤 → 어느 쪽에서
            # 들어왔는지로 센서가 라인의 어느 쪽 가장자리에 있는지 앎 (라인 한가운데는 값이 안 변해 좌우를 모름)
            hc = (hmin[0] + hmin[1]) // 2
            t_sw = StopWatch()
            while t_sw.time() < 900:
                h = encR.angle() - encL.angle() - a0
                f = rd3()[2]
                if (wF - f) * 100 >= 80 * (wF - bF):
                    break
                sgn = 1 if h > hc else -1           # +1 = 오른쪽으로 (가운데 방향을 지나치면 되돌아옴)
                side0 = -sgn                        # 왼쪽으로 돌며(sgn −1) 들어오면 센서는 라인 오른쪽(−) … 반대도
                for m in LM:
                    m.dc(sgn * SWEEP_POWER * 0.8)
                for m in RM:
                    m.dc(-sgn * SWEEP_POWER * 0.8)
            for m in LM + RM:
                m.brake()
            wait(100)
        else:
            print("스윕 보정 안 함 (센서가 라인을 못 지남) — 로봇을 라인 위에 놓고 출발할 것")
    RUN_VAL[0] = [wL, bL, wR, bR, wF, bF]

    # 생값 → 어둠(0~100) 표 (센서마다)
    def dk_table(w, b):
        g = w - b if w - b > 0 else 1
        t = []
        for r in range(256):
            x = (w - r) * 100 // g
            t.append(0 if x < 0 else (100 if x > 100 else x))
        return t
    TL = dk_table(wL >> sh, bL >> sh) if sh else dk_table(wL, bL)
    TR = dk_table(wR >> sh, bR >> sh) if sh else dk_table(wR, bR)
    TF = dk_table(wF >> sh, bF >> sh) if sh else dk_table(wF, bF)

    # ---- 상태 ---- #
    mode = 0                # 0 따라감 · 1 끊긴 선 · 2 코너(새 라인으로 막 바꿈) · 3 라인 끝(옆 확인 중) · 4 찾기 · 5 장애물 · 6 옆으로 빠짐
    xs = 0.0                # 라인 좌표: 센서가 라인을 따라 온 거리
    ys = 0.0                # 센서가 라인 중심 왼쪽으로 떨어진 거리
    th = 0.0                # 로봇 방향 − 라인 방향 (왼쪽 +)
    dist = 0.0              # 바퀴축이 간 거리 (앞뒤 합, mm)
    paL = int(encL.angle())
    paR = int(encR.angle())
    vel = 0.0               # 전진 속도 (mm/s, 엔코더)
    wenc = 0.0              # 회전 속도 (rad/s, 엔코더, 좌 +)
    vcmd = 0.0              # 센서가 라인을 따라 갈 속도 명령 (mm/s)
    nwht = 0                # 가운데 센서 흰색이 이어진 루프 수
    # 옆 센서 '무언가' 구간: [진행 중?, 시작 위치, 끝 위치(라인 방향, 그 센서 기준), 가운데 최소 어둠]
    runL = [False, 0.0, -1e9, 100, 0]
    runR = [False, 0.0, -1e9, 100, 0]
    feat_until = -1e9       # 이 dist까지 V_FEAT
    pend = 0                # 표시: 1 왼쪽 · −1 오른쪽 · 0 없음
    pend_until = -1e9
    zone = False
    m_d0 = 0.0              # 이번 모드를 시작한 dist
    corner_until = -1e9     # 코너: 이 dist까지 새 라인으로 도는 중
    acq = False             # 코너 뒤 새 라인을 가운데 센서로 잡았나
    boost = -1e9            # 이 dist까지 관측기 빠르게
    srch = 0                # 찾기 단계
    s_h0 = 0.0              # 찾기 시작 방향 (th)
    s_dir = 1               # 찾기 첫 방향
    av = [0.0, 0.0, 0.0, 0.0]   # 장애물 가상 경로 [시작 xs, 다 나간 xs, 돌아오기 시작 xs, 끝 xs]
    us_n = 0
    t_us = 0
    li = 0
    t_log = 0
    t_step = 0
    t_prev = 0
    t_allw = -1
    t_alld = -1
    t_allg = -1
    shown = 0
    pL = pR = pF = -1
    u = 0.0
    power = 0.0
    ys_ref = -BIAS
    yA = yB = 0.0           # 예측만 한 ys (끝남/빠짐 판정용)
    inc = 0.0               # 보정이 예측과 어긋난 정도 (거리 평균, mm)
    dA = 0.0
    dB = -20.0
    # 출발: 지금 센서 값으로 ys를 잡음 (가운데가 라인 위면 0)
    a, b, c0 = rd3()
    kL = TL[a >> sh]
    kR = TR[b >> sh]
    kC = TF[c0 >> sh]
    if kC >= D_IN:
        ys = 0.0
    elif kC > D_OUT:
        ys = side0 * RI[kC]                         # 스윕 끝에 라인으로 들어온 쪽 (스윕을 안 했으면 오른쪽으로 봄)
    elif kL > D_OUT:
        ys = -SP + RI[kL]
    elif kR > D_OUT:
        ys = SP - RI[kR]
    else:
        mode = 4                                    # 라인이 안 보임 → 찾기부터
    sw = StopWatch()

    while True:
        # ---- 센서 ---- #
        if md < 0:
            rL = int(cL.reflection())
            rR = int(cR.reflection())
            rF = int(cF.reflection())
        elif md:
            a = rdL(3)
            rL = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
            a = rdR(3)
            rR = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
            a = rdF(3)
            rF = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
        else:
            rL = rdL(0)[0]
            rR = rdR(0)[0]
            rF = rdF(0)[0]
        now = sw.time()
        if rL == pL and rR == pR and rF == pF and now - t_step < 2:
            continue
        pL, pR, pF = rL, rR, rF
        STAT[0] += 1
        t_step = now
        dtm = now - t_prev
        if dtm < 1:
            dtm = 1
        t_prev = now

        # ---- 엔코더 주행거리 ---- #
        aL = int(encL.angle())
        aR = int(encR.angle())
        dA = aL - paL
        dB = aR - paR
        paL, paR = aL, aR
        _YA[0] = aL
        _YA[1] = aR
        _YV[0] += (dA * 1000 / dtm - _YV[0]) * 0.2
        _YV[1] += (dB * 1000 / dtm - _YV[1]) * 0.2
        ds = (dA + dB) * MM_PER_DEG * 0.5
        dpsi = (dB - dA) * YAW_K * DEG / 1000
        dist += ds if ds > 0 else -ds
        vel += (ds * 1000 / dtm - vel) * 0.15
        wenc += (dpsi * 1000 / dtm - wenc) * 0.25

        # ---- 예측: 곧은 라인 위에서 로봇이 움직인 만큼 (센서점의 움직임) ---- #
        thm = th + dpsi * 0.5
        cm = cos(thm)
        sm = sin(thm)
        xs += ds * cm - L_MM * dpsi * sm
        dyp = ds * sm + L_MM * dpsi * cm            # 이번 루프 예측 옆 이동
        ys += dyp
        # 센서 보정 없이 예측만 한 ys 두 개(40mm마다 번갈아 새로 시작): 라인이 끝나면 센서 값이 옅어지는 걸 보정이
        # '옆으로 빠짐'처럼 따라가 버리므로, 끝남/빠짐 판정은 20~40mm 전부터 예측만 한 값으로 함
        yA += dyp
        yB += dyp
        if dist - dA >= 40:
            yA = ys
            dA = dist
        if dist - dB >= 40:
            yB = ys
            dB = dist
        th += dpsi
        if th > pi:
            th -= 2 * pi
        elif th < -pi:
            th += 2 * pi
        c = cos(th)
        s = sin(th)
        yq = ys + dyp * 40 / dtm                    # 40ms 뒤 예측 (라인을 가로지르는 중이면 어느 쪽으로 나갈지)
        spc = SP * c                                # 옆 센서가 라인에 수직으로 떨어진 거리 (몸이 비스듬하면 줄어듦)
        side_ok = c > 0.5                           # 몸이 60° 넘게 비스듬하면 옆 센서로는 거리를 안 잼

        kL = TL[rL >> sh]
        kR = TR[rR >> sh]
        kC = TF[rF >> sh]
        allw = kL <= D_OUT and kC <= D_OUT and kR <= D_OUT

        # ---- 보정 값: 센서 → 센서가 라인에서 떨어진 거리 ym (q 2 = 정확, 1 = 범위 lo~hi, 0 = 모름, −1 = 라인 없음) ---- #
        q = 0
        ym = 0.0
        lo = hi = 0.0
        cross = False
        if allw:
            q = -1
        elif kC >= D_IN:
            if kL >= 60 and kR >= 60:
                cross = True                        # 교차로·굵은 덩어리: 곧게
            else:
                q = 1
                lo = -R_IN
                hi = R_IN
        elif kC > D_OUT:
            r = RI[kC]
            if kC < 62 and kL <= D_OUT and kR <= D_OUT and -4.0 < ys < 4.0:
                q = 1                               # 얇은 선(5mm): 가운데가 반쯤만 어두움 → 라인 위로 봄
                lo = -4.0
                hi = 4.0
            elif c > 0.87:
                # +r(센서가 라인 왼쪽)인지 −r(오른쪽)인지: 예측에 가까운 쪽 + 옆 센서가 '예상보다 밝은' 쪽은 아님
                # (표시·다른 선은 어둠을 더할 뿐이라 더 어두운 건 증거가 약함. 몸이 30° 넘게 비스듬하면 옆 센서는 안 씀)
                eL = dn(r + spc) - kL
                eR = dn(r - spc) - kR
                fP = (eL if eL > 0 else 0) ** 2 + (eR if eR > 0 else 0) ** 2 + 0.6 * (yq - r) ** 2 + (B_SIDE if ys_ref < 0 else 0)
                eL = dn(r - spc) - kL
                eR = dn(r + spc) - kR
                fM = (eL if eL > 0 else 0) ** 2 + (eR if eR > 0 else 0) ** 2 + 0.6 * (yq + r) ** 2 + (B_SIDE if ys_ref > 0 else 0)
                ym = r if fP <= fM else -r
                q = 2
            else:
                ym = r if yq + (0.5 if ys_ref >= 0 else -0.5) >= 0 else -r
                q = 2
        elif side_ok:
            if kL > D_OUT and kR > D_OUT:
                q = 0
            elif kL > D_OUT:                        # 왼쪽 센서 밑에 라인 → 센서는 라인 오른쪽 (ys = −spc ± r)
                r = RI[kL]
                a = -spc + r
                b = -spc - r
                if a > -R_OUT:
                    ym = b
                elif (a - ys) ** 2 <= (b - ys) ** 2:
                    ym = a
                else:
                    ym = b
                q = 2 if kL < D_IN else 1
                lo = hi = ym
            else:
                r = RI[kR]
                a = spc - r
                b = spc + r
                if a < R_OUT:
                    ym = b
                elif (a - ys) ** 2 <= (b - ys) ** 2:
                    ym = a
                else:
                    ym = b
                q = 2 if kR < D_IN else 1
                lo = hi = ym

        # ---- 모드에 따라 보정을 쓸지 ---- #
        use = mode == 0 or mode == 2
        if (mode == 1 or mode == 6 or mode == 4) and q >= 1 and (kC > 25 or kL > 25 or kR > 25):
            # 끊긴 선·옆으로 빠짐·찾기: 예측 가까이에서 라인을 다시 보면 따라감 (찾기는 어디서든)
            yy = ym if q == 2 else (lo if ys < lo else (hi if ys > hi else ys))
            if (mode == 4 and kC > 40) or (mode != 4 and -30.0 < yy - ys < 30.0):
                if mode == 4:
                    ys = yy
                use = True
                event(now, dist, 4, mode)
                if mode != 6:
                    boost = dist + BOOST_MM
                mode = 0
                nwht = -2
                yA = yB = yy
                dA = dist
                dB = dist - 20
                if shown != 1:
                    ev3.light.on(Color.GREEN)
                    shown = 1
        if mode == 5 and q >= 1 and xs > av[2] and -40.0 < ys < 40.0:
            use = True                              # 장애물에서 돌아오는 중 라인을 만남
        if use and q >= 1:
            if q == 2:
                nu = ym - ys
            elif ys < lo:
                nu = lo - ys
            elif ys > hi:
                nu = hi - ys
            else:
                nu = 0.0
            an = nu if nu > 0 else -nu
            fi = (ds if ds > 0 else -ds) / INC_MM
            inc += (an - inc) * (fi if fi < 0.3 else 0.3)
            if inc > INC_ON and mode == 0:
                boost = dist + BOOST_MM             # 계속 어긋남 → 추정이 틀렸음: 센서를 믿고 빠르게 다시 맞춤
                inc = 0.0
                ys += nu
                yA = yB = ys
                event(now, dist, 13, ys)
                nu = 0.0
            elif kC <= D_OUT and (nu > GATE_SIDE or nu < -GATE_SIDE) and dist > boost:
                nu = 0.0                            # 옆 센서만 보는데 예측과 크게 다름 → 코너의 꺾인 선 등 (라인 아님)
            bst = dist < boost
            g = L1 * (ds if ds > 0 else -ds) * (1.5 if bst else 1)
            g = KY_MIN if g < KY_MIN else (0.6 if g > 0.6 else g)
            if (nu > GATE or nu < -GATE) and not bst:
                g *= 0.25
            ys += g * nu
            # 방향 고침: 옆 오차는 '센서가 라인 방향으로 간 거리'만큼 방향 오차가 쌓인 것 (제자리 회전 중이면 그만큼만)
            dth = L2 * nu * (ds * c - L_MM * dpsi * s) * (2 if bst else 1)
            th += 0.008 if dth > 0.008 else (-0.008 if dth < -0.008 else dth)
            if mode == 5:
                event(now, dist, 9, ys)
                mode = 0

        # ---- 옆 센서: 라인으로 설명이 안 되는 어둠 (코너·표시·갈래·교차로) ---- #
        if (q >= 1 or cross) and side_ok:
            xL = kL - dn(ys + spc)
            xR = kR - dn(ys - spc)
        else:
            xL = xR = 0.0
        if mode == 2 and not acq and kC >= 50 and q >= 1 and -12.0 < ys < 12.0:
            acq = True                              # 코너 뒤 새 라인을 가운데 센서로 잡음
        armed = mode == 0 or (mode == 2 and acq and dist - m_d0 > CORNER_ARM)
        if armed:
            for side in (1, -1):
                rn = runL if side == 1 else runR
                x = xL if side == 1 else xR
                xp = xs - side * SP * s             # 그 옆 센서의 라인 방향 위치 (몸이 비스듬하면 가운데와 다름)
                if not rn[0]:
                    if x > D_X:
                        rn[0] = True
                        rn[1] = xp
                        rn[2] = xp
                        rn[3] = kC
                        rn[4] = kC                  # 시작할 때 가운데 어둠 (꺾인 선이면 가운데는 아직 라인 위)
                        feat_until = dist + FEAT_MM
                else:
                    if x > D_XOFF:
                        rn[2] = xp
                        if kC < rn[3]:
                            rn[3] = kC
                    else:
                        rn[0] = False
                        ln = rn[2] - rn[1]
                        other = runR if side == 1 else runL
                        both = other[0] or other[2] > rn[1]
                        if both and ln >= ZONE_MIN and rn[3] >= 40 and not zone:
                            zone = True
                            event(now, dist, 6, ln)
                        elif not both and MARK_MIN <= ln <= MARK_MAX and rn[3] >= 40 and not cross and mode == 0:
                            pend = side
                            pend_until = dist + MARK_KEEP
                            event(now, dist, 5, side * ln)
            if runL[0] and runR[0] and xs - runL[1] > ZONE_MIN * 0.6 and xs - runR[1] > ZONE_MIN * 0.6 and kC >= 40:
                feat_until = dist + FEAT_MM         # 양쪽이 함께 길게 검정 = 속도 제한 표시일 수 있음 → 미리 줄임

        # ---- 라인이 끝남 / 옆으로 빠짐 ---- #
        if kC <= D_OUT:
            nwht += 1
        else:
            nwht = 0
        ay = yA if dist - dA > dist - dB else yB    # 더 오래전에 시작한 쪽 (20~40mm 예측만)
        ay = ay if ay > 0 else -ay
        cside = 0
        if armed and nwht >= 2:
            okL = (runL[0] or xs - runL[2] < CORNER_WIN) and runL[2] - runL[1] < PERP_MAX and runL[4] >= 50
            okR = (runR[0] or xs - runR[2] < CORNER_WIN) and runR[2] - runR[1] < PERP_MAX and runR[4] >= 50
            if (okL or okR) and ay < END_Y2:
                # 라인이 끝났고 직전에 옆 센서가 꺾인 선(짧은 검정)을 봄 → 그쪽 코너
                if okL and okR:
                    cside = pend if pend else (1 if runL[2] - runL[1] >= runR[2] - runR[1] else -1)
                else:
                    cside = 1 if okL else -1
                rn = runL if cside == 1 else runR
                cxp = (rn[1] + (rn[2] if not rn[0] else rn[1] + 15.0)) * 0.5
            elif ay < END_Y:
                mode = 3                            # 라인이 끝난 듯: PEND_MM 더 가며 옆 센서를 봄 (몸이 비스듬하면 꺾인 선을 늦게 봄)
                m_d0 = dist
                event(now, dist, 12, ys)
            elif allw:
                mode = 6
                m_d0 = dist
                event(now, dist, 2, ys)
            if mode != 0 and mode != 2 or cside:
                runL[0] = runR[0] = False
        elif mode == 3:
            if kC > 35 and q >= 1 and -15.0 < (ym if q == 2 else 0.0) - ys < 15.0:
                mode = 0                            # 라인이 그대로 있음 (가장자리에서 잠깐 흰색)
                nwht = 0
            else:
                # 우리 라인은 끝났으니, 우리 라인으로 설명이 안 되는 옆 센서의 어둠 = 꺾인 선
                if kL > D_X and (ys + spc > 12.0 or ys + spc < -12.0):
                    cside = 1
                elif kR > D_X and (ys - spc > 12.0 or ys - spc < -12.0):
                    cside = -1
                if cside:
                    cxp = xs - cside * SP * s + 10.0
                elif dist - m_d0 > PEND_MM:
                    mode = 1                        # 옆에도 없음 → 끊긴 선: 추정한 라인을 따라감
                    m_d0 = dist
                    event(now, dist, 1, ys)
        if cside:
            # 새 라인 좌표: 꺾인 선 위치 P를 원점, 방향 ±90° → 같은 조향 식이 그대로 돌려 줌 (센서는 새 라인을 따라 미끄러짐)
            al = cside * pi / 2
            dx = xs - cxp
            ca = cos(al)
            sa = sin(al)
            xs, ys = dx * ca + ys * sa, -dx * sa + ys * ca
            th -= al
            c = cos(th)
            s = sin(th)
            mode = 2
            acq = False
            yA = yB = ys
            dA = dist
            dB = dist - 20
            runL[0] = runR[0] = False
            runL[2] = runR[2] = -1e9                # 옛 라인 좌표의 구간은 버림
            m_d0 = dist
            corner_until = dist + CORNER_MM
            boost = dist + BOOST_MM
            event(now, dist, 0, cside)
            if shown != 2:
                ev3.light.on(Color.YELLOW)
                shown = 2

        if DBG is not None:
            DBG.append((now, mode, ys, th, yA, yB, dist, kL, kC, kR, xL, xR, runL[0], runR[0], q))
        # ---- 모드별 목표 ---- #
        if pend and dist > pend_until:
            pend = 0
        ys_ref = pend * EDGE_OFF if mode == 0 and pend else -BIAS
        slope = 0.0
        ut = V_MAX
        if mode == 2:
            ut = V_TURN
            if dist > corner_until:
                if acq:
                    mode = 0
                else:
                    mode = 1                        # 코너 뒤 새 라인을 못 잡음 → 추정한 새 라인대로 조금 더 (끊긴 선)
                    m_d0 = dist
                    event(now, dist, 1, 98)
        elif mode == 3:
            ut = V_PEND
        elif mode == 1:
            ut = V_GAP
            if dist - m_d0 > GAP_MAX:
                mode = 4
                srch = 0
                s_h0 = th
                s_dir = 1 if ys < 0 else -1         # 센서가 라인 오른쪽(ys<0)이면 왼쪽부터
                m_d0 = dist
                event(now, dist, 3, 1)
        elif mode == 6:
            ut = V_DRIFT
            if dist - m_d0 > DRIFT_MAX:
                mode = 4
                srch = 0
                s_h0 = th
                s_dir = 1 if ys < 0 else -1
                m_d0 = dist
                event(now, dist, 3, 6)
        elif mode == 5:
            ut = V_AV
            # 가상 경로 (센서가 따라갈 옆 거리와 그 기울기)
            if xs < av[1]:
                f = (xs - av[0]) / (av[1] - av[0])
                f = 0.0 if f < 0 else (1.0 if f > 1 else f)
                ys_ref = AV_SIDE * AV_A * (1 - cos(pi * f)) * 0.5
                slope = AV_SIDE * AV_A * pi * sin(pi * f) * 0.5 / (av[1] - av[0])
            elif xs < av[2]:
                ys_ref = AV_SIDE * AV_A
            elif xs < av[3]:
                f = (xs - av[2]) / (av[3] - av[2])
                ys_ref = AV_SIDE * AV_A * (1 + cos(pi * f)) * 0.5
                slope = -AV_SIDE * AV_A * pi * sin(pi * f) * 0.5 / (av[3] - av[2])
            else:
                mode = 1                            # 경로 끝까지 라인을 못 봄 → 추정대로 조금 더 감
                m_d0 = dist
        eps = ys - ys_ref
        if mode == 0:
            # 비스듬하거나 많이 벗어나면 줄임, 옆에 무언가 보이면(코너·표시 예고) 줄임
            fs = 1.0 - (th if th > 0 else -th) * V_SLOW_TH - (eps if eps > 0 else -eps) * V_SLOW_E
            if fs < 0.35:
                fs = 0.35
            ut = ut * fs
            if dist < feat_until and ut > V_FEAT:
                ut = V_FEAT
        if zone and ut > V_ZONE:
            ut = V_ZONE
        if ut < vcmd:
            vcmd = ut
        else:
            vcmd += A_UP * dtm / 1000
            if vcmd > ut:
                vcmd = ut

        # ---- 조향: 센서점이 (라인 방향 vcmd, 옆 방향 ws)로 움직이게 하는 (v, ω) — 어느 각도에서도 풀림 ---- #
        if mode == 4:
            # 찾기: 제자리에서 s_dir 쪽으로 SEARCH_DEG, 반대로 SEARCH_DEG
            tgt = s_h0 + s_dir * SEARCH_DEG * DEG if srch == 0 else s_h0 - s_dir * SEARCH_DEG * DEG
            dirn = 1 if tgt > th else -1
            v = 0.0
            w = dirn * W_SRCH * DEG
            if (dirn > 0 and th >= tgt - 0.05) or (dirn < 0 and th <= tgt + 0.05):
                srch += 1
                if srch >= 2:
                    srch = 0
                    s_h0 = th
                    ys = 0.0
                    th = 0.0
                    mode = 1                        # 못 찾음 → 지금 방향을 라인으로 보고 조금 감
                    m_d0 = dist
                    event(now, dist, 11, 0)
        else:
            k = (vcmd if vcmd > K_FLOOR else K_FLOOR) / E_MM
            if k > K_MAX:
                k = K_MAX
            ws = vcmd * slope - k * eps
            v = vcmd * c + ws * s
            if c > 0.5:
                # 옆 움직임 = v·sin th + L·ω·cos th 를 ws로: 실제 전진 속도(엔코더)를 써서 전진이 늦게 붙어도 옆으로 안 밀림
                w = (ws - vel * s) / (L_MM * c)
            else:
                w = (ws * c - vcmd * s) / L_MM      # 크게 꺾였을 때(코너 직후): 어느 각도에서도 풀리는 식
        wd = w / DEG
        if wd > W_MAX:
            w = W_MAX * DEG
        elif wd < -W_MAX:
            w = -W_MAX * DEG
        # (v, ω) → 바퀴 속도 → 모터 파워: 스키드 문턱(좌우 차)과 모터 문턱(DC0, 멈춘 바퀴를 움직이는 데 드는 파워)을 거꾸로 보탬
        hb = w * B_EFF * 0.5                        # 바퀴 속도 차의 절반 (mm/s, 좌회전 +)
        ah = hb if hb > 0 else -hb
        sk = DB * V_SLOPE * 0.5                     # 스키드 문턱 (바퀴 속도 차의 절반으로)
        hb += (sk if ah >= DB_W * DEG * B_EFF * 0.5 else sk * ah / (DB_W * DEG * B_EFF * 0.5)) * (1 if hb > 0 else -1)
        hb += KW * (w - wenc)                       # 엔코더 회전속도가 모자라면 더
        if vel > v + 60:
            v -= K_BRK * V_SLOPE * (vel - v)        # 너무 빠름 → 거꾸로 걸어 감속
        vl = v - hb
        vr = v + hb
        left = vl / V_SLOPE + (DC0 if vl > VZ else (-DC0 if vl < -VZ else DC0 * vl / VZ))
        right = vr / V_SLOPE + (DC0 if vr > VZ else (-DC0 if vr < -VZ else DC0 * vr / VZ))
        if right > 100:
            left -= right - 100
            right = 100
        if left > 100:
            right -= left - 100
            left = 100
        if right < -100:
            left -= right + 100
            right = -100
        if left < -100:
            right -= left + 100
            left = -100
        if left < -100:
            left = -100
        if right < -100:
            right = -100
        u = right - left
        power = (left + right) * 0.5
        left, right = hills(left, right, -30 < u < 30 and mode == 0)
        for m in LM:
            m.dc(left)
        for m in RM:
            m.dc(right)

        # ---- 장애물 ---- #
        if (mode == 0 or mode == 1) and now - t_us >= US_MS:
            t_us = now
            dus = ul.distance()
            if 30 < dus < US_MM:
                us_n += 1
            else:
                us_n = 0
            if us_n >= US_N:
                us_n = 0
                xo = xs - L_MM * c + US_FWD + dus   # 장애물 앞면의 라인 좌표
                av[0] = xs
                av[1] = xs + AV_UP
                if av[1] > xo - 20:
                    av[1] = xo - 20
                if av[1] < xs + 80:
                    av[1] = xs + 80
                av[2] = xo + AV_LEN
                av[3] = av[2] + AV_DN
                mode = 5
                m_d0 = dist
                event(now, dist, 8, dus)
                if shown != 3:
                    ev3.light.on(Color.RED)
                    shown = 3

        # ---- 자동 정지 (연습용) ---- #
        if AUTO_STOP:
            if allw:
                if t_allw < 0:
                    t_allw = now
            else:
                t_allw = -1
            if kL >= 70 and kC >= 70 and kR >= 70:
                if t_alld < 0:
                    t_alld = now
            else:
                t_alld = -1
            if 20 < kL < 75 and 20 < kR < 75 and 20 < kC < 75:
                if t_allg < 0:
                    t_allg = now
            else:
                t_allg = -1
            if ((t_allw >= 0 and now - t_allw > OFF_STOP_MS) or (t_alld >= 0 and now - t_alld > DARK_STOP_MS)
                    or (t_allg >= 0 and now - t_allg > GRAY_STOP_MS)):
                for m in LM + RM:
                    m.brake()
                print("AUTO_STOP", "흰색 계속" if t_allw >= 0 else ("검정 계속" if t_alld >= 0 else "회색 계속"), now)
                raise SystemExit

        # ---- 블랙박스 ---- #
        if now - t_log >= LOG_MS:
            gap = now - t_log
            t_log = now
            j = li % LOG_N * 10
            x = rL >> sh
            LOG[j] = x if x < 255 else 255
            x = rR >> sh
            LOG[j + 1] = x if x < 255 else 255
            x = rF >> sh
            LOG[j + 2] = x if x < 255 else 255
            x = int(u) + 128
            LOG[j + 3] = 0 if x < 0 else (255 if x > 255 else x)
            x = int(power) + 128
            LOG[j + 4] = 0 if x < 0 else (255 if x > 255 else x)
            LOG[j + 5] = mode | (8 if pend == 1 else 0) | (16 if pend == -1 else 0) | (32 if zone else 0) | (64 if cross else 0) | (128 if q >= 1 else 0)
            x = int(wenc / DEG) // 8 + 128
            LOG[j + 6] = 0 if x < 0 else (255 if x > 255 else x)
            LOG[j + 7] = gap if gap < 255 else 255
            x = int(ys) + 128
            LOG[j + 8] = 0 if x < 0 else (255 if x > 255 else x)
            x = int(th / DEG) + 128
            LOG[j + 9] = 0 if x < 0 else (255 if x > 255 else x)
            li += 1
            STAT[1] = li


# =============================== 메인 =============================== #
def line_trace(VALUE, YAW_ENC_K, V_MAX, AUTO_STOP, BB_PRINT):
    global YAW_K
    YAW_K = YAW_ENC_K
    wait(200)
    print("elf_pro: 라인 추정 + 앞 센서점 조향 (회전 속도 = 모터 엔코더)")
    t_run = StopWatch()
    err = False
    try:
        run(VALUE, V_MAX, AUTO_STOP)
    except Exception:
        err = True
        show("ERROR")
        ev3.light.on(Color.RED)
        raise
    finally:
        for mo in LM + RM:
            try:
                mo.brake()
            except OSError:
                pass
        print("STAT,pro,steps,%d,ms,%d" % (STAT[0], t_run.time()))
        if BB_PRINT:
            if not err:
                show("LOG...")
            for e in EV:                            # 사건: 시각 ms, 거리 mm, 종류, 값
                print("EV,%d,%d,%s,%d" % (e[0], e[1], EV_NAMES[e[2]], e[3]))
            n = STAT[1]
            m = n if n < LOG_N else LOG_N
            print("BB,%d,%d,10,%s,new,pro" % (LOG_MS, m, ",".join(str(x >> RUN_VAL[1]) for x in (RUN_VAL[0] or VALUE))))
            hx = "0123456789abcdef"
            s = ""
            for k in range(n - 1, n - 1 - m, -1):
                j = k % LOG_N * 10
                for q in range(10):
                    b = LOG[j + q]
                    s += hx[b >> 4] + hx[b & 15]
                if len(s) >= 200:
                    print("BBD," + s)
                    s = ""
                    wait(30)
            if s:
                print("BBD," + s)
            wait(200)
            if not err:
                show("DONE")


# ===================== ★ 맨 아래 한 줄만 바꾸세요 ★ ===================== #
#  VALUE      빛값 [흰, 검] × (좌, 우, 가운데) — 출발 때 스윕 보정이 다시 잼 (못 재면 이 값)
#  YAW_ENC_K  모터 각도 → 몸 회전 (이 로봇 220)
#  V_MAX      곧은 라인에서의 속도 (mm/s) — 파워로는 V_MAX ÷ 8.89 + 9.6 (600 ≈ 파워 77)
#  AUTO_STOP  연습 = True (라인을 끝내 못 찾으면 멈춤) / 대회 = False
#  BB_PRINT   멈출 때 블랙박스·사건 기록 출력
line_trace(VALUE=[31, 4, 44, 6, 30, 4], YAW_ENC_K=220, V_MAX=600, AUTO_STOP=True, BB_PRINT=True)
