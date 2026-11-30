from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Color
from pybricks.tools import wait, StopWatch
try:
    from pybricks.iodevices import LUMPDevice   # 센서 모드를 직접 골라 읽음 (빨간 불 반사광)
except ImportError:
    LUMPDevice = None

# =============================================================
#  Robotex Line Following Enhanced — EV3 최종판 (2026-10-31) · Pybricks v4
#  ★ 두 센서 방식 (PAIR = True, 사용자 제안 2026-10-31): 왼쪽·가운데 두 센서 사이에 라인을 두고 따라가고, 오른쪽 센서는 감지용
#   · 가운데 하나로 따라가면 라인이 좌·우 센서를 번갈아 가로지르며 흔들렸고(실기 elf_final 기록: 2.4초에 조향 포화 88번),
#     오른쪽 센서가 선 중심에서 24 mm라 오른쪽 표시(선 중심에서 22.5~37.5 mm)에 겨우 닿아 곧게 들어가도 못 봤음
#   · 두 센서 사이(라인이 로봇 중심보다 PAIR_MM 왼쪽)면: 두 센서가 라인을 나눠 봐서 위치가 매끄럽게 재지고,
#     오른쪽 센서는 선 중심에서 약 35 mm = 오른쪽 표시 한가운데
#   · 오른쪽 표시를 보면 KEEP_MM 동안 가운데·오른쪽 사이에 라인을 둠 → 갈림에서 오른쪽 갈래로
#   · 왼쪽 표시는 못 봄 (왼쪽 센서가 따라가기에 쓰임) → 지름길이 왼쪽인 갈림길은 먼 길로
#  다시 맞춤 (2026-10-31 저녁): 시뮬을 실기 블랙박스에 맞춘 뒤(스키드 회전 문턱 25 dc · 루프 318번/초) 흔들림 조건을 걸고 다시 찾음
#   · YAW_ENC_K 116 → 220: 116은 turn_k 2(기본 코드의 기본값)로 계산한 값. 실기 보정 turn_k 1.02~1.08이면 220
#   · 바꾼 값 (전 → 후): KP 0.107→0.182 · KP2 0.597→0.388 · KG 99→124 · KG2 97→44 · ST_BANK 97→71 · RA_YAW 249→258
#     · BRK_MS 50→30 · G_CLAMP 106→102 · CURVE_YAW 113→102 · STR_YAW 42→52 · MAX_STEER_DELTA 121→168 · CF_GAIN 6→8
#     · SIDE_SEE 14→20 · KEEP_MM 350→450 · VALUE = 실기 보정값 [31, 4, 44, 6, 30, 4] (출발 때 AUTO_CAL이 흰색을 다시 잼)
#   · 시뮬(17월드, 30초): 1.5 m 도착 6.0초(기본 코드 v3 8.7초) · 평균 2408 mm(v3 1479) · 좌우 파워 차 v3와 같은 수준(흔들림 없음)
#     첫 Y자는 거의 늘 곧은 먼 길로 감 → 사각형을 돌아 계속 간 판 7/17 — 실기 확인 전
#  = EV3 라인트레이서 최종판(ev3/ev3_final.py)의 라인 따라가기 + Enhanced 규정 요소
#   · 갈림길·합류: 한쪽 옆 센서에만 15~45mm 검정(표시 15×30mm) → KEEP_MM 동안 그쪽 길 (반대쪽 옆 센서는 무시)
#   · 속도 제한 구역: 양쪽 옆 센서가 함께 ZONE_MM 넘게 검정(표시 15×60mm) → 끝까지 ZONE_POWER (0.5 m/s 밑)
#   · 끊긴 선(≤10cm): 곧게 가다 놓쳤고 옆 센서가 최근에 검정을 못 봤으면 GAP_MM까지 곧게
#   · 산·시소: 오르막에서 느려지면 힘을 보태고 내리막에선 덜 줌 (elf_base.py 그대로, 바퀴 속도는 엔코더로)
#   · 벽: 초음파(S4)가 US_MM 안을 보면 왼쪽으로 돌아 피함 (elf_base.py 그대로)
#   · 직각 미리 꺾기(BR_ST)는 끔: 갈림길 표시가 직각 신호와 똑같이 보임
#
#  사용법
#   1) ev3/ev3_value.py로 빛값을 재서, 나온 VALUE 줄을 맨 아래 line_trace(...)의 VALUE에 붙여 넣는다
#      (빨간 불로 달릴 땐 두 파일 다 RED_LIGHT = True: ev3_value.py가 주는 VALUE_RED·VALUE0 줄을 고급 설정에)
#   2) 로봇을 라인 위에 놓고(가운데 센서는 라인 위, 좌우 센서는 흰 바닥) 실행 → 센서가 준비되면 바로 출발
#   3) 브릭 화면: START · PORT WAIT(장치 연결 다시 시도) · SENSOR CHECK · WAIT(주황 불, 센서 기다림) · READY
#      · ERROR(빨간 불) · LOG...(기록 출력 중) → DONE
#      주행 중 불빛: 빨강 = 앞에서 라인이 끊김(코너 예고) · 초록 = 라인 다시 찾음 · 노랑 = 라인 놓쳐서 강제 회전
#   4) 연습 땐 AUTO_STOP=True: 라인을 오래 잃으면 스스로 멈추고 마지막 2초 기록을 출력한다
#      (python3 sim/bb_parse.py 로그.txt 로 해석). 대회 땐 AUTO_STOP=False
#  배선: 컬러센서 S1 좌 · S2 가운데 · S3 우 (일렬 24.2mm 간격, 바퀴축 앞 16.4cm) / 초음파 S4 / 모터 A·B 좌 · C·D 우
#  자이로 없이 좌우 모터 각도 차로 회전 속도를 잰다 (YAW_ENC_K)
#  센서: 기본은 RGB 반사광 — ColorSensor.reflection()은 Pybricks 4.1부터 빨강·초록·파랑 세 색으로 잰 반사광의
#   평균이다(그래서 컬러빛이 깜빡임). 실기(2026-10-24)에서 빨간 불 반사광보다 라인을 잘 따라가서 기본으로 쓴다.
#   RED_LIGHT = True면 SPIKE 최종판처럼 빨간 불 반사광 (LUMPDevice raw 모드 3, 안 되면 반사광 % 모드 0)
#  모든 회전은 파워 100 그대로 조향만으로 한다 (예외: 긴 직선 끝 직각에서 50ms 브레이크)
#  만든 과정·실험 기록: README.md, github.com/ijunsoo/Low_level_hardware_linetracing_for_ev3-spike
# =============================================================

# ======= 고급 설정 (실험으로 맞춘 값 — 보통은 그대로. 바꿀 값은 맨 아래 한 줄) ======= #
RED_LIGHT = False       # 센서 빛: False = RGB 반사광(기본, 실기에서 더 잘 달림) / True = 빨간 불 반사광 → 아래 세 줄을 씀
VALUE_RED = [87, 17, 121, 21, 121, 19]  # 빨간 불 raw 빛값 (EV3 실측 2026-10-24) — RED_LIGHT = True면 맨 아래 VALUE 대신 씀
RAW_MODE = True         # 빨간 불: raw 모드 3 (% 반사광보다 값이 약 3배 촘촘). False면 반사광 %(모드 0)와 VALUE0
VALUE0 = [22, 2, 22, 2, 37, 4]  # 빨간 불 반사광 %(모드 0) 빛값 — raw가 3초 넘게 0만 줄 때도 이걸로 바꿔 씀 (지금은 SPIKE 임시값)
AUTO_CAL = True         # 출발 자세(가운데 = 라인, 좌우 = 흰 바닥)에서 흰색을 다시 재서 VALUE 보정
KG2 = 44               # 곡선에서 흔들림 잡기 (-1 = KG 그대로)
G_CLAMP = 102            # 회전 감쇠가 조향에 더할 수 있는 최대값
CURVE_YAW = 102         # 회전 평균이 이 값(°/s)이면 '곡선' 100% → KP2·KG2를 씀
CURVE_TAU_MS = 119      # 그 회전 평균을 내는 시간 (ms)
STR_YAW = 52            # 회전 평균이 이 값(°/s)보다 작으면 '직진 중'
ALPHA = 950             # 센서 값 부드럽게 (×1000, 클수록 새 값 비중↑)
MAX_STEER_DELTA = 168    # 한 번에 바꿀 수 있는 조향 크기
W_NORM = 81             # 흰색 문턱 (정규화 0~100)
BLACK_MID = 51          # 검정 문턱
SIDE_ERR = 60           # 오차가 이보다 크게 기울면 '라인이 그쪽'으로 기억 (놓쳤을 때 돌 방향)
GAP_MS = 2              # 라인이 안 보여도 이 시간(ms)은 직전 조향 유지
AHEAD_HOLD_MS = 4       # 가운데 센서가 검정을 본 뒤 이 시간(ms)까지는 '앞에 라인 있음'
SENSOR_GAP_MM = 23      # 센서 간격 (mm, 실측)
PAIR = True             # 두 센서 방식 (위 ★). False = 세 센서 무게중심 (원래 elf_final)
PAIR_MM = 11            # 두 센서 방식: 라인을 로봇 중심보다 이만큼(mm) 왼쪽(왼쪽·가운데 사이)에 둠
SNAP_K = 0              # 90° 축으로 펴기: 출발 방향 기준 0·90·180° 축에서 1° 벗어날 때마다 줄 조향 (0 = 끔). 코너 뒤 오래 비스듬하면 ↑
SNAP_WIN = 25           #  로봇 방향이 축에서 이 각도(°) 안일 때만 (대각선 30°·60°는 건드리지 않게)
SNAP_LEARN_MM = 120     #  출발 뒤 이 거리(mm) 동안 곧게 갈 때의 방향을 0° 축으로 삼음
ST_DEAD = 20            # 스키드 문턱 보정: 라인을 볼 때 조향에 보태는 양. 바퀴 4개가 끌려 좌우 파워 차 약 25는 회전에 못 씀
                        #  (실기 블랙박스 3개로 잼) → 보정이 없으면 작은 조향은 안 돌고, 라인을 놓친 뒤 강제 회전으로만 돌아와 지그재그
                        #  곧은 선에서 덜덜 떨면 ↓, 라인이 옆으로 밀려도 안 돌아오면 ↑
DEAD_RAMP = 4           #  조향이 이만큼보다 작으면 보정도 그 비율만큼만
CF_GAIN = 8             # 가운데 센서만 라인을 볼 때: 가운데가 완전히 하얘지면 이 mm만큼 벗어난 것으로 봄
SIDE_SEE = 20           # 옆 센서 진하기(100 − 정규화) 합이 이보다 크면 '옆에서 라인 보임'
DFLOOR = 25             # 진하기에서 빼는 바닥값 (흰 바닥의 작은 떨림을 라인으로 착각하지 않게)
RA_KQ = 40              # 직각 회전이 RA_YAW를 넘으면 넘은 1°/s당 조향을 0.40씩 줄임 (×100)
BR_ST = 0               # 직진 중 직각 신호(가운데 + 한쪽 옆이 진한 검정, 반대쪽 흰색)를 보면 미리 꺾는 세기 — Enhanced에선 갈림길 표시와 같아 보여서 끔
BR_DARK = 20            # 직각 신호 판정: 둘 다 이보다 어두워야 함 (정규화 %), 3스텝 연속
BRK_OUT = -100          # 브레이크 중 바깥 바퀴 파워 (−100 = 양쪽 다 역회전)
BRK_STR_MS = 300        # 이 시간(ms) 넘게 곧게 달린 뒤의 직각에서만 브레이크
FORCE_MS = 2            # 센서 값이 안 바뀌어도 이 간격(ms)마다 한 번은 제어
OFF_STOP_MS = 800       # AUTO_STOP: 세 센서가 모두 흰색으로 이만큼(ms) 지속되면 멈춤
DARK_STOP_MS = 300      #            모두 검정
GRAY_STOP_MS = 600      #            모두 회색 (매트 밖)
LOG_MS = 4              # 블랙박스 기록 간격 (ms)
LOG_N = 500             # 블랙박스 기록 수 (500 × 4ms = 2초)
# ---- Line Following Enhanced 추가 ---- #
WHEEL_MM = 81.6         # 바퀴 지름 (주행 거리 계산용, 모터각 = 바퀴각)
GAP_MM = 150            # 끊긴 선: 이 거리(mm)까지 곧게 (규정: 끊김 ≤ 10cm)
GAP_SIDE_MM = 40        # 놓치기 전 이 거리(mm) 안에 옆 센서가 검정을 봤으면 코너 → 원래대로 강제 회전
MARK_MIN = 15           # 표시: 한쪽 옆 센서에만 검정이 이 길이(mm) 이상 …
MARK_SPLIT = 45         #  … 이하 = 갈림길·합류 표시(15×30mm) → KEEP_MM 동안 그쪽 길
KEEP_MM = 450           # 표시는 갈림길 100mm 이상 앞
ZONE_MM = 40            # 양쪽 옆 센서가 함께 이 길이(mm) 넘게 검정 = 속도 제한 표시(교차로는 15~25mm)
ZONE_POWER = 45         # 속도 제한 구역 파워 (0.5 m/s ≈ 66 → 여유 두고 45 ≈ 0.32 m/s)
US_MS = 25              # 초음파는 이 간격(ms)마다만 읽음
US_MM = 223             # 이보다 가까우면 장애물인지 확인
V_SLOPE = 8.89          # 평지 속도(mm/s) = V_SLOPE × (파워 − DC0)  (실측: 50 → 359, 70 → 536 mm/s)
DC0 = 9.6
UP_ON = 0.7             # 평지 속도의 이 배보다 느린 채 …
UP_CRUISE_MS = 50       #  … 이만큼(ms) 이어지면 오르막 (달리던 중)
UP_ON_MS = 400          #  … 출발·코너 직후면 이만큼
UP_STALL = 0.3          # 그때라도 이 배보다 느리면(거의 멈춤)
UP_STALL_MS = 150       #  이만큼만
UP_OFF = 0.85           # 이 배보다 빨라진 채 UP_OFF_MS 이어지면 오르막 끝
UP_OFF_MS = 200
K_BOOST = 0.15          # 오르막: 모자란 속도 1 mm/s마다 보탤 파워
DOWN_MM = 600           # 오르막이 끝난 뒤 이 거리(mm)는 내리막
DOWN_SPEED = 0.9        # 내리막: 평지 속도의 이 배를 넘으면 …
K_DOWN = 0.5            #  … 넘친 1 mm/s마다 이만큼 파워를 줄임
DOWN_BRAKE = 20         # 거꾸로 줄 수 있는 파워 한도

# ============================= 장치 설정 ============================= #
ev3 = EV3Brick()


def show(*a):
    # 브릭 화면에 글자 표시 (화면 기능이 없으면 그냥 넘어감)
    try:
        ev3.screen.print(*a)
    except Exception:
        pass


show("START")


def dev(make, port, *a):
    # 장치 연결: 실패하면(바로 다시 실행하면 센서가 재시작 중이라 '장치 없음') 최대 5초 다시 시도 — 화면 PORT WAIT
    for _ in range(50):
        try:
            return make(port, *a)
        except OSError:
            show("PORT WAIT")
            wait(100)
    return make(port, *a)                 # 그래도 안 되면 오류를 그대로 (화면 ERROR)


LM = (dev(Motor, Port.A, Direction.COUNTERCLOCKWISE), dev(Motor, Port.B))   # 좌 모터 2개 (위 A는 역방향, 아래 B는 정방향 = 전진)
RM = (dev(Motor, Port.C), dev(Motor, Port.D, Direction.COUNTERCLOCKWISE))   # 우 모터 2개 (위 C는 정방향, 아래 D는 역방향 = 전진)
# ↑ 출발하자마자 제자리에서 돌거나 뒤로 가면 그쪽 모터의 Direction을 반대로 바꿀 것
RED = RED_LIGHT and LUMPDevice is not None     # 빨간 불로 읽나 (펌웨어에 LUMPDevice가 없으면 RGB로)
if RED:                             # 빨간 불 반사광: 센서 모드를 직접 골라 읽음
    cL = dev(LUMPDevice, Port.S1)   # 좌 센서
    cF = dev(LUMPDevice, Port.S2)   # 가운데 센서
    cR = dev(LUMPDevice, Port.S3)   # 우 센서
else:                               # RGB 반사광: ColorSensor.reflection()
    cL = dev(ColorSensor, Port.S1)
    cF = dev(ColorSensor, Port.S2)
    cR = dev(ColorSensor, Port.S3)
ul = dev(UltrasonicSensor, Port.S4)     # 초음파 (벽)
MM_PER_DEG = 3.1416 * WHEEL_MM / 360    # 바퀴 1도에 가는 거리(mm)
BLACK_LIMIT = 1500      # 벽 피하기에서 선을 찾을 때 바퀴가 이만큼(도) 돌도록 못 찾으면 멈춤

# =============================== 함수 =============================== #
BRK_CMD = [0, 0]        # 브레이크 중 [왼쪽, 오른쪽] 파워 (둘 다 0이면 평소 조향)


def steering_dc(steering, power):
    # 조향(−100 왼쪽 ~ +100 오른쪽)을 좌우 모터 파워로: 안쪽 바퀴를 줄이고, 100이면 안쪽 바퀴가 거꾸로 돈다
    if BRK_CMD[0] or BRK_CMD[1]:
        left, right = BRK_CMD[0], BRK_CMD[1]
    else:
        steering = max(-100, min(100, steering))
        slope = (power * 2) / 100
        if steering < 0:
            left, right = round(slope * steering + power, 2), power
        else:
            left, right = power, round(-slope * steering + power, 2)
        left, right = hills(left, right, steering)
    for m in LM:
        m.dc(left)
    for m in RM:
        m.dc(right)


# ---- 산·시소: elf_base.py의 오르막·내리막 그대로 (바퀴 속도는 yaw_rate()가 엔코더로 잰 값) ---- #
HILL = [False, False, False, -10000.0]   # [오르막 보태는 중, 평지 속도로 달리던 중, 조건이 지난번에도 맞았나, 내리막 끝 거리(mm)]
HILL_T = StopWatch()                     # 조건이 이어진 시간


def flat_speed(p):
    # 이 파워면 평지에서 나올 바퀴 속도(mm/s)
    if p > DC0:
        return V_SLOPE * (p - DC0)
    if p < -DC0:
        return V_SLOPE * (p + DC0)
    return 0


def hills(left, right, steering):
    # 오르막에서 힘이 모자라면 더 주고, 산을 넘어 내려갈 때는 평지 속도를 넘지 않게 덜 준다
    need_l = flat_speed(left)
    need_r = flat_speed(right)
    real_l = _YV[0] * MM_PER_DEG
    real_r = _YV[1] * MM_PER_DEG
    up = HILL[0]
    was_up = up
    straight = -30 <= steering <= 30 and left > 0 and right > 0     # 거의 곧게 (코너 회전이 아님)
    if straight:
        if not up and real_l > need_l * UP_OFF and real_r > need_r * UP_OFF:
            HILL[1] = True
        if up:
            cond = real_l > need_l * UP_OFF and real_r > need_r * UP_OFF   # 속도를 되찾음 → 오르막 끝?
        else:
            cond = real_l < need_l * UP_ON and real_r < need_r * UP_ON     # 많이 느림 → 오르막 시작?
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
        up = False                              # 평지 속도를 넘음 = 꼭대기를 넘음
    HILL[0] = up
    d = (_YA[0] + _YA[1]) * MM_PER_DEG / 2
    if was_up and not up:
        HILL[3] = d + DOWN_MM                   # 여기서부터 DOWN_MM은 내리막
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


# ---- 벽 피하기: elf_base.py 그대로 (왼쪽으로 돌아 벽을 지나, 오른쪽으로 둥글게 와서 선을 찾음) ---- #
def move(steering, power, angle):
    # 바깥 바퀴(왼쪽으로 돌면 오른쪽 바퀴)가 angle도 움직이면 멈춘다
    m = RM[0] if steering < 0 else LM[0]
    a0 = m.angle()
    while abs(m.angle() - a0) < angle:
        steering_dc(steering, power)
    for x in LM + RM:
        x.brake()


def move_black(steering, power, nrm):
    # 바깥 센서 하나가 검은색(50 밑)을 볼 때까지 간다. 바깥 바퀴가 BLACK_LIMIT도 돌도록 못 보면 멈춘다
    m = RM[0] if steering < 0 else LM[0]
    a0 = m.angle()
    while True:
        l, r = nrm()
        steering_dc(steering, power)
        if l < 50 or r < 50:
            break
        if abs(m.angle() - a0) > BLACK_LIMIT:
            print('벽 피하기: 선을 못 찾음')
            break
    for x in LM + RM:
        x.brake()


def avoid(nrm):
    move(-100, 100, 315)                        # 왼쪽으로 제자리 회전
    wait(100)
    move(0, 90, 100)                            # 조금 앞으로
    wait(100)
    move(100, 100, 100)                         # 오른쪽으로 제자리 회전
    move_black(30, 90, nrm)                     # 오른쪽으로 둥글게 돌아 선을 만날 때까지
    move(0, 100, 70)                            # 조금 앞으로
    move_black(-100, 50, nrm)                   # 왼쪽으로 제자리 회전하며 선을 찾는다


YAW_K = 245             # 맨 아래 YAW_ENC_K 값으로 바뀜
encL, encR = LM[0], RM[0]   # 회전 속도 계산용 (좌·우 첫 모터 엔코더)
_YH = [[0, 0, 0] for _ in range(5)]   # 4ms마다 저장한 [시각, 좌 각도, 우 각도] (≈16~20ms치)
_YS = [0, -100]                       # [다음 저장 칸, 마지막 저장 시각]
_YW = StopWatch()
_YA = [0, 0]                          # 마지막으로 읽은 [좌, 우] 모터 각도 (주행 거리용)
_YV = [0, 0]                          # [좌, 우] 바퀴 속도 (모터 °/s, 오르막 판정용)


def yaw_rate():
    # 좌회전 + °/s (자이로 대신): 최근 ≈16ms 동안 (우 − 좌) 모터 각도 변화 × YAW_K
    t = _YW.time()
    aL = int(encL.angle())
    aR = int(encR.angle())
    _YA[0] = aL
    _YA[1] = aR
    i = _YS[0]
    if t - _YS[1] >= 4:
        h = _YH[i]
        h[0] = t
        h[1] = aL
        h[2] = aR
        _YS[1] = t
        i = i + 1 if i < 4 else 0
        _YS[0] = i
    o = _YH[i]                      # 가장 오래된 저장값
    dt = t - o[0]
    if dt <= 0 or dt > 200:
        return 0
    _YV[0] = (aL - o[1]) * 1000 // dt
    _YV[1] = (aR - o[2]) * 1000 // dt
    return ((aR - o[2]) - (aL - o[1])) * YAW_K // dt


STAT = [0, 0]           # [제어 횟수, 블랙박스 기록 수]
RUN_VAL = [None, 0]     # 실제로 쓴 빛값, 블랙박스에 줄여 적은 비트 수 (블랙박스 머리줄용)
LOG = bytearray(LOG_N * 8)   # 블랙박스 [센서 좌·우·가운데, 조향+128, 파워, 상태, 회전속도/8+128, 앞 기록과의 간격 ms]


def run(VALUE, POWER, KP, KP2, KG, ST_BANK, ST_BANK_STR, RA_YAW, BRK_MS, AUTO_STOP):
    S = 100000
    KP_S = round(KP * S)
    KP2_S = round(KP2 * S)
    A_COMP = 1000 - ALPHA
    if RED:
        rdL, rdR, rdF = cL.read, cR.read, cF.read
        md = 3 if RAW_MODE else 0                   # 3 = 빨간 불 raw, 0 = 빨간 불 반사광 %
        RUN_VAL[0] = VALUE_RED if RAW_MODE else VALUE0
    else:
        md = -1                                     # −1 = RGB 반사광 (ColorSensor.reflection)
        RUN_VAL[0] = VALUE
        if RED_LIGHT:
            print("LUMPDevice 없음 → RGB 반사광으로 읽음 (맨 아래 VALUE 사용)")
    wL, bL, wR, bR, wF, bF = RUN_VAL[0]
    sh = 2 if md == 3 else 0                       # 블랙박스에는 raw ÷4로 기록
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

    # ---- 출발 대기: 센서가 0만 읽히는 동안은 출발하지 않음 (화면 WAIT + 주황 불) ---- #
    print("출발 준비: 센서 확인 중")
    show("SENSOR CHECK")
    t_rdy = StopWatch()
    waited = False
    t_msg = 0
    while True:
        try:
            a, b, c = rd3()
        except OSError:                             # 센서 재시작 중 읽기 오류 → 0으로 보고 계속 기다림
            a = b = c = 0
        if a + b > 4:                               # 좌우 센서가 바닥 값을 읽으면 준비됨
            break
        if not waited:
            ev3.light.on(Color.ORANGE)
        waited = True
        tt = t_rdy.time()
        if tt >= t_msg:                             # 1초마다
            print("센서 값 0 — 기다리는 중: 좌", a, "우", b, "가운데", c, "(케이블·포트 S1 좌·S2 가운데·S3 우 확인)")
            show("WAIT", a, b, c)
            if tt >= 1000:                          # 모드를 한 번 바꿨다 돌려 센서를 깨움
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
            if md > 0 and tt >= 3000:               # 빨간 불 raw가 계속 0 → 반사광 %(모드 0)로 바꿔 달림
                md = 0
                sh = 0
                RUN_VAL[0] = VALUE0
                RUN_VAL[1] = 0
                wL, bL, wR, bR, wF, bF = VALUE0
                print("raw 모드 응답 없음 → 반사광 %(모드 0)로 전환 (VALUE0)")
            t_msg += 1000
        wait(10)
    if waited:
        wait(100)                                   # 첫 값 직후의 오래된 값 버림
    print("센서 준비됨: 좌", a, "우", b, "가운데", c,
          "(RGB 반사광)" if md < 0 else ("(빨간 불 raw)" if md else "(빨간 불 반사광 %)"))
    show("READY", a, b, c)
    if AUTO_CAL:                                    # 출발 자세에서 흰색 다시 재기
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
                wF = mF                             # 가운데도 흰 바닥 → 잰 값 그대로
            else:
                wF = wF * (mL + mR) // (wL + wR)    # 가운데가 라인 위 → 좌우와 같은 비율로
            wL, wR = mL, mR
            print("자동보정 VALUE", [wL, bL, wR, bR, wF, bF])
        else:
            print("자동보정 안 함 (좌우 센서를 흰 바닥에 두고 출발할 것) — VALUE 그대로")
    RUN_VAL[0] = [wL, bL, wR, bR, wF, bF]          # 자동보정 뒤 실제로 쓴 값
    gL, gR, gF = wL - bL, wR - bR, wF - bF

    pL, pR, pF = rd3()
    sL = (min(max(pL, bL), wL) - bL) * 100 // gL
    sR = (min(max(pR, bR), wR) - bR) * 100 // gR
    sF = (min(max(pF, bF), wF) - bF) * 100 // gF

    prev_steer = 0
    last_good = 0           # 라인이 보일 때 마지막 조향
    side = -1               # 라인이 있던 쪽 기억 (−1 왼쪽, +1 오른쪽) = 놓쳤을 때 돌 방향
    ysgn = -1               # 가운데 센서만 라인을 볼 때 라인 쪽 (좌 +)
    was_off = False         # 라인을 놓쳐 강제 회전 중
    armed = False           # 코너 예고 (앞에서 라인이 끊김)
    t_ahead = 0
    t_lost = -1
    t_step = 0
    bank_dir = 0            # 강제 회전 방향
    bank_st = ST_BANK       # 이번 강제 회전 세기
    ra_on = False           # 이번 강제 회전이 직각(직진 중 놓침)인가
    brk_on = False          # 직각 브레이크 중
    brk_dir = 0
    t_brk = -10000
    t_str0 = 0              # 이번 직진이 시작된 시각
    br_n = 0                # 같은 쪽 직각 신호를 연속으로 본 횟수
    br_last = 0
    c_ema = 0               # 곡선 판단용 회전 평균 (°/s ×1000, 좌회전 +)
    li = 0                  # 블랙박스 기록 수
    t_allw = -1             # 세 센서 모두 흰색이 시작된 시각
    t_alld = -1             # 모두 검정
    t_allg = -1             # 모두 회색
    t_log = 0
    prefer = 0              # 표시를 본 쪽 (−1 왼쪽, +1 오른쪽) — keep_until까지 그쪽 길
    snap_a0 = 0             # 90° 축 펴기의 0° 축 (몸 방향, ° 좌 +)
    snap_n = 0              # 그 평균에 넣은 횟수
    keep_until = -1.0
    mk_side = 0             # 한쪽 옆에만 검정이 보이는 중인 쪽 (표시 후보)
    mk_d = 0.0              # 그 검정이 시작된 거리(mm)
    zd = -1.0               # 양쪽 옆이 함께 검정이 된 거리(mm), 아니면 −1
    zone = False            # 속도 제한 구역에 들어왔나 (끝까지 천천히)
    side_d = -10000.0       # 옆 센서가 마지막으로 검정을 본 거리(mm)
    lost_d = 0.0            # 라인을 놓친 거리(mm)
    gap_mode = False        # 이번 놓침이 끊긴 선인가 (곧게 감)
    t_us = 0                # 초음파를 마지막으로 읽은 시각
    sw = StopWatch()

    def nrm():
        # 벽 피하기에서 선 찾기용: 좌·우 정규화 값
        a, b, c = rd3()
        return (min(max(a, bL), wL) - bL) * 100 // gL, (min(max(b, bR), wR) - bR) * 100 // gR

    while True:
        # ---- 센서 읽기 ---- #
        if md < 0:                                  # RGB 반사광
            rL = int(cL.reflection())
            rR = int(cR.reflection())
            rF = int(cF.reflection())
        elif md:                                    # 빨간 불 raw: 두 값의 차
            a = rdL(3)
            rL = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
            a = rdR(3)
            rR = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
            a = rdF(3)
            rF = a[0] - a[1] if a[0] > a[1] else a[1] - a[0]
        else:                                       # 빨간 불 반사광 %
            rL = rdL(0)[0]
            rR = rdR(0)[0]
            rF = rdF(0)[0]
        now = sw.time()
        if rL == pL and rR == pR and rF == pF and now - t_step < FORCE_MS:
            continue                                # 새 센서 값이 올 때만 제어
        pL, pR, pF = rL, rR, rF
        STAT[0] += 1
        dt = now - t_step
        t_step = now
        yr = yaw_rate()                             # 회전 속도(좌 +) — 엔코더 각도도 여기서 한 번 읽음
        d = (_YA[0] + _YA[1]) * MM_PER_DEG / 2      # 주행 거리(mm)

        nL = (min(max(rL, bL), wL) - bL) * 100 // gL   # 0 = 검정 ~ 100 = 흰색
        nR = (min(max(rR, bR), wR) - bR) * 100 // gR
        nF = (min(max(rF, bF), wF) - bF) * 100 // gF

        # ---- 자동 정지 (연습용) ---- #
        if AUTO_STOP:
            if nL > W_NORM and nR > W_NORM and nF > W_NORM:
                if t_allw < 0:
                    t_allw = now
            else:
                t_allw = -1
            if nL < BLACK_MID and nR < BLACK_MID and nF < BLACK_MID:
                if t_alld < 0:
                    t_alld = now
            else:
                t_alld = -1
            if 30 < nL < W_NORM and 30 < nR < W_NORM and 30 < nF < W_NORM:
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
        sL = (ALPHA * nL + A_COMP * sL) // 1000
        sR = (ALPHA * nR + A_COMP * sR) // 1000
        sF = (ALPHA * nF + A_COMP * sF) // 1000

        # ---- 라인이 보이나: 좌우가 흰색이어도 가운데가 방금 검정을 봤으면 라인 위 ---- #
        if PAIR:
            pair_white = nL > W_NORM and nF > W_NORM and nR > W_NORM   # 두 센서 방식: 세 센서가 모두 흰색이어야 놓침
        else:
            pair_white = nL > W_NORM and nR > W_NORM
        if nF < BLACK_MID:
            t_ahead = now
            if armed:
                armed = False
                ev3.light.on(Color.GREEN)
        ahead = now - t_ahead <= AHEAD_HOLD_MS
        if not ahead and not pair_white and not armed:
            armed = True                            # 코너 예고: 앞이 하얘짐
            ev3.light.on(Color.RED)

        # ---- Enhanced: 표시(갈림길·합류) · 속도 제한 · 끊긴 선 판정용 기억 ---- #
        on = nF < BLACK_MID                         # 가운데가 라인 위
        kL = nL < BLACK_MID
        kR = nR < BLACK_MID
        if kL or kR:
            side_d = d                              # 옆 센서가 검정을 본 마지막 거리
        one = 0                                     # 한쪽 옆만 검정 (가운데는 라인, 반대쪽은 흰색)
        if PAIR:
            on = nL < W_NORM or nF < W_NORM         # 두 센서 방식: 왼쪽·가운데가 라인을 보면 '라인 위'
            if kR and on and not kL:
                one = 1                             # 오른쪽 센서만 검정 = 오른쪽 표시·갈래·직각 신호 (왼쪽 표시는 못 봄)
        elif on and kL and nR > W_NORM:
            one = -1
        elif on and kR and nL > W_NORM:
            one = 1
        if one != mk_side:
            if mk_side != 0 and one == 0:           # 한쪽 검정이 끝남: 곧은 길에서 15~45mm였고 라인이 이어지면 표시
                n = d - mk_d
                if on and -STR_YAW * 1000 < c_ema < STR_YAW * 1000 and MARK_MIN <= n <= MARK_SPLIT:
                    prefer = mk_side
                    keep_until = d + KEEP_MM
            mk_side = one
            mk_d = d
        if on and kL and kR:                        # 양쪽 옆 + 가운데 검정: 교차로(15~25mm) 또는 속도 제한 표시(60mm)
            if zd < 0:
                zd = d
            elif d - zd >= ZONE_MM:
                zone = True
        else:
            zd = -1.0

        # ---- 오차: 세 센서로 라인 위치(mm, 좌 +)를 구함 ---- #
        dL = 100 - DFLOOR - sL
        dR = 100 - DFLOOR - sR
        dF = 100 - DFLOOR - sF
        if dL < 0:
            dL = 0
        if dR < 0:
            dR = 0
        if dF < 0:
            dF = 0
        if PAIR:
            # 두 센서로 따라가기: 평소 = 왼쪽·가운데 사이에 라인(목표 +PAIR_MM), 오른쪽 표시를 본 뒤 = 가운데·오른쪽 사이(−PAIR_MM)
            if d < keep_until and prefer > 0:
                e1, p1, e2, p2, tgt, e3, p3 = dF, 0, dR, -SENSOR_GAP_MM, -PAIR_MM, dL, SENSOR_GAP_MM
            else:
                e1, p1, e2, p2, tgt, e3, p3 = dL, SENSOR_GAP_MM, dF, 0, PAIR_MM, dR, -SENSOR_GAP_MM
            if e1 + e2 > SIDE_SEE:                  # 짝 두 센서의 무게중심 (나머지 센서의 표시·갈래는 안 섞음)
                ymm = (e1 * p1 + e2 * p2) // (e1 + e2)
                ysgn = 1 if ymm > tgt else -1
            elif e3 > SIDE_SEE:                     # 짝이 놓쳤고 나머지 하나가 봄 → 라인이 그 센서 쪽으로 넘어감
                ymm = p3
                ysgn = 1 if p3 > 0 else -1
            else:
                ymm = tgt + ysgn * SENSOR_GAP_MM    # 다 놓침: 마지막으로 본 쪽 멀리
            error = -(ymm - tgt) * 87 // 10
        else:
            if d < keep_until:                      # 표시를 본 쪽 길로: 그쪽이나 가운데가 라인을 보면 반대쪽 옆 센서는 무시
                if prefer > 0 and dR + dF > SIDE_SEE:
                    dL = 0
                elif prefer < 0 and dL + dF > SIDE_SEE:
                    dR = 0
            if dL + dR > SIDE_SEE:                  # 옆 센서가 보면 세 센서 무게중심
                ysgn = 1 if dL > dR else -1
                ymm = (dL - dR) * SENSOR_GAP_MM // (dL + dF + dR)
            elif dF > SIDE_SEE:                     # 가운데만 보면 크기 = 가운데가 하얘진 정도, 방향 = 마지막 옆
                ymm = ysgn * CF_GAIN * (100 - DFLOOR - dF) // (100 - DFLOOR)
            else:
                ymm = ysgn * SENSOR_GAP_MM
            error = -ymm * 87 // 10                 # 옆 센서 하나가 완전 검정 = ±200
        if error > SIDE_ERR:
            side = 1
        elif error < -SIDE_ERR:
            side = -1

        if not pair_white or ahead:
            # ---- 라인 보임: 조향 = 오차 × 게인 + 회전 감쇠 ---- #
            t_lost = -1
            if was_off:
                was_off = False
                prev_steer = 0
            kp_s = KP_S
            kg = KG
            if KP2 > 0:                             # 한쪽으로 오래 돌수록(곡선) KP2·KG2 쪽으로
                c_ema += (yr * 1000 - c_ema) * dt // CURVE_TAU_MS
                f = (c_ema if c_ema > 0 else -c_ema) // CURVE_YAW   # 0~1000 = 곡선 정도
                if f > 1000:
                    f = 1000
                kp_s = KP_S + (KP2_S - KP_S) * f // 1000
                if KG2 >= 0:
                    kg = KG + (KG2 - KG) * f // 1000
            steer = kp_s * error // S
            if SNAP_K:
                hd = (_YA[1] - _YA[0]) * YAW_K // 1000      # 몸 방향 (°, 좌 +) — 엔코더 각도 차
                if d < SNAP_LEARN_MM:
                    if -STR_YAW * 1000 < c_ema < STR_YAW * 1000:
                        snap_n += 1
                        snap_a0 += (hd - snap_a0) / snap_n  # 출발 뒤 곧은 선 방향 = 0° 축
                elif not (d < keep_until and prefer > 0) and -STR_YAW * 1000 < c_ema < STR_YAW * 1000:
                    ax = snap_a0 + round((hd - snap_a0) / 90) * 90
                    if -SNAP_WIN < hd - ax < SNAP_WIN:
                        steer += int(SNAP_K * (hd - ax))    # 축보다 왼쪽을 보면(+) 오른쪽으로 (블랙박스에 정수로 적게 int)
            if sL < BLACK_MID and sR < BLACK_MID:
                steer = 0                           # 교차로: 직진
            g = (kg * yr) // 1000
            if g > G_CLAMP:
                g = G_CLAMP
            elif g < -G_CLAMP:
                g = -G_CLAMP
            steer += g
            straight = -STR_YAW * 1000 < c_ema < STR_YAW * 1000
            if not straight:
                t_str0 = now                        # 곡선 중 → 직진 시간 다시 셈
            br = 0                                  # 직진 중 직각 신호: 가운데 + 한쪽 진한 검정, 반대쪽 흰색
            if straight and nF < BR_DARK:
                if nL < BR_DARK and nR > W_NORM:
                    br = -1
                elif nR < BR_DARK and nL > W_NORM:
                    br = 1
            if br != 0 and br == br_last:
                br_n += 1
            else:
                br_n = 1 if br != 0 else 0
            br_last = br
            if br_n >= 3:                           # 3번 연속일 때만
                if BR_ST:
                    steer = br * BR_ST              # 직각 쪽으로 미리 꺾기
                if BRK_MS and not brk_on and now - t_brk > 500 and now - t_str0 >= BRK_STR_MS:
                    brk_on = True                   # 긴 직선 끝 직각 → 브레이크
                    brk_dir = br
                    t_brk = now
            if ST_DEAD:
                if steer > DEAD_RAMP:
                    steer += ST_DEAD
                elif steer < -DEAD_RAMP:
                    steer -= ST_DEAD
                else:
                    steer = steer * (DEAD_RAMP + ST_DEAD) // DEAD_RAMP
            power = POWER
            last_good = steer
        else:
            # ---- 라인 놓침: 잠깐은 직전 조향, 그다음 기억한 쪽으로 강제 회전 ---- #
            t_str0 = now
            br_n = 0                                # 직각 신호 연속 횟수는 라인을 놓치면 처음부터
            br_last = 0
            if t_lost < 0:
                t_lost = now
                lost_d = d
                gap_mode = nF > W_NORM and d - side_d > GAP_SIDE_MM   # 가운데까지 완전히 흰색이고 옆 센서가 최근에 못 봤으면 끊긴 선
                #   (코너는 옆 센서가 먼저 꺾인 선을 봄. 코너 직후 10cm 뒤의 끊김도 있어서 '곧게 가는 중'은 안 따짐)
            if now - t_lost <= GAP_MS:
                steer = last_good
                power = POWER
            elif gap_mode and d - lost_d <= GAP_MM:
                steer = 0                           # 끊긴 선: 방향 그대로 곧게
                power = POWER
            else:
                if not was_off:
                    was_off = True
                    ev3.light.on(Color.YELLOW)
                    bank_dir = side
                    bank_st = ST_BANK
                    ra_on = False
                    if ST_BANK_STR and -STR_YAW * 1000 < c_ema < STR_YAW * 1000:
                        bank_st = ST_BANK_STR       # 직진 중 놓침 = 직각 → 제자리 회전
                        ra_on = RA_YAW > 0
                steer = bank_dir * bank_st
                if ra_on:                           # 직각 회전이 너무 빠르면 넘은 만큼 덜 꺾음
                    rate = -bank_dir * yr
                    if rate > RA_YAW:
                        steer = bank_dir * (bank_st - RA_KQ * (rate - RA_YAW) // 100)
                power = POWER

        delta = steer - prev_steer                  # 한 번에 너무 크게 바뀌지 않게
        if delta > MAX_STEER_DELTA:
            steer = prev_steer + MAX_STEER_DELTA
        elif delta < -MAX_STEER_DELTA:
            steer = prev_steer - MAX_STEER_DELTA
        prev_steer = steer

        if zone and power > ZONE_POWER:
            power = ZONE_POWER                      # 속도 제한 구역 (본 기록은 구역 앞에서 끝남)

        if brk_on:                                  # 직각 브레이크: 안쪽 바퀴 −100, 바깥 바퀴 BRK_OUT
            if now - t_brk >= BRK_MS:
                brk_on = False
                BRK_CMD[0] = 0
                BRK_CMD[1] = 0
            else:
                if brk_dir < 0:
                    BRK_CMD[0] = -100
                    BRK_CMD[1] = BRK_OUT
                else:
                    BRK_CMD[0] = BRK_OUT
                    BRK_CMD[1] = -100
                power = 0                           # 블랙박스: 파워 0 = 브레이크 중
        if now - t_log >= LOG_MS:                   # 블랙박스 기록
            gap = now - t_log                       # 앞 기록과의 실제 간격 (루프가 늦으면 LOG_MS보다 길다)
            t_log = now
            j = li % LOG_N * 8
            x = rL >> sh
            LOG[j] = x if x < 255 else 255
            x = rR >> sh
            LOG[j + 1] = x if x < 255 else 255
            x = rF >> sh
            LOG[j + 2] = x if x < 255 else 255
            v = steer + 128
            LOG[j + 3] = 0 if v < 0 else (255 if v > 255 else v)
            LOG[j + 4] = power if 0 <= power <= 255 else 0
            LOG[j + 5] = ((1 if (not pair_white or ahead) else 0) | (2 if ahead else 0) | (4 if pair_white else 0)
                          | (8 if was_off else 0) | (16 if side > 0 else 0) | (32 if bank_dir > 0 else 0)
                          | (64 if armed else 0) | (128 if (d < keep_until and prefer > 0) else 0))
            v = yr // 8 + 128
            LOG[j + 6] = 0 if v < 0 else (255 if v > 255 else v)
            LOG[j + 7] = gap if gap < 255 else 255
            li += 1
            STAT[1] = li
        if now - t_us >= US_MS:                     # 벽: 초음파가 US_MM 안을 보면 멈춰서 다시 확인
            t_us = now
            if ul.distance() < US_MM:
                for m in LM + RM:
                    m.brake()
                seen = 0
                for _ in range(10):                 # 약 0.1초 동안 10번 확인
                    if ul.distance() < US_MM:
                        seen += 1
                    wait(10)
                if seen > 4:                        # 10번 중 5번 이상 → 왼쪽으로 돌아 피함
                    avoid(nrm)
                    prev_steer = 0
                    was_off = False
                    t_lost = -1
                    c_ema = 0
                    t_step = t_us = sw.time()
                    continue
        steering_dc(steer, power)


# =============================== 메인 =============================== #
def line_trace(VALUE, YAW_ENC_K, POWER, KP, KP2, KG, ST_BANK, ST_BANK_STR, RA_YAW, BRK_MS, AUTO_STOP, BB_PRINT):
    # 주행 → 멈추면(정지 버튼·AUTO_STOP·오류) 모터 세우고 블랙박스 출력
    global YAW_K
    YAW_K = YAW_ENC_K
    wait(200)                   # 켜진 직후 센서 값이 자리 잡을 때까지
    print("회전 속도 = 모터 엔코더 (자이로 없음)")
    t_run = StopWatch()
    err = False
    try:
        run(VALUE, POWER, KP, KP2, KG, ST_BANK, ST_BANK_STR, RA_YAW, BRK_MS, AUTO_STOP)
    except Exception:
        err = True
        show("ERROR")           # 화면 ERROR + 빨간 불 = 오류로 멈춤 (내용은 PC 콘솔)
        ev3.light.on(Color.RED)
        raise
    finally:                    # 정지 버튼·AUTO_STOP·오류 모두 여기로
        BRK_CMD[0] = BRK_CMD[1] = 0
        for mo in LM + RM:      # 모터부터 세움
            try:
                mo.brake()
            except OSError:
                pass
        print("STAT,rule,steps,%d,ms,%d" % (STAT[0], t_run.time()))
        if BB_PRINT:
            if not err:
                show("LOG...")                      # 화면 LOG... = 기록 출력 중 = 아직 실행 중
            n = STAT[1]                             # 블랙박스: 정지 직전 2초 (sim/bb_parse.py로 해석)
            m = n if n < LOG_N else LOG_N
            print("BB,%d,%d,8,%s,new" % (LOG_MS, m, ",".join(str(x >> RUN_VAL[1]) for x in (RUN_VAL[0] or VALUE))))
            hx = "0123456789abcdef"
            s = ""
            for k in range(n - 1, n - 1 - m, -1):   # 최신 → 과거: 출력이 도중에 끊겨도 정지 직전이 남음
                j = k % LOG_N * 8
                for q in range(8):
                    b = LOG[j + q]
                    s += hx[b >> 4] + hx[b & 15]
                if len(s) >= 192:
                    print("BBD," + s)
                    s = ""
                    wait(30)                        # 출력이 밀려 잘리지 않게
            if s:
                print("BBD," + s)
            wait(200)
            if not err:
                show("DONE")


# ===================== ★ 맨 아래 한 줄만 바꾸세요 ★ ===================== #
#  VALUE        빛값 [흰, 검] × (좌, 우, 가운데) — ev3_value.py로 재서 나온 VALUE 줄(RGB 반사광 %)을 붙여 넣기
#               (고급 설정 RED_LIGHT = True면 이 값 대신 VALUE_RED·VALUE0을 씀)
#  YAW_ENC_K    모터 각도 → 몸 회전 환산 = 1000 × 바퀴 지름 ÷ (2 × 윤거 × 미끄러짐). 이 로봇(81.6mm, 176mm, 실기 turn_k 1.05) = 220
#  POWER        속도 (0~100). 기본 100. 낮추면 회전도 같이 약해진다
#  KP           직선에서 조향 세기. 크면 라인을 세게 쫓고(흔들림↑), 작으면 부드럽지만 늦게 쫓는다
#  KP2          곡선(원·급커브)에서 조향 세기. 곡선 바깥으로 밀려나면 ↑
#  KG           흔들림 잡기. 직선에서 좌우로 출렁이면 ↑, 곡선에서 덜 돌면 ↓
#  ST_BANK      곡선에서 라인을 놓쳤을 때 강제 회전 세기 (0~100). 원에서 너무 휘두르면 ↓, 급커브에서 밀려나면 ↑
#  ST_BANK_STR  직진하다 라인을 놓쳤을 때(직각) 회전 세기. 100 = 제자리 회전
#  RA_YAW       직각에서 도는 빠르기 상한 (°/s). 직각을 지나쳐 너무 돌면 ↓, 늦게 돌면 ↑
#  BRK_MS       긴 직선 끝 직각에서 브레이크 거는 시간 (ms). 0 = 브레이크 끔
#  AUTO_STOP    연습 = True (라인을 오래 잃으면 스스로 멈춤) / 대회 = False
#  BB_PRINT     멈출 때 블랙박스(마지막 2초) 출력. False면 멈추자마자 바로 끝남
line_trace(VALUE=[31, 4, 44, 6, 30, 4], YAW_ENC_K=220, POWER=49, KP=0.182, KP2=0.388, KG=124, ST_BANK=71, ST_BANK_STR=100, RA_YAW=258, BRK_MS=30, AUTO_STOP=True, BB_PRINT=True)
