from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Button, Color
from pybricks.tools import wait, StopWatch

# elf_base_side (2026-11-01) = 처음 받은 원본 코드(elf_base.py)에 '바깥 센서가 검은색을 보면 그쪽으로'를 더함
#  (센서를 원래 간격 24.2mm에서 양쪽 반 칸씩 넓힌 로봇 기준 — 가운데 센서가 선 위면 바깥 센서가 갈림길 표시 위를 지남)
#  바꾼 것은 parameter의 (추가) 묶음, 기억하는 것의 (추가) 줄들, pid_control의 (추가)·(바꿈) 줄들뿐 — 나머지는 원본 그대로
#   0) (바꿈) 선 따라가기: 원본은 좌우 바깥 센서 차이(kp × (좌 − 우))로 따라가서, 센서를 넓히면 바깥 센서 하나를 선에 걸친 채
#      선에서 약 22mm 비켜 달림(시뮬) → 표시가 센서 밖. 이제 가운데 센서가 선 한쪽 가장자리 안쪽(선 중심에서 약 3.5mm)을
#      따라가서 양쪽 바깥 센서가 표시 위를 지난다. 어느 쪽 가장자리인지는 바깥 센서가 선을 본 쪽으로 정함
#   1) 가운데가 선에서 벗어났는데 바깥 센서가 검은색이면 그쪽으로 세게 돈다 (곡선·코너)
#   2) 갈림길 표시(바깥 센서 한쪽만 짧게 검은색, 선은 그대로 이어짐)를 보면 MARK_KEEP 동안 (규정: 갈림길은 표시 100mm 이상 뒤):
#      표시 쪽 선 가장자리를 따라감 (반대쪽 가장자리를 타고 있었으면 선 중심을 넘어 갈아탐)
#      → 갈림길에서 그 가장자리가 그대로 표시 쪽 갈래로 이어짐.
#      반대쪽 바깥 센서는 무시(다른 갈래·합류하는 선으로 안 감), 선을 잃으면 표시 쪽으로 돈다

# Create your objects here.
ev3 = EV3Brick()
ev3.speaker.beep()

######################################### device setting #########################################
'''
좌상(lmu, A, -), 좌하(lmd, B, +), 우상(rmu, C, +), 우하(rmd, D, -)
모터 방향은 main_db.py와 같다 (원래 main.py와 반대). 출발하자마자 뒤로 가면 Direction을 원래대로
같은 쪽 위·아래 모터에는 늘 같은 dc를 준다 (lm·rm)
'''
lmu = Motor(Port.A, Direction.COUNTERCLOCKWISE) # 좌측위모터
lmd = Motor(Port.B)                             # 좌측아래모터
rmu = Motor(Port.C)                             # 우측위모터
rmd = Motor(Port.D, Direction.COUNTERCLOCKWISE) # 우측아래모터
lc = ColorSensor(Port.S1)                       # 좌측컬러센서
cc = ColorSensor(Port.S2)                       # 중앙컬러센서
rc = ColorSensor(Port.S3)                       # 우측컬러센서
ul = UltrasonicSensor(Port.S4)                  # 초음파센서

########################################### parameter ############################################

# 로봇 치수와 평지 속도
WHEEL = 81.6                        # 바퀴 지름(mm)
AXLE = 176                          # 좌우 바퀴 간격(mm)
MM_PER_DEG = 3.1416 * WHEEL / 360   # 바퀴 1도에 가는 거리(mm)
V_SLOPE = 8.89                      # 평지 속도(mm/s) = V_SLOPE × (dc − DC0)
DC0 = 9.6                           # 실측: dc 50 → 359 mm/s, dc 70 → 536 mm/s

# 오르막: 거의 곧게 가는데 양쪽 바퀴가 평지 속도보다 많이 느린 채 이어지면 오르막으로 보고,
# 속도를 되찾을 때까지 모자란 만큼 dc를 보탠다 (브릭 불빛 주황)
UP_ON = 0.7                         # 평지 속도의 이 배보다 느리면 오르막. 얼마나 이어져야 하나:
UP_CRUISE_MS = 50                   #  평지 속도로 달리던 중이면 이만큼(ms) → 산 중턱에서 멈칫하지 않는다
UP_ON_MS = 400                      #  출발·코너 직후면 이만큼 (가속 중이라 느린 것과 구분. 가속은 0.3초 안에 끝난다)
UP_STALL = 0.3                      #  그때라도 평지 속도의 이 배보다 느리면(거의 멈춤)
UP_STALL_MS = 150                   #  이만큼만 (출발 때 이만큼 느린 건 0.05초뿐)
UP_OFF = 0.85                       # 평지 속도의 이 배보다 빨라진 채
UP_OFF_MS = 200                     #  이만큼 이어지면 오르막 끝 (평지 속도를 넘으면 바로 끝)
K_BOOST = 0.15                      # 모자란 속도 1 mm/s마다 보탤 dc. 산에서 멈추면 ↑, 덜컥거리면 ↓

# 내리막: 오르막이 끝난 뒤 DOWN_MM 동안 두 바퀴 평균이 평지 속도 × DOWN_SPEED를 넘으면,
# 넘친 만큼 dc를 줄인다. 브레이크(거꾸로)까지 건다 (브릭 불빛 빨강)
DOWN_MM = 600                       # 내리막으로 보는 거리(mm). 규정: 산 빗변 30 cm 이상
DOWN_SPEED = 0.9                    # 내리막이 아직 빠르면 ↓(0.8), 너무 느리면 ↑(1.0)
K_DOWN = 0.5                        # 넘친 속도 1 mm/s마다 줄일 dc. 내리막이 아직 빠르면 ↑, 덜컥거리면 ↓
DOWN_BRAKE = 20                     # 거꾸로 줄 수 있는 dc 한도. 0이면 힘만 빼고 브레이크는 안 건다

# 선을 잃었을 때(세 센서 모두 흰색): 바로 전에 바깥 센서가 검은색을 봤으면 코너, 아니면 끊긴 선
# 코너면 마지막으로 검은색을 본 쪽으로 돌고(이탈 회전), 끊긴 선이면 곧게 간다
RECENT = 40                         # 바깥 센서가 검은색을 본 뒤 이 거리(mm) 안에 잃으면 코너
GAP_HOLD = 150                      # 끊긴 선은 이 거리(mm)까지 곧게 기다린다 (규정: 끊김 ≤ 10 cm). 넘으면 코너처럼 돈다
# 이탈 회전으로도 선이 안 나오면: 1) TURN_MAX까지 돈다
#  → 2) REC_BACK만큼만 되돌아 선 쪽으로 겨눈다 (도는 동안 로봇이 옆으로 비켜 선 만큼)
#  → 3) SEARCH_MM까지 곧게 가며 찾는다 → 그래도 없으면 그 자리에서 1)부터 다시 (같은 쪽으로)
TURN_MAX = 90                       # 1) 회전 한계(실제 각도). 새 선과 나란해질 때 되돌아 돌기 시작하게 맞춘다
                                    #    보통 직각에서도 선을 찾기 전에 되돌아 돌면 ↑, 나란한 걸 넘어 더 돌면 ↓
REC_BACK = 30                       # 2) 되돌아 돌 양(실제 각도). TURN_MAX의 1/3쯤 — TURN_MAX를 바꾸면 같은 비율로
                                    #    곧게 가도 선과 나란히 지나치면 ↑, 선을 넘어 반대쪽으로 벗어나면 ↓
SEARCH_MM = 150                     # 3) 곧게 가며 찾는 거리(mm). 끊김(최대 10 cm)보다 길게
CONFIRM = 40                        # 1)~3) 중에 본 선을 이 거리(mm) 안에 돌던 쪽으로 다시 잃으면 끊긴 선의 조각
                                    #  → 하던 것을 처음 기준 그대로 이어간다 (조각마다 기준을 새로 잡으면 크게 돈다)
turn_k = 2                          # 엔코더로 계산한 각도 ÷ 실제 각도 (바퀴가 미끄러져 크게 나온다). 보정(calibrate)이 재서 바꾼다

# (추가) 바깥 센서가 검은색을 보면 그쪽으로 세게 돈다 — 원래 조향 kp × (좌 − 우)는 가장 커도 ±18이라,
#  바퀴 4개가 바닥에 끌려 (좌우 dc 차 약 25까지는 안 돎) 거의 못 돈다
SIDE_TH = 60                        # 가운데가 CENTER_OFF보다 밝을 때(선에서 벗어남) 바깥 센서가 이보다 어두우면 …
SIDE_ST = 25                        #  … 어두운 만큼 그쪽으로 조향을 더한다 (완전히 검은색이면 ±SIDE_ST). 덜 돌면 ↑, 지그재그면 ↓
CENTER_OFF = 50                     #  가운데가 선 위일 때 바깥 검은색은 표시일 수 있어서 바로 돌지 않는다
# (바꿈) 선 따라가기: 가운데 센서를 선 가장자리 안쪽(정규화 CV_T)에 둔다. 원본의 kp·kd(pid_control 인자)는 이제 안 씀
CV_T = 16                           # 가운데 센서 목표 (선 중심이면 약 5, 선 가장자리면 50) → 선 중심에서 약 3.5mm
KC = 0.7                            # 목표에서 1 벗어날 때 조향. 좌우로 출렁이면 ↓, 곡선에서 밀려나면 ↑
KC_MARK = 0.45                       #  표시 뒤 가장자리 위(CV_MARK)에서는 센서 값이 위치에 더 민감해서 낮춤
KDC = 1.1                           # 변화(C_N 루프 ≈ 19ms 사이)에 곱하는 값. 출렁이면 ↑, 덜덜 떨면 ↓
C_N = 6
CV_A = 0.5                          # 가운데 값 거르기 (루프마다 새 값 쪽으로 이만큼, 약 10ms 평균 — 1칸 흔들림에 조향이 안 뒤집히게)
LOST_MM = 12                        # 세 센서가 모두 흰색이 이 거리(mm) 이어져야 선을 잃은 것 (가장자리를 따라가다 잠깐 넘어간 것은
                                    #  가장자리 따라가기가 바로 되돌림 — 원본은 바로 잃은 것으로 봄)
LOST_CV = 75                        # 가운데가 이보다 밝고 바깥 둘이 71보다 밝으면 선을 잃은 것 (원본은 셋 다 71 — 가장자리를 따라가면
                                    #  가운데가 71 근처를 오가서 잃은 것으로 잘못 봄)
EDGE_TH = 70                        # 가운데가 선 밖일 때 바깥 센서가 이보다 어두우면 그쪽에 선 → 따라갈 가장자리를 정함
EDGE_MAX = 60                       # 가장자리 따라가기 조향 한도 (가운데가 선 밖으로 나가도 제자리 회전까지는 안 감 — 크게 출렁이지 않게)
ST_DEAD = 20                        # 바퀴 4개 바닥 끌림 문턱 보정: 조향에 보탬 (좌우 dc 차 약 25까지는 안 돎)
DEAD_RAMP = 8                       #  조향이 이보다 작으면 보정도 그 비율만큼
# (추가) 갈림길 표시 (규정: 15×30mm, 선에서 15mm, 갈림길 100mm 이상 앞, 짧은 갈래 쪽) → 그쪽 갈래로
MARK_TH = 60                        # 한쪽 바깥 센서만 이보다 어둡고(다른 쪽은 흰색) 그 길이가 MARK_MIN ~ MARK_MAX(mm),
MARK_MIN = 10                       #  그동안 가운데가 선을 조금이라도 보고(71 밑) 거의 곧게(MARK_TURN° 안) 갔으면 표시 후보
MARK_MAX = 55
MARK_TURN = 15
MARK_GAP = 10                       # 표시 후보 뒤 이 거리(mm) 안에 같은 쪽이 다시 어두워지면 같은 표시가 이어진 것 (끝자락 값이 문턱을 오르내림)
MARK_CONFIRM = 30                   # 그 뒤 선을 잃지 않고 이만큼(mm) 더 가면 표시 (코너는 꺾인 선을 지난 뒤 곧 선을 잃음)
MARK_KEEP = 400                     # 표시를 본 뒤 이 거리(mm) 동안 표시 쪽 갈래로
CV_MARK = 35                        #  그동안 가운데 센서 목표: 표시 쪽 선 가장자리 위 (50 = 센서 반이 선) — 갈림길에서 그 가장자리가
TGT_RATE = 1.0                      #   갈래로 이어짐. 목표는 1mm 갈 때마다 이만큼씩만 바꿈 (갑자기 바꾸면 크게 꺾여 선을 놓침)
CROSS_ST = 35                       #  반대쪽 가장자리를 타고 있었으면 이 조향으로 표시 쪽으로 넘어감 (선 중심을 지나면 그쪽 가장자리로) …
CROSS_MM = 60                       #  … 이 거리(mm)까지
BRANCH = False                      #  True면 표시 쪽 센서가 갈래를 볼 때 가운데가 갈래를 찾을 때까지 돌기도 함 (가장자리 따라가기로 충분하면 False)
BRANCH_ST = 80                      # 갈래로 돌 때 조향 (100 = 제자리). 갈래를 지나쳐 버리면 ↑, 너무 크게 돌면 ↓
BRANCH_MAX = 100                    # 이만큼(실제 각도) 돌아도 갈래를 못 찾으면 원래 따라가기로

# 장애물 회피
BLACK_LIMIT = 1500                  # move_black 안전 한도: 바퀴가 이만큼(도, 약 1 m) 돌도록 검은색을 못 만나면 멈춘다

############################################ function ############################################

def normalizing(reflect_list):
    # 센서마다 흰색 → 100, 검은색 → 0 으로 바꾸고, 0~100 밖은 자른다
    raw = (lc.reflection(), cc.reflection(), rc.reflection())
    out = []
    for i in range(3):
        white = reflect_list[2 * i]
        black = reflect_list[2 * i + 1]
        span = white - black
        if span < 1:
            span = 1                                # 잘못된 보정값으로 0 나누기 방지
        v = (raw[i] - black) * 100 / span
        out.append(max(0, min(100, v)))
    return out[0], out[1], out[2]

def robot_angle():
    # 로봇이 돈 각도(도, 오른쪽으로 돌면 +) = 좌우 바퀴가 간 거리 차 ÷ 바퀴 간격
    # 바퀴가 미끄러져서 실제 각도의 turn_k배쯤으로 나온다
    return (lmu.angle() - rmu.angle()) * MM_PER_DEG / AXLE * 57.2958

def calibrate(angle=30, power=30):    # (좌우로 훑는 각도, 도는 파워)
    # 선 위에 놓고 실행: 제자리에서 좌우로 angle도씩 훑으며 센서마다 가장 밝은 값(흰색)·가장 어두운 값(검은색)을 잰다
    # 센서가 선을 다 못 지나가면 angle ↑, 검은색 값이 덜 검게 나오면(너무 빨리 훑어서) power ↓
    # 덤으로 turn_k도 잰다: 왼쪽으로 훑을 때 바깥 두 센서가 선 위를 지나는 각도 차이는
    # 실제로는 2 × atan(24.2 / 164) = 16.8° (센서 간격 24.2 mm, 바퀴축에서 센서까지 164 mm) → 계산 각도 차이 ÷ 16.8
    global turn_k
    lo = [100, 100, 100]
    hi = [0, 0, 0]
    dark_a = [0, 0, 0]                              # 왼쪽으로 훑을 때 센서마다 가장 어두웠던 각도
    dark_v = [100, 100, 100]
    for target in (angle, -angle, 0):
        sign = 1 if target > robot_angle() else -1  # 오른쪽으로 돌면 각도가 커진다
        while (target - robot_angle()) * sign > 0:
            steering_drive(power, 100 * sign)       # 제자리 회전
            raw = (lc.reflection(), cc.reflection(), rc.reflection())
            a = robot_angle()
            for i in range(3):
                lo[i] = min(lo[i], raw[i])
                hi[i] = max(hi[i], raw[i])
                if target < 0 and raw[i] < dark_v[i]:
                    dark_v[i] = raw[i]
                    dark_a[i] = a
    stop()
    k = (dark_a[0] - dark_a[2]) / 16.8
    print('turn_k (계산 각도 / 실제 각도) =', round(k, 2))
    if 1 <= k <= 3:
        turn_k = k                                  # 이상하면(선을 제대로 못 훑음) 기본값 그대로
    return [hi[0], lo[0], hi[1], lo[1], hi[2], lo[2]]   # 좌백, 좌검, 중백, 중검, 우백, 우검

def lm(power):
    lmu.dc(power)
    lmd.dc(power)

def rm(power):
    rmu.dc(power)
    rmd.dc(power)

def stop():
    lmu.brake()
    lmd.brake()
    rmu.brake()
    rmd.brake()

# steering_drive()가 기억하는 것 (오르막·내리막)
uphill = False                  # 지금 오르막이라 힘을 보태는 중인가
cruise = False                  # 평지 속도로 달리던 중인가 (출발·코너 직후엔 아님)
up_cond = False                 # 오르막 시작(또는 끝) 조건이 지난번에도 맞았나
up_clock = StopWatch()          # 그 조건이 이어진 시간을 잰다
down_end = -10000               # 이 거리(mm)까지는 내리막으로 본다 (오르막이 끝날 때 정한다)
shown = ''                      # 지금 브릭 불빛 (초록 평소 · 주황 오르막 보태기 · 빨강 내리막 줄이기)

def flat_speed(dc):
    # 이 dc면 평지에서 나올 바퀴 속도(mm/s). 거꾸로 돌면 음수
    if dc > DC0:
        return V_SLOPE * (dc - DC0)
    if dc < -DC0:
        return V_SLOPE * (dc + DC0)
    return 0

# dc()함수를 -100~100의 조향값으로 제어하는 함수
def steering_drive(power, steering):
    # 함수 밖의 변수를 고쳐 쓴다 (위 「steering_drive()가 기억하는 것」)
    global uphill, cruise, up_cond, down_end, shown
    steering = max(-100, min(100, steering))
    if -100 > steering:
        st_B = -power
        st_C = power
    elif -100 <= steering < 0:
        st_B = ((power * 2) / 100) * steering + power
        st_C = power
    elif 0 == steering:
        st_B = power
        st_C = power
    elif 0 < steering <= 100:
        st_B = power
        st_C = (-(power * 2) / 100) * steering + power
    elif 100 < steering:
        st_B = power
        st_C = -power

    # 오르막에서 힘이 모자라면 더 주고, 산을 넘어 내려갈 때는 평지 속도를 넘지 않게 덜 준다 (parameter의 오르막·내리막)
    need_l = flat_speed(st_B)                       # 이 dc면 평지에서 나올 바퀴 속도(mm/s)
    need_r = flat_speed(st_C)
    real_l = lmu.speed() * MM_PER_DEG               # 지금 바퀴 속도(mm/s)
    real_r = rmu.speed() * MM_PER_DEG

    # 오르막인가: 거의 곧게 갈 때만 판단한다
    was_up = uphill
    straight = -30 <= steering <= 30 and st_B > 0 and st_C > 0     # 거의 곧게 (코너 회전이 아님)
    if straight:
        if not uphill and real_l > need_l * UP_OFF and real_r > need_r * UP_OFF:
            cruise = True                           # 평지 속도로 달리는 중 → 이제 느려지면 가속 탓이 아니다
        if uphill:
            cond = real_l > need_l * UP_OFF and real_r > need_r * UP_OFF   # 속도를 되찾았다 → 오르막 끝?
        else:
            cond = real_l < need_l * UP_ON and real_r < need_r * UP_ON     # 많이 느리다 → 오르막 시작?
        if cond and not up_cond:
            up_clock.reset()                        # 조건이 막 맞기 시작함 → 시간 재기
        up_cond = cond
        if uphill:
            wait_ms = UP_OFF_MS
        elif cruise:
            wait_ms = UP_CRUISE_MS                  # 달리다 느려졌다 → 거의 바로
        elif real_l < need_l * UP_STALL and real_r < need_r * UP_STALL:
            wait_ms = UP_STALL_MS                   # 출발·코너 직후라도 거의 멈췄다 → 짧게
        else:
            wait_ms = UP_ON_MS
        if cond and up_clock.time() >= wait_ms:
            uphill = not uphill                     # 충분히 이어졌다 → 오르막 시작 / 끝
            up_cond = False
    else:
        cruise = False                              # 코너·회전 → 다시 평지 속도에 이를 때까지는 천천히 판단
        up_cond = False                             # 코너·회전 중엔 판단을 멈춘다 (오르막이었으면 그대로 둔다)
    if uphill and real_l + real_r > need_l + need_r:
        uphill = False                              # 평지 속도를 넘었다 = 꼭대기를 넘어 내려가기 시작 → 바로 끝 (조향과 상관없이)

    # 오르막이 막 끝났으면 여기서부터 DOWN_MM은 내리막
    d = (lmu.angle() + rmu.angle()) / 2 * MM_PER_DEG    # 주행 거리(mm)
    if was_up and not uphill:
        down_end = d + DOWN_MM

    # 오르막이면 모자란 만큼 보태고, 내리막이면 넘친 만큼 줄인다
    color = Color.GREEN
    if uphill:
        color = Color.ORANGE
        if straight:
            st_B = min(100, st_B + K_BOOST * max(0, need_l - real_l))
            st_C = min(100, st_C + K_BOOST * max(0, need_r - real_r))
    elif d < down_end:
        over = (real_l + real_r - (need_l + need_r) * DOWN_SPEED) / 2  # 두 바퀴 평균이 지킬 속도를 넘친 만큼(mm/s)
        if over > 0:
            cut = K_DOWN * over
            st_B = max(min(st_B, -DOWN_BRAKE), st_B - cut)  # 줄이되 -DOWN_BRAKE 밑으로는 안 내린다 (원래 그 밑이면 그대로)
            st_C = max(min(st_C, -DOWN_BRAKE), st_C - cut)
            color = Color.RED
    if color != shown:
        ev3.light.on(color)                         # 바뀔 때만 켠다
        shown = color

    lm(st_B)
    rm(st_C)

# pid_control()이 기억하는 것 (선을 잃었을 때)
#  mode: 'line' 선 따라가기 / 'gap' 끊긴 선, 곧게 / 'off' 이탈 회전 / 'back' 조금 되돌아 돌기 / 'search' 곧게 가며 찾기
#  선을 잃으면 'gap' 또는 'off'. 'gap'이 GAP_HOLD를 넘으면 'off' → 'back' → 'search' → 다시 'off' … 선이 보이면 언제든 'line'
last_error = 0                      # 지난번 error (kd로 변화량을 본다)
line = ''                           # 바깥 센서가 마지막으로 검은색을 본 쪽 ('l' / 'r')
line_d = -10000                     # 바깥 센서가 마지막으로 조금이라도 어두웠던 거리(mm)
mode = 'line'
lost_d = 0                          # 선을 잃은 거리(mm). 'search'에서는 곧게 가기 시작한 거리
off_a = 0                           # 이탈 회전을 시작한 방향(도)
off_sign = 1                        # 이탈 회전 방향 (오른쪽 1, 왼쪽 -1)
found_d = -10000                    # 1)~3) 중에 선이 다시 보인 거리(mm)
rec_mode = ''                       # 그때 하던 것 ('off' / 'back' / 'search'), 아니면 ''
mark = ''                           # (추가) 지금 따르는 갈림길 표시 쪽 ('l' / 'r'), 없으면 ''
mark_d = -10000                     # (추가) 그 표시를 본 거리(mm)
side_run = ''                       # (추가) 지금 한쪽 바깥 센서만 검은 중인 쪽
side_d0 = 0                         # (추가) 그 검은색이 시작된 거리(mm)
side_a0 = 0                         # (추가)  그때 로봇 각도
side_cv = 0                         # (추가)  그동안 가운데 센서가 가장 밝았던 값
pend = ''                           # (추가) 표시 후보 쪽 (MARK_CONFIRM 더 가면 표시)
pend_d = 0                          # (추가)  그 후보가 끝난 거리(mm)
pend_s0 = 0                         # (추가)  그 후보의 시작 거리·각도·가운데 값 (같은 표시가 이어지면 되살림)
pend_a0 = 0
pend_cv = 0
br_a0 = 0                           # (추가) 갈래로 돌기 시작한 각도
br_white = False                    # (추가)  돌다가 가운데가 흰색(옛 선을 벗어남)을 봤나
edge = 1                            # (바꿈) 따라가는 가장자리: 1 = 로봇이 선 중심 오른쪽(오른쪽 가장자리), −1 = 왼쪽
cvf = -1.0                          # (바꿈) 거른 가운데 값 (−1 = 아직 안 읽음 → 첫 값으로 시작)
c_hist = [0.0] * C_N                # (바꿈) 지난 C_N 루프의 오차 (미분용)
c_i = 0
cross_d = -1                        # (추가) 표시 쪽 가장자리로 넘어가기 시작한 거리(mm), 아니면 −1
cross_min = 100                     # (추가)  그동안 가운데가 가장 어두웠던 값 (선 중심을 지나면 다시 밝아짐)
white_d = -1                        # (추가) 세 센서가 모두 흰색이 시작된 거리(mm), 아니면 −1
cv_tgt = CV_T                       # (추가) 지금 가운데 센서 목표 (CV_T ↔ CV_MARK 사이를 천천히 오감)
tgt_d = 0                           # (추가)  목표를 마지막으로 바꾼 거리(mm)

def pid_control(st, speed, kp, kd, dec):    # (이탈후 조향값, speed, kp, kd, 감속값)
    # 함수 밖의 변수를 고쳐 쓴다 (위 「pid_control()이 기억하는 것」)
    global last_error, line, line_d, mode, lost_d, off_a, off_sign, found_d, rec_mode
    global mark, mark_d, side_run, side_d0, side_a0, side_cv, pend, pend_d, br_a0, br_white
    global pend_s0, pend_a0, pend_cv
    global edge, cvf, c_i, cross_d, cross_min, cv_tgt, tgt_d, white_d
    respeed = speed
    # 라인트레이싱 - PID control
    lv, cv, rv = normalizing(reflect_list)
    d = (lmu.angle() + rmu.angle()) / 2 * MM_PER_DEG    # 주행 거리(mm) = 좌우 바퀴 평균
    a = robot_angle()                                   # 로봇이 돈 각도(도, 오른쪽 +)

    lv0, rv0 = lv, rv                                   # (추가) 가리기 전 값 (따라갈 가장자리 정하기용)
    # (추가) 표시를 본 뒤 MARK_KEEP 동안은 반대쪽 바깥 센서를 흰색으로 본다 (다른 갈래·합류하는 선 쪽으로 가지 않게)
    keep = mark != '' and d - mark_d < MARK_KEEP
    if keep and mark == 'l':
        rv = 100
    elif keep and mark == 'r':
        lv = 100
    # (추가) 갈림길 표시 찾기: 한쪽 바깥 센서만 짧게 검은색, 그동안 가운데는 선 위, 그 뒤에도 선이 이어짐
    one = 'l' if (lv < MARK_TH and rv > 71) else ('r' if (rv < MARK_TH and lv > 71) else '')
    if one == side_run:
        side_cv = max(side_cv, cv)
    else:
        if (side_run != '' and one == '' and mode == 'line' and MARK_MIN <= d - side_d0 <= MARK_MAX
                and abs(a - side_a0) < MARK_TURN * turn_k and max(side_cv, cv) < 71):
            pend = side_run                         # 표시 후보
            pend_d = d
            pend_s0 = side_d0
            pend_a0 = side_a0
            pend_cv = max(side_cv, cv)
        side_run = one
        side_d0 = d
        side_a0 = a
        side_cv = cv
    if pend != '':
        if one == pend and d - pend_d < MARK_GAP:
            side_run = pend                         # 같은 쪽이 바로 다시 어두움 → 같은 표시가 이어짐 (후보를 되돌려 길이를 계속 잼)
            side_d0 = pend_s0
            side_a0 = pend_a0
            side_cv = pend_cv
            pend = ''
        elif (lv > 71 and cv > 71 and rv > 71) or one != '':
            if mark == pend and d - mark_d < MARK_CONFIRM + 5:
                mark = ''                           # 후보로 옮겨 타던 것도 취소
            pend = ''                               # 곧 선을 잃음(코너) 또는 또 검은색 → 표시 아님
        elif d - pend_d >= MARK_CONFIRM:
            mark = pend                             # 표시 맞음 → MARK_KEEP 동안 그쪽 갈래로
            mark_d = pend_d
            pend = ''
    keep = mark != '' and d - mark_d < MARK_KEEP
    if pend != '' and not keep:
        mark = pend                                 # 후보부터 표시 쪽 가장자리로 옮겨 탐 (갈림길까지 100mm뿐) — 코너면 위에서 취소
        mark_d = d
        keep = True
        if mark == 'l':
            rv = 100
        else:
            lv = 100
    msign = -1 if mark == 'l' else 1

    # (추가) 표시 쪽 갈래로 돌기: 가운데가 옛 선을 벗어났다(흰색)가 갈래(검은색)를 찾을 때까지
    if mode == 'branch':
        if cv > 71:
            br_white = True
        if (br_white and cv < 40) or (a - br_a0) * msign > BRANCH_MAX * turn_k:
            mode = 'line'                           # 갈래를 찾음 (또는 못 찾음) → 원래 따라가기로
            mark = ''
            keep = False
            last_error = 0
        else:
            steering_drive(speed - dec, BRANCH_ST * msign)
            return
    elif BRANCH and keep and mode == 'line' and (lv if mark == 'l' else rv) < MARK_TH:
        mode = 'branch'                             # 표시 쪽 바깥 센서가 갈래를 봄 → 그쪽으로 돌기 시작
        br_a0 = a
        br_white = cv > 71
        line = mark
        line_d = d
        steering_drive(speed - dec, BRANCH_ST * msign)
        return

    error = (lv + cv) - (cv + rv)                       # 선이 왼쪽 센서 쪽이면 − (왼쪽으로 돈다), 오른쪽이면 +
    # (바꿈) 가운데 센서로 선 가장자리 안쪽을 따라간다
    if cv > CENTER_OFF and lv0 < EDGE_TH and lv0 < rv0 - 10:
        edge = 1                                        # 가운데는 선 밖, 왼쪽 센서 쪽에 선 → 로봇은 선 오른쪽
    elif cv > CENTER_OFF and rv0 < EDGE_TH and rv0 < lv0 - 10:
        edge = -1
    if cvf < 0:
        cvf = cv
    cvf += (cv - cvf) * CV_A
    want = CV_MARK if (keep and edge == msign and cross_d < 0) else CV_T
    step = abs(d - tgt_d) * TGT_RATE                    # 목표는 천천히 바꿈
    tgt_d = d
    cv_tgt += max(-step, min(step, want - cv_tgt))
    e = cvf - cv_tgt                                    # + = 너무 밝음 = 선 중심에서 멀어짐 → 선 쪽으로
    old = c_hist[c_i]
    c_hist[c_i] = e
    c_i = c_i + 1 if c_i + 1 < C_N else 0
    if not keep:
        cross_d = -1
    elif edge != msign and cross_d < 0:
        cross_d = d                                     # 표시가 반대쪽 → 선 중심을 넘어 표시 쪽 가장자리로 갈아탄다
        cross_min = cv
    if cross_d >= 0:
        cross_min = min(cross_min, cv)
        if cv > cross_min + 6 or d - cross_d > CROSS_MM:
            edge = msign                                # 선 중심을 지남(다시 밝아짐) → 이제 표시 쪽 가장자리
            cross_d = -1
            for i in range(C_N):
                c_hist[i] = e                           # 미분이 튀지 않게
        steering = msign * CROSS_ST
    else:
        steering = -edge * ((KC_MARK if keep else KC) * e + KDC * (e - old))
        steering = max(-EDGE_MAX, min(EDGE_MAX, steering))
    if steering > DEAD_RAMP:                            # 바닥 끌림 문턱 보정
        steering += ST_DEAD
    elif steering < -DEAD_RAMP:
        steering -= ST_DEAD
    else:
        steering = steering * (DEAD_RAMP + ST_DEAD) / DEAD_RAMP
    if cv > CENTER_OFF:                                 # (추가) 가운데가 선에서 벗어남 + 바깥 센서 검은색 → 그쪽으로 세게
        steering += SIDE_ST * (max(0, SIDE_TH - rv) - max(0, SIDE_TH - lv)) / SIDE_TH

    # 라인 이탈여부 판단: 세 센서가 모두 흰색(71 넘게)이면 선을 잃은 것
    allw = lv > 71 and cv > LOST_CV and rv > 71         # (바꿈) 가운데는 LOST_CV
    if not allw:
        white_d = -1
    elif white_d < 0:
        white_d = d
    if allw and (mode != 'line' or d - white_d >= LOST_MM):   # (바꿈) LOST_MM 이어져야 잃은 것
        # 모드 정하기
        if (mode == 'line' and rec_mode != '' and d - found_d < CONFIRM
                and (-1 if line == 'l' else 1) == off_sign):
            mode = rec_mode                         # 끊긴 선 조각을 잠깐 봤다 → 하던 것 이어가기 (처음 기준 방향·거리 그대로)
        elif mode == 'line':                        # 방금 잃었다: 코너인가 끊긴 선인가 한 번만 판정
            lost_d = d
            off_sign = -1 if line == 'l' else 1     # 돌 쪽 = 바깥 센서가 마지막으로 검은색을 본 쪽
            if d - line_d <= RECENT:
                mode = 'off'                        # 직전에 바깥 센서가 검은색을 봤다 → 코너
                off_a = a
            elif keep or cvf > 40:
                mode = 'off'                        # (추가) 가장자리에서 천천히 밀려나 잃음 → 따라가던 가장자리 반대쪽(선 쪽)으로
                off_sign = -edge
                off_a = a
            else:
                mode = 'gap'                        # 아니면 끊긴 선
        if mode == 'gap' and d - lost_d > GAP_HOLD:
            mode = 'off'                            # 끊긴 선 너머가 너무 오래 안 나온다 → 코너처럼 돈다
            off_a = a
        if mode == 'search' and d - lost_d > SEARCH_MM:
            mode = 'off'                            # 3)에서도 없다 → 이 자리에서 1)부터 다시
            off_a = a
        if mode == 'off' and (a - off_a) * off_sign > TURN_MAX * turn_k:
            mode = 'back'                           # 1) 이만큼 돌아도 없다 → 2) 조금 되돌아 선 쪽으로 겨눈다
        if mode == 'back' and (a - off_a) * off_sign < (TURN_MAX - REC_BACK) * turn_k:
            mode = 'search'                         # 2) REC_BACK만큼 되돌았다 → 3) 곧게 가며 찾는다
            lost_d = d

        # 모드대로 조향
        if mode == 'gap' or mode == 'search':
            steering = 0                            # 방향 그대로 곧게
        else:
            respeed = respeed - dec
            if mode == 'off':
                steering = st * off_sign            # 이탈: 마지막으로 본 쪽으로 회전
            else:
                steering = -st * off_sign           # 'back': 반대로 조금 되돌아 돈다
    else:                                           # 선이 보인다 → 선 따라가기
        if mode == 'off' or mode == 'back' or mode == 'search':
            found_d = d                             # 찾던 중 선이 보였다 → 조각인지 잠깐 지켜본다
            rec_mode = mode
            if mode != 'search':
                edge = -off_sign if mode == 'off' else off_sign   # (추가) 돌다가 찾은 선은 도는 쪽에서 다가옴 → 로봇은 그 반대편
                cvf = cv
                for i in range(C_N):
                    c_hist[i] = cv - cv_tgt
        elif mode == 'gap':
            rec_mode = ''
        respeed = speed
        mode = 'line'
    # steering_drive() 함수로 구동
    steering_drive(respeed, steering)

    # 두개의 컬러센서 중 어느것이 검은색을 측정하였는가? (바깥 센서 47 밑) → 선을 잃으면 그쪽으로 돈다
    if lv < 47 or rv < 47:
        if lv < 47:
            line = 'l'
        else:
            line = 'r'
    # 바깥 센서가 조금이라도 어두웠던(71 밑) 거리: 코너인지 끊긴 선인지 가를 때 쓴다
    # (빨리 지나가는 코너에선 가로선을 흐리게만 볼 수 있다 → 애매하면 원래처럼 도는 쪽으로)
    if lv < 71 or rv < 71:
        line_d = d

    last_error = error

def move(steering, power, angle):
    # 바깥 바퀴(왼쪽으로 돌면 오른쪽 바퀴, 아니면 왼쪽 바퀴)가 angle도 움직이면 멈춘다
    m = rmu if steering < 0 else lmu
    a0 = m.angle()                              # reset_angle 대신 시작값을 기억 (주행 거리가 흐트러지지 않게)
    while abs(m.angle() - a0) < angle:
        steering_drive(power, steering)
    stop()

def move_black(steering, power):
    # 바깥 센서 하나가 검은색(50 밑)을 볼 때까지 간다. 바깥 바퀴가 BLACK_LIMIT도 돌도록 못 보면 멈춘다
    m = rmu if steering < 0 else lmu
    a0 = m.angle()
    while True:
        lv, cv, rv = normalizing(reflect_list)
        steering_drive(power, steering)
        if lv < 50 or rv < 50:
            break
        if abs(m.angle() - a0) > BLACK_LIMIT:
            print('move_black: no line')        # 안전 한도: 선을 못 찾음 → 멈춘다
            break
    stop()

########################################## main program ##########################################

# 출발선 몇 cm 뒤 선 위에 놓고 실행 → 가운데 버튼을 눌렀다 떼면 좌우로 훑어 보정하고 바로 출발
# (보정하며 도는 동안 출발선 빔을 가리지 않게 띄워 둘 것. 시간은 출발선을 지날 때부터 잰다)
while Button.CENTER not in ev3.buttons.pressed():
    wait(10)
while Button.CENTER in ev3.buttons.pressed():
    wait(10)                                        # 손을 뗀 뒤 움직인다 (로봇을 건드리지 않게)

# 반사광값: 선 위에서 자동 측정 (좌백, 좌검, 중백, 중검, 우백, 우검 순서)
reflect_list = calibrate(angle=30, power=30)        # (좌우로 훑는 각도, 도는 파워)
print('reflect_list =', reflect_list)
if min(reflect_list[0] - reflect_list[1], reflect_list[2] - reflect_list[3], reflect_list[4] - reflect_list[5]) < 10:
    ev3.speaker.beep(200, 600)                      # 흰색·검은색 차이가 너무 작음 = 선을 못 훑음 → 경고 후 기본값으로 출발
    reflect_list = [28,4, 28,4, 28,4]               # ← 경기장에서 직접 잰 값으로 바꿔 둘 것

while True:
    # speed를 50·70이 아닌 값으로 바꾸면 평지에서 불빛이 초록인지 먼저 볼 것 (평지 속도식은 50·70에서 잰 값)
    # 이탈후 조향값 85: 코너에서 앞으로 나아가며 도는 정도 (100이면 제자리)
    pid_control(85, 50, 0.18, 2.13, 2)  # (이탈후 조향값, speed, kp, kd, 감속값)

    # 장애물: 초음파가 223 mm 안을 보면 멈추고 다시 확인한다
    if ul.distance() < 223:
        stop()
        obstacle = 0
        for i in range(10):                         # 약 0.1초 동안 10번 확인 (기다림 없으면 같은 값을 10번 읽음)
            if ul.distance() < 223:
                obstacle += 1
            wait(10)
        if obstacle > 4:                            # 10번 중 5번 이상 보였다 → 왼쪽으로 돌아 피한다
            move(-100, 100, 315)                    # 왼쪽으로 제자리 회전
            wait(100)
            move(0, 90, 100)                        # 조금 앞으로
            wait(100)
            move(100, 100, 100)                     # 오른쪽으로 제자리 회전
            move_black(30, 90)                      # 오른쪽으로 둥글게 돌아 선을 만날 때까지
            move(0, 100, 70)                        # 조금 앞으로
            move_black(-100, 50)                    # 왼쪽으로 제자리 회전하며 선을 찾는다
            last_error = 0                          # 회피 뒤 라인 주행을 처음 상태로
            mode = 'line'
