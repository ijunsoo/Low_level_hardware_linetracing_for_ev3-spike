from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Button, Color
from pybricks.tools import wait, StopWatch

# =============================================================
#  Robotex Line Following Enhanced — 빠른 판 (2026-10-31, 기본 코드 elf_base.py에서)
#  바뀐 점 (나머지 — 보정·오르막·내리막·장애물 — 은 기본 코드 그대로)
#   1) 선 따라가기: 가운데 센서로 선의 한쪽 가장자리를 따라간다. 기본 코드의 오차 (lv+cv)−(cv+rv)는 가운데 값이
#      빠져서, 선이 가운데 센서 근처(±12mm)에 있는 동안은 아무 조정도 안 하고 그 바깥에선 선이 두 센서 사이에 숨는다
#   2) 갈림길·합류: 따라가는 쪽 바깥 센서로 표시(15×30mm)를 보면 그쪽 길, 못 봤는데 반대쪽에 길이 나타나면 그쪽 길
#      (반대쪽 표시는 센서 위치상 안 보이니, '이쪽 표시가 없었다 = 반대쪽이 지름길'로 본다)
#   3) 속도 제한 구역: 표시(15×60mm)를 보면 끝까지 ZONE_SPEED (0.5 m/s 밑). 본 기록은 구역 앞에서 끝나니 손해 없음
#   4) 빠르기: SPEED (기본 코드 50 = 0.36 m/s), 꺾을수록 줄이고 코너에선 TURN_SPEED. 루프 한 번에 읽는 횟수를 줄임
# =============================================================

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

# 빠르기 (dc). 평지 속도 = 8.89 × (dc − 9.6) mm/s → 50 = 0.36 m/s, 70 = 0.54 m/s, 90 = 0.71 m/s
SPEED = 60                          # 곧은 선에서
SLOW_K = 0.4                        # 조향 1마다 줄일 dc (급하게 꺾을수록 느리게)
TURN_SPEED = 40                     # 선을 잃고 코너를 도는 중
TURN_ST = 85                        # 그때 조향 (100 = 제자리 회전)
ZONE_SPEED = 45                     # 속도 제한 구역 (0.5 m/s = dc 66 → 여유 두고 45 = 0.32 m/s)

# 선 따라가기: 가운데 센서가 선 가장자리에 반쯤 걸치게 (센서값 50)
KE = 1.0                            # 가장자리 오차 (가운데 센서 검은 정도 − 50)
KO = 1.0                            # 따라가는 쪽 바깥 센서가 선을 볼 때 (검은 정도 0~100)
KL = 1.0                            # 가운데 센서가 선을 놓쳤을 때 바깥 센서 (본 쪽으로)
LOST_PUSH = 0                       # 그때 기본으로 더하는 오차 (가장자리 오차 최대 50과 이어지게)
KP = 0.8                            # 조향 = KP × 오차 + KD × 오차 변화 − KY × 회전 속도
KD = 1.0
KY = 0.05                           # 회전 감쇠: 엔코더로 본 회전 속도(°/s)에 곱해 빼기 (자이로 대신)
CENTER_LOST = 80                    # 가운데 센서가 이보다 밝고 바깥도 흰색이면 선이 안 보이는 것 (가장자리는 50쯤)
LOST_DELAY = 20                     # 선이 안 보인 채 이 거리(mm)를 가야 잃은 것 (그전엔 하던 조정 계속 — 가장자리 흔들림을 코너로 착각하지 않게)

# 표시 (규정: 갈림길 표시 15×30mm, 속도 제한 표시 15×60mm, 선에서 15mm 떨어짐)
MARK_MIN = 15                       # 따라가는 쪽 바깥 센서에 검은 조각이 이 길이(mm) 이상 …
MARK_SPLIT = 45                     #  … 이하면 갈림길 표시 (30mm) → KEEP_MM 동안 이쪽 길로
MARK_ZONE = 90                      #  … 이하면 속도 제한 표시 (60mm) → 끝까지 ZONE_SPEED
MARK_TURN = 8                       # 표시를 지나는 동안 이 각도(도)보다 덜 돌았어야 (코너의 선을 표시로 착각하지 않게)
KEEP_MM = 350                       # 표시는 갈림길 100mm 이상 앞 → 이만큼 가장자리를 안 바꾼다
NEAR_MEM = 50                       # 가운데가 선을 놓쳤을 때, 따라가는 쪽 센서가 이 거리(mm) 안에 선을 봤으면 그쪽으로 계속
FAR_MM = 8                          # 반대쪽 바깥 센서가 이 거리(mm) 넘게 선을 보면 갈림길 (교차로는 양쪽이 함께 검다)
FLIP_HOLD = 150                     # 가장자리를 바꾼 뒤 이 거리(mm)는 다시 안 바꾼다 (넓은 선 30mm에서 왔다 갔다 하지 않게)
JUMP_ST = 70                        # 가장자리를 바꾸면 새 길 쪽으로 이 조향으로 건너간다 (가운데 센서가 옛 선을 벗어나 새 선에 닿을 때까지)
JUMP_MM = 120                       # 건너가기는 최대 이 거리(mm)
US_MS = 25                          # 초음파는 이 간격(ms)마다만 읽는다 (매번 읽으면 루프가 느려짐)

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
    # 선 위에 놓고 실행: 제자리에서 좌우로 angle도씩 훑으며 센서마다 흰색·검은색 값을 잰다
    # 흰색 = 읽은 값의 가운데값(훑는 동안 대부분 흰 바닥), 검은색 = 가장 어두운 5개의 평균
    # (가장 밝은 한 값을 흰색으로 잡으면 센서가 흔들릴 때 흰 바닥이 80~90으로 나와 '선을 잃음' 판정이 늦어짐)
    # 센서가 선을 다 못 지나가면 angle ↑, 검은색 값이 덜 검게 나오면(너무 빨리 훑어서) power ↓
    # 덤으로 turn_k도 잰다: 왼쪽으로 훑을 때 바깥 두 센서가 선 위를 지나는 각도 차이는
    # 실제로는 2 × atan(24.2 / 164) = 16.8° (센서 간격 24.2 mm, 바퀴축에서 센서까지 164 mm) → 계산 각도 차이 ÷ 16.8
    global turn_k
    vals = [[], [], []]                             # 센서마다 읽은 값
    dark_a = [0, 0, 0]                              # 왼쪽으로 훑을 때 센서마다 가장 어두웠던 각도
    dark_v = [100, 100, 100]
    for target in (angle, -angle, 0):
        sign = 1 if target > robot_angle() else -1  # 오른쪽으로 돌면 각도가 커진다
        while (target - robot_angle()) * sign > 0:
            steering_drive(power, 100 * sign)       # 제자리 회전
            raw = (lc.reflection(), cc.reflection(), rc.reflection())
            a = robot_angle()
            for i in range(3):
                vals[i].append(raw[i])
                if target < 0 and raw[i] < dark_v[i]:
                    dark_v[i] = raw[i]
                    dark_a[i] = a
    stop()
    k = (dark_a[0] - dark_a[2]) / 16.8
    print('turn_k (계산 각도 / 실제 각도) =', round(k, 2))
    if 1 <= k <= 3:
        turn_k = k                                  # 이상하면(선을 제대로 못 훑음) 기본값 그대로
    out = []
    for v in vals:
        v.sort()
        out.append(v[len(v) // 2])                  # 흰색 = 가운데값
        out.append(sum(v[:5]) / 5)                  # 검은색 = 가장 어두운 5개 평균
    return out                                      # 좌백, 좌검, 중백, 중검, 우백, 우검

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
def steering_drive(power, steering, d=None, sl=None, sr=None):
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
    if sl is None:
        sl = lmu.speed()
        sr = rmu.speed()
    real_l = sl * MM_PER_DEG                        # 지금 바퀴 속도(mm/s)
    real_r = sr * MM_PER_DEG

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
    if d is None:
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

# 새로 기억하는 것 (가장자리 · 표시)
edge = 1                            # 따라가는 선 가장자리: 1 = 오른쪽, -1 = 왼쪽 (갈림길에서는 이쪽 길로 간다)
keep_until = -10000                 # 이 거리(mm)까지는 가장자리를 안 바꾼다 (따라가는 쪽에서 갈림길 표시를 봤다)
mark_d = None                       # 따라가는 쪽 바깥 센서가 검은 조각을 보기 시작한 거리(mm)
mark_a = 0                          # 그때 방향(도)
mark_mem = ('', -10000)             # 그때의 line·line_d (표시로 밝혀지면 되돌린다 — 표시를 코너 쪽으로 착각하지 않게)
far_d = None                        # 반대쪽 바깥 센서가 선을 보기 시작한 거리(mm)
flip_d = -10000                     # 마지막으로 가장자리를 바꾼 거리(mm)
zone = False                        # 속도 제한 구역에 들어왔나 (들어오면 끝까지 천천히)
white_d = None                      # 세 센서가 모두 흰색이 되기 시작한 거리(mm)
jump = 0                            # 새 길로 건너가는 중: 0 아님 / 1 옛 선 위 / 2 옛 선을 벗어남 (새 선 찾는 중)
near_d = -10000                     # 따라가는 쪽 바깥 센서가 마지막으로 선을 본 거리(mm)
white_recent = False                # 그때 바깥 센서가 최근(RECENT 안)에 검은색을 봤나 = 코너

def pid_control():
    # 함수 밖의 변수를 고쳐 쓴다 (위 「pid_control()이 기억하는 것」, 「새로 기억하는 것」)
    global last_error, line, line_d, mode, lost_d, off_a, off_sign, found_d, rec_mode
    global edge, keep_until, mark_d, mark_a, mark_mem, far_d, flip_d, zone, white_d, white_recent, jump, near_d
    lv, cv, rv = normalizing(reflect_list)
    la = lmu.angle()
    ra = rmu.angle()
    d = (la + ra) / 2 * MM_PER_DEG                      # 주행 거리(mm) = 좌우 바퀴 평균
    a = (la - ra) * MM_PER_DEG / AXLE * 57.2958         # 로봇이 돈 각도(도, 오른쪽 +) = robot_angle()
    sl = lmu.speed()
    sr = rmu.speed()
    yr = (sl - sr) * MM_PER_DEG / AXLE * 57.2958        # 엔코더로 본 회전 속도(°/s, 오른쪽 +)
    dl = 100 - lv                                       # 검은 정도 (흰색 0 ~ 검은색 100)
    dc = 100 - cv
    dr = 100 - rv
    near = dr if edge > 0 else dl                       # 따라가는 쪽 바깥 센서
    far = dl if edge > 0 else dr                        # 반대쪽 바깥 센서
    on_line = dc > 20                                   # 가운데 센서가 선(가장자리)을 보고 있다
    if near > 50:
        near_d = d                                      # 따라가는 쪽 바깥 센서가 선을 본 마지막 거리

    # 1) 표시: 따라가는 쪽 바깥 센서에만 검은 조각이 지나가고 선은 그대로 이어짐 → 길이로 가린다
    if on_line and near > 50 and far < 30:
        if mark_d is None:
            mark_d = d
            mark_a = a
            mark_mem = (line, line_d)
    elif mark_d is not None:
        n = d - mark_d
        if on_line and far < 30 and abs(a - mark_a) < MARK_TURN * turn_k:   # 곧은 선 위에서 끝남 = 표시
            if MARK_MIN <= n <= MARK_SPLIT:
                keep_until = d + KEEP_MM                # 갈림길·합류 표시 → 이쪽 길로
                line, line_d = mark_mem
            elif MARK_SPLIT < n <= MARK_ZONE:
                zone = True                             # 속도 제한 표시 → 끝까지 천천히
                line, line_d = mark_mem
        mark_d = None

    # 2) 반대쪽 바깥 센서에 선이 나타남 = 갈림길·합류 (교차로는 양쪽이 함께 검어서 빠진다)
    #    이쪽 표시를 못 봤으면 반대쪽이 맞는 길 → 가장자리를 바꿔 그쪽으로
    if on_line and far > 50 and near < 30:
        if far_d is None:
            far_d = d
        elif d - far_d >= FAR_MM and d > keep_until and d - flip_d > FLIP_HOLD:
            edge = -edge
            flip_d = d
            far_d = None
            jump = 1                                # 새 길(반대쪽)로 건너가기 시작
            near_d = -10000
    else:
        far_d = None

    # 3) 오차: 가운데 센서를 선 가장자리(반쯤 검정)에 둔다. 따라가는 쪽 바깥 센서가 선을 보면 그쪽으로 더 세게
    if dl > 50 and dr > 50:
        error = last_error                              # 교차로: 양쪽이 다 검다 → 하던 대로 곧게
    elif dc >= 15:
        if edge > 0:
            error = KE * (dc - 50) + KO * dr            # 오른쪽 가장자리: 가운데가 검어지면(선 안으로) 오른쪽으로
        else:
            error = KE * (50 - dc) - KO * dl            # 왼쪽 가장자리
    elif near > 10:
        error = (LOST_PUSH + KL * near) * edge          # 가운데가 선을 놓침, 따라가는 쪽 센서가 봄 → 선이 12mm 넘게 그쪽 → 세게
    elif d - near_d < NEAR_MEM:
        error = (LOST_PUSH + KL * 100) * edge           # 따라가는 쪽 센서가 방금 선을 봤다 = 그쪽으로 꺾이는 길 → 찾을 때까지 그쪽으로
    elif far > 10:
        error = -(LOST_PUSH + KL * far) * edge          # 반대쪽 센서가 봄 → 가장자리에서 밀려남 → 세게 되돌아감
    else:
        error = last_error                              # 아무 센서도 못 봄 → 하던 쪽으로 계속 (아주 잃으면 아래 4)
    differential = error - last_error
    steering = KP * error + KD * differential - KY * yr     # 도는 만큼 덜 꺾는다 (흔들림 감쇠)
    if jump:                                            # 새 길로 건너가는 중: 옛 선을 벗어났다가(흰색) 새 선에 닿으면(검정) 끝
        if jump == 1 and dc < 15:
            jump = 2
        elif (jump == 2 and dc > 50) or d - flip_d > JUMP_MM:
            jump = 0
        if jump:
            steering = JUMP_ST * edge
            error = last_error
    respeed = SPEED - SLOW_K * abs(steering)            # 급하게 꺾을수록 느리게
    if respeed < TURN_SPEED:
        respeed = TURN_SPEED

    # 4) 선을 잃었을 때(세 센서 모두 흰색) — 기본 코드 그대로: 코너면 돌고, 끊긴 선이면 곧게
    white = lv > 71 and cv > CENTER_LOST and rv > 71
    if white and white_d is None:
        white_d = d
        white_recent = d - line_d <= RECENT
    elif not white:
        white_d = None
    if white and not jump and (mode != 'line' or d - white_d >= LOST_DELAY):
        if (mode == 'line' and rec_mode != '' and d - found_d < CONFIRM
                and (-1 if line == 'l' else 1) == off_sign):
            mode = rec_mode                         # 끊긴 선 조각을 잠깐 봤다 → 하던 것 이어가기
        elif mode == 'line':                        # 방금 잃었다: 코너인가 끊긴 선인가 한 번만 판정
            lost_d = d
            off_sign = -1 if line == 'l' else 1     # 돌 쪽 = 바깥 센서가 마지막으로 검은색을 본 쪽
            if white_recent:
                mode = 'off'                        # 흰색이 되기 직전에 바깥 센서가 검은색을 봤다 → 코너
                off_a = a
            else:
                mode = 'gap'                        # 아니면 끊긴 선
        if mode == 'gap' and d - lost_d > GAP_HOLD:
            mode = 'off'
            off_a = a
        if mode == 'search' and d - lost_d > SEARCH_MM:
            mode = 'off'
            off_a = a
        if mode == 'off' and (a - off_a) * off_sign > TURN_MAX * turn_k:
            mode = 'back'
        if mode == 'back' and (a - off_a) * off_sign < (TURN_MAX - REC_BACK) * turn_k:
            mode = 'search'
            lost_d = d

        if mode == 'gap' or mode == 'search':
            steering = 0                            # 방향 그대로 곧게
            respeed = SPEED
        else:
            respeed = TURN_SPEED
            if mode == 'off':
                steering = TURN_ST * off_sign       # 이탈: 마지막으로 본 쪽으로 회전
            else:
                steering = -TURN_ST * off_sign      # 'back': 반대로 조금 되돌아 돈다
        error = 0
    elif not white:                                 # 선이 보인다 → 선 따라가기
        if mode == 'off' or mode == 'back' or mode == 'search':
            found_d = d
            rec_mode = mode
        elif mode == 'gap':
            rec_mode = ''
        mode = 'line'
    if zone and respeed > ZONE_SPEED:
        respeed = ZONE_SPEED
    steering_drive(respeed, steering, d, sl, sr)

    # 바깥 센서가 검은색을 본 쪽 (선을 잃으면 그쪽으로 돈다)
    if lv < 47 or rv < 47:
        if lv < 47:
            line = 'l'
        else:
            line = 'r'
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

us_clock = StopWatch()
while True:
    pid_control()

    # 장애물: 초음파가 223 mm 안을 보면 멈추고 다시 확인한다 (US_MS마다만 읽음)
    if us_clock.time() >= US_MS:
        us_clock.reset()
        near_obstacle = ul.distance() < 223
    else:
        near_obstacle = False
    if near_obstacle:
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
            us_clock.reset()
