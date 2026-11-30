from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.iodevices import AnalogSensor
from pybricks.parameters import Port, Direction, Button, Color
from pybricks.tools import wait, StopWatch

# ELF 라인트레이싱: Maker Line(S2)으로 선을 따라가고, 바깥 컬러 센서 둘(S1·S3)로 표시를 읽는다. 구동은 네 모터 dc
#
# 고칠 값  맨 아래 메인 루프 바로 위에 모여 있다 (「학생이 고칠 값」)
# 쓰는 법  출발선 몇 cm 뒤 선 위에 놓고 실행 → 가운데 버튼을 눌렀다 떼면 좌우로 훑어 보정하고 바로 출발
#          (보정하며 도는 동안 출발선 빔을 가리지 않게 띄워 둘 것. 시간은 출발선을 지날 때부터 잰다)
# 불빛     초록 보통 · 주황 왼쪽 표시를 읽음 · 빨강 오른쪽 표시를 읽음 (산에서는 주황 오르막 · 빨강 내리막)
# 기록     정지 버튼을 한 번 누르면 판단이 바뀐 순간들이 출력된다 ('끝'이 나올 때까지 기다릴 것)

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
lc = ColorSensor(Port.S1)                       # 좌측컬러센서 (선 가운데에서 왼쪽 30 mm)
ml = AnalogSensor(Port.S2, custom=True)         # Maker Line AN: 선 위치 → 전압
rc = ColorSensor(Port.S3)                       # 우측컬러센서 (선 가운데에서 오른쪽 30 mm)
ul = UltrasonicSensor(Port.S4)                  # 초음파센서

######################################## 그대로 두는 값 ########################################

# 로봇 치수와 평지 속도
WHEEL = 81.6                        # 바퀴 지름(mm)
AXLE = 176                          # 좌우 바퀴 간격(mm)
MM_PER_DEG = 3.1416 * WHEEL / 360   # 바퀴 1도에 가는 거리(mm)
V_SLOPE = 8.89                      # 평지 속도(mm/s) = V_SLOPE × (dc − DC0)
DC0 = 9.6                           #  실측: dc 50 → 359 mm/s, dc 70 → 536 mm/s
turn_k = 1.1                        # 엔코더로 계산한 각도 ÷ 실제 각도 (실측 1.09). 보정(calibrate)이 재서 바꾼다

# Maker Line 전압(mV): sweep_log.py 실측 (받침대 v2b, 보드 보정 뒤). 선이 오른쪽에 있을수록 높다
ML_L = 930                          # 선이 왼쪽 끝 센서 밑 (920~950)
ML_R = 4540                         # 선이 오른쪽 끝 센서 밑 (4520~4560). 가운데는 둘의 중간 (실측 2700)
ML_LOST = 720                       # 이보다 낮으면 선 없음 (선 없음 490~530과 왼쪽 끝 920~950의 가운데)
ML_CROSS = 4760                     # 이보다 높으면 교차로(센서 다섯이 모두 검은색) → 곧게. ⚠ 교차로 위 실측값으로 바꿀 것

# 바깥 센서 (흰색 100 · 검은색 0)
BLACK = 47                          # 이 밑이면 검은색
DARK = 71                           # 이 밑이면 조금이라도 어둡다

# 바닥 끌림 보정
DEAD_RAMP = 8                       # 조향이 이보다 작으면 보정도 그 비율만큼 (가운데 근처에서 떨지 않게)

# 선을 잃었을 때
RECENT = 40                         # 바깥 센서가 어두웠던 뒤 이 거리(mm) 안에 잃으면 코너, 아니면 끊긴 선
CONFIRM = 40                        # 찾던 중 본 선을 이 거리(mm) 안에 돌던 쪽으로 다시 잃으면 끊긴 선의 조각 → 하던 것을 그대로 이어간다
CONFIRM_A = 30                      #  단, 이만큼(도) 넘게 돈 뒤에 본 선만. 덜 돌았을 때 놓치는 건 가는 선 → 조각으로 치면 찾은 선을 지나쳐 계속 돈다

# 갈림 표시 읽기(규정 7.6: 15×30, 선 가장자리에서 15 mm 옆, 갈림점 100 mm 이상 앞, 합류점에도 있다)
#   코너 뒤엔 몸이 틀어져 센서가 표시 가장자리로 지나가 흐리게만 보인다 → 길이는 DARK로 재고, 그 안에 BLACK이 한 번은 있어야 한다
MARK_MIN = 16                       # 바깥 센서 하나만 이 길이(mm)부터 (실측: 가장자리로 지나가면 17~27)
MARK_MAX = 40                       #  이 길이까지 어둡고 (실측: 갈래는 45 넘게. 속도 표시 60은 양쪽이 같이 어두워서 어차피 아니다)
MARK_ERR = 40                       #  그동안 선이 가운데에서 이 안(오차 40 = 8 mm)에 있고
MARK_A = 8                          #  방향이 이 각도(도)보다 덜 바뀌고
MARK_WAIT = 15                      #  끝난 뒤 이 거리(mm)를 더 가도 선이 가운데 근처여야 표시 (코너 가로선은 길이가 비슷해서 여기서 거른다)
NEAR_ERR = 40                       # 가운데 근처 = 오차 40 = 8 mm. 속도 제한 표시도 이 안에서 읽는다
MARK_GO = 20                       # 표시가 끝나고 이 거리(mm)부터 갈래를 기다린다 (표시 끝자락과 헷갈리지 않게)
MARK_DONE = 20                      # 표시 쪽으로 이만큼(실제 각도) 돌아 선을 따라가면 갈래에 들어선 것 → 끝
MARK_MM = 300                       # 늦어도 표시가 끝나고 이 거리(mm)에서 끝

# 속도 제한 표시 읽기(규정 7.7: 선 양옆 15×60)
ZONE_MIN = 46                       # 선을 가운데 근처로 따라가며 바깥 센서가 이 거리(mm) 넘게 이어서 검으면 표시

# 오르막: 거의 곧게 가는데 양쪽 바퀴가 평지 속도보다 많이 느린 채 이어지면 오르막
UP_ON = 0.7                         # 평지 속도의 이 배보다 느리면 오르막. 얼마나 이어져야 하나:
UP_CRUISE_MS = 50                   #  평지 속도로 달리던 중이면 이만큼(ms) → 산 중턱에서 멈칫하지 않는다
UP_ON_MS = 400                      #  출발·코너 직후면 이만큼 (가속 중이라 느린 것과 구분. 가속은 0.3초 안에 끝난다)
UP_STALL = 0.3                      #  그때라도 평지 속도의 이 배보다 느리면(거의 멈춤)
UP_STALL_MS = 150                   #  이만큼만 (출발 때 이만큼 느린 건 0.05초뿐)
UP_OFF = 0.85                       # 평지 속도의 이 배보다 빨라진 채
UP_OFF_MS = 200                     #  이만큼 이어지면 오르막 끝 (평지 속도를 넘으면 바로 끝)

# 내리막: 오르막이 끝난 뒤 DOWN_MM 동안 평지 속도 × DOWN_SPEED를 넘으면 넘친 만큼 dc를 줄인다
DOWN_MM = 600                       # 내리막으로 보는 거리(mm). 규정: 산 빗변 30 cm 이상
K_DOWN = 0.5                        # 넘친 속도 1 mm/s마다 줄일 dc
DOWN_BRAKE = 20                     # 거꾸로 줄 수 있는 dc 한도. 0이면 힘만 빼고 브레이크는 안 건다

# 벽 피하기
BLACK_LIMIT = 1500                  # move_black 안전 한도: 바퀴가 이만큼(도, 약 1 m) 돌도록 검은색을 못 만나면 멈춘다

####################################### 로봇이 기억하는 것 #######################################

# 센서 값: read_sensors()가 루프마다 한 번 읽고 아래 함수들이 같이 쓴다
v = 0                               # Maker Line 전압(mV)
lv = 100                            # 왼쪽 바깥 센서
rv = 100                            # 오른쪽 바깥 센서
d = 0                               # 주행 거리(mm)
a = 0                               # 로봇이 돈 각도(도, 오른쪽 +)
on_line = True                      # Maker Line이 선을 본다

# 선 따라가기
error = 0                           # 선 위치: 왼쪽 끝 −100 · 가운데 0 · 오른쪽 끝 +100
last_error = 0                      # 지난번 error
bias = 0                            # 갈림 표시 쪽으로 비켜 설 양

# 선을 잃었을 때. mode: 'line' 따라가기 · 'gap' 끊긴 선, 곧게 · 'off' 돌기 · 'back' 되돌아 겨누기 · 'search' 곧게 찾기
mode = 'line'
line = ''                           # 바깥 센서가 마지막으로 검은색을 본 쪽 ('l' / 'r') = 선을 잃으면 돌 쪽
line_d = -10000                     # 바깥 센서가 마지막으로 어두웠던 거리(mm)
lost_d = 0                          # 선을 잃은 거리(mm). 'search'에서는 곧게 가기 시작한 거리
off_a = 0                           # 돌기 시작한 방향(도)
off_sign = 1                        # 도는 쪽 (오른쪽 1, 왼쪽 −1)
found_d = -10000                    # 찾던 중 선이 다시 보인 거리(mm)
rec_mode = ''                       # 그때 하던 것 ('off' · 'back' · 'search'), 아니면 ''

# 갈림 표시
mk_side = 0                         # 표시를 본 쪽 (왼쪽 −1, 오른쪽 1). 표시 쪽 갈래에 들어서면 0
mk_go = False                       # 표시 쪽 갈래가 아직 안 왔다 (비켜 서서 기다리는 중)
mk_d = -10000                       # 표시가 끝난 거리(mm)
mk_a = 0                            # 그때 방향(도)
ign_a = 0                           # 갈래 쪽으로 돌며 선을 무시할 각도. 평소 0
run_side = 0                        # 바깥 센서 하나만 어두운 쪽 (왼쪽 −1, 오른쪽 1, 아니면 0)
run_d = 0                           #  시작한 거리(mm)
run_a = 0                           #  시작한 방향(도)
run_ok = False                      #  그동안 내내 표시를 읽어도 되는 때였나
run_err = 0                         #  그동안 가장 컸던 오차
run_black = False                   #  그동안 검은색(BLACK 밑)이 한 번이라도 있었나
wait_side = 0                       # 표시 후보의 쪽. 끝난 뒤 MARK_WAIT를 더 가며 확인하는 중 (아니면 0)
wait_d = 0                          #  후보가 끝난 거리(mm)

# 속도 제한
zone = False                        # 표시를 읽었다 (한 번 읽으면 끝까지)
zone_d = 0                          # 바깥 센서가 표시처럼 검기 시작한 거리(mm)

# 오르막·내리막
uphill = False                      # 지금 오르막이라 힘을 보태는 중인가
cruise = False                      # 평지 속도로 달리던 중인가 (출발·코너 직후엔 아님)
up_cond = False                     # 오르막 시작(또는 끝) 조건이 지난번에도 맞았나
up_clock = StopWatch()              # 그 조건이 이어진 시간을 잰다
down_end = -10000                   # 이 거리(mm)까지는 내리막으로 본다 (오르막이 끝날 때 정한다)
shown = ''                          # 지금 브릭 불빛

# 기록
clock = StopWatch()                 # 출발부터 잰 시간
notes = []                          # 판단이 바뀐 순간들 (시간, 거리, 내용)
loops = 0                           # 메인 루프를 돈 횟수
rows = []                           # TRACE: 10 ms마다의 값
trace_t = StopWatch()
last_steer = 0                      # TRACE: 마지막으로 준 조향
last_l = 0                          # TRACE: 마지막으로 준 왼쪽 dc
last_r = 0                          # TRACE: 마지막으로 준 오른쪽 dc

########################################## 모터와 센서 ###########################################

def normalizing(reflect_list):
    # 바깥 컬러 센서 둘을 흰색 → 100, 검은색 → 0 으로 바꾸고, 0~100 밖은 자른다
    raw = (lc.reflection(), rc.reflection())
    out = []
    for i in range(2):
        white = reflect_list[2 * i]
        black = reflect_list[2 * i + 1]
        span = white - black
        if span < 1:
            span = 1                                # 잘못된 보정값으로 0 나누기 방지
        n = (raw[i] - black) * 100 / span
        out.append(max(0, min(100, n)))
    return out[0], out[1]

def robot_angle():
    # 로봇이 돈 각도(도, 오른쪽으로 돌면 +) = 좌우 바퀴가 간 거리 차 ÷ 바퀴 간격
    # 바퀴가 미끄러져서 실제 각도의 turn_k배쯤으로 나온다
    return (lmu.angle() - rmu.angle()) * MM_PER_DEG / AXLE * 57.2958

def calibrate(angle, power):    # (좌우로 훑는 각도, 도는 파워)
    # 선 위에 놓고 실행: 제자리에서 좌우로 angle도씩 훑으며 바깥 컬러 센서 둘의 흰색·검은색 값을 잰다
    #  (Maker Line은 보드에 저장된 보정을 쓴다 — 바닥이 바뀌면 보드 버튼 2초 → 좌우로 훑기 → 버튼)
    # 검은색 = 가장 어두운 값, 흰색 = 읽은 값의 가운데값 (흰 바닥에서도 값이 튀어서 가장 밝은 값은 안 쓴다)
    # 센서가 선을 다 못 지나가면 angle ↑, 검은색 값이 덜 검게 나오면(너무 빨리 훑어서) power ↓
    # 덤으로 turn_k도 잰다: 왼쪽으로 훑을 때 바깥 두 센서가 선 위를 지나는 각도 차이는 실제로
    #  2 × atan(30 / 187.6) = 18.2° (센서가 선 가운데에서 ±30 mm, 바퀴축에서 187.6 mm) → 계산 각도 차이 ÷ 18.2
    global turn_k
    lo = [100, 100]
    count = ([0] * 101, [0] * 101)                  # 센서마다 읽은 값(0~100, 1 칸)이 몇 번 나왔나 → 가운데값
    dark_a = [0, 0]                                 # 왼쪽으로 훑을 때 센서마다 가장 어두웠던 각도
    dark_v = [100, 100]
    for target in (angle, -angle, 0):
        sign = 1 if target > robot_angle() else -1  # 오른쪽으로 돌면 각도가 커진다
        while (target - robot_angle()) * sign > 0:
            steering_drive(power, 100 * sign)       # 제자리 회전
            raw = (lc.reflection(), rc.reflection())
            now_a = robot_angle()
            for i in range(2):
                lo[i] = min(lo[i], raw[i])
                count[i][int(raw[i])] += 1
                if target < 0 and raw[i] < dark_v[i]:
                    dark_v[i] = raw[i]
                    dark_a[i] = now_a
    stop()
    k = (dark_a[0] - dark_a[1]) / 18.2
    print('turn_k (계산 각도 / 실제 각도) =', round(k, 2))
    if 1 <= k <= 3:
        turn_k = k                                  # 이상하면(선을 제대로 못 훑음) 기본값 그대로
    white = []
    for c in count:                                 # 가운데값: 작은 쪽부터 세어 절반을 넘는 칸
        n = 0
        half = sum(c) / 2
        for value in range(101):
            n += c[value]
            if n >= half:
                white.append(value + 0.5)
                break
    return [white[0], lo[0], white[1], lo[1]]       # 좌백, 좌검, 우백, 우검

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

def flat_speed(dc):
    # 이 dc면 평지에서 나올 바퀴 속도(mm/s). 거꾸로 돌면 음수
    if dc > DC0:
        return V_SLOPE * (dc - DC0)
    if dc < -DC0:
        return V_SLOPE * (dc + DC0)
    return 0

def check_uphill(straight, need_l, need_r, real_l, real_r):
    # 오르막인가 판단한다. 거의 곧게 갈 때만 (need: 평지에서 나올 속도, real: 지금 바퀴 속도)
    global uphill, cruise, up_cond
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
        uphill = False                              # 평지 속도를 넘었다 = 꼭대기를 넘어 내려가기 시작 → 바로 끝

def steering_drive(power, steering):
    # 파워와 조향(−100 왼쪽 제자리 ~ 100 오른쪽 제자리)으로 좌우 dc를 정해 모터에 준다
    # 산에서는 오르막이면 모자란 만큼 보태고, 내리막이면 넘친 만큼 줄인다
    global down_end, shown, last_steer, last_l, last_r
    steering = max(-100, min(100, steering))
    if steering < 0:
        st_B = ((power * 2) / 100) * steering + power
        st_C = power
    else:
        st_B = power
        st_C = (-(power * 2) / 100) * steering + power

    need_l = flat_speed(st_B)                       # 이 dc면 평지에서 나올 바퀴 속도(mm/s)
    need_r = flat_speed(st_C)
    real_l = lmu.speed() * MM_PER_DEG               # 지금 바퀴 속도(mm/s)
    real_r = rmu.speed() * MM_PER_DEG
    was_up = uphill
    straight = -30 <= steering <= 30 and st_B > 0 and st_C > 0     # 거의 곧게 (코너 회전이 아님)
    check_uphill(straight, need_l, need_r, real_l, real_r)

    dist = (lmu.angle() + rmu.angle()) / 2 * MM_PER_DEG    # 주행 거리(mm)
    if was_up and not uphill:
        down_end = dist + DOWN_MM                   # 오르막이 막 끝났으면 여기서부터 DOWN_MM은 내리막

    color = Color.GREEN
    if mk_side < 0:
        color = Color.ORANGE                        # 왼쪽 표시를 읽었다
    elif mk_side > 0:
        color = Color.RED                           # 오른쪽 표시를 읽었다
    if uphill:
        color = Color.ORANGE
        if straight:
            st_B = min(100, st_B + K_BOOST * max(0, need_l - real_l))
            st_C = min(100, st_C + K_BOOST * max(0, need_r - real_r))
    elif dist < down_end:
        over = (real_l + real_r - (need_l + need_r) * DOWN_SPEED) / 2  # 두 바퀴 평균이 지킬 속도를 넘친 만큼(mm/s)
        if over > 0:
            cut = K_DOWN * over
            st_B = max(min(st_B, -DOWN_BRAKE), st_B - cut)  # 줄이되 -DOWN_BRAKE 밑으로는 안 내린다 (원래 그 밑이면 그대로)
            st_C = max(min(st_C, -DOWN_BRAKE), st_C - cut)
            color = Color.RED
    if color != shown:
        ev3.light.on(color)                         # 바뀔 때만 켠다
        shown = color

    last_steer, last_l, last_r = steering, st_B, st_C
    lm(st_B)
    rm(st_C)

########################################## 한 바퀴의 일 ##########################################
# 메인 루프가 부른다. 장애물 피하기 말고는 모두 한 번 하고 바로 돌아온다

def read_sensors():
    # 센서를 한 번만 읽는다
    global v, lv, rv, d, a, on_line
    v = ml.voltage()
    lv, rv = normalizing(reflect_list)
    d = (lmu.angle() + rmu.angle()) / 2 * MM_PER_DEG
    a = robot_angle()
    on_line = v >= ML_LOST

def split_step():
    # 갈림 표시를 읽은 뒤: 1) 표시 쪽으로 비켜 서서 따라간다 (Maker Line은 두 갈래의 평균을 읽어서, 가운데로 따라가면 곧은 갈래가 남는다)
    #                       2) 표시 쪽 바깥 센서에 갈래가 오면 그쪽으로 돈다 (MARK_TURN까지는 보이는 선을 무시)
    #                       3) 표시 쪽 갈래에 들어서거나 MARK_MM을 가면 끝
    global mk_side, mk_go, ign_a, bias, on_line, mode, off_sign, off_a, lost_d, rec_mode
    if d - mk_d >= MARK_MM or (mode == 'line' and (a - mk_a) * mk_side > MARK_DONE * turn_k):
        if mk_side != 0:
            note('표시 끝')
        mk_side = 0
        mk_go = False
    if mk_go and mode == 'line' and d - mk_d > MARK_GO and (lv if mk_side < 0 else rv) < BLACK:
        note('갈래가 왔다: ' + side_name(mk_side) + '으로 돈다')
        mode = 'off'
        off_sign = mk_side
        off_a = a
        lost_d = d
        rec_mode = ''
        ign_a = MARK_TURN
        mk_go = False
    if mode == 'off' and (a - off_a) * off_sign < ign_a * turn_k:
        on_line = False                             # 반대쪽 갈래가 보여도 아직 없는 것으로
    else:
        ign_a = 0
    bias = MARK_BIAS * mk_side if mk_go else 0

def pid_control(st, speed, kp, kd, dec):    # (이탈후 조향값, speed, kp, kd, 감속값)
    # 선이 보이면 따라간다: 선 위치(error)와 그 변화량으로 조향한다. 선이 왼쪽이면 − (왼쪽으로 돈다)
    # 안 보이면 lost_line()으로 넘긴다
    global error, last_error, mode, found_d, rec_mode
    if zone:
        speed = min(speed, ZONE_SPEED)              # 속도 제한 구간: 표시를 읽은 뒤로는 끝까지 이 밑으로
    if not on_line:
        lost_line(st, speed, dec)
        return
    if mode != 'line':                              # 찾던 선이 보였다 → 조각인지 잠깐 지켜본다 (lost_line의 CONFIRM)
        if mode == 'gap':
            note('끊긴 선 너머 선 찾음')
        else:
            note('선 찾음 (돈 각도 ' + str(round((a - off_a) * off_sign / turn_k)) + '°)')
        found_d = d
        rec_mode = '' if mode == 'gap' else mode
        mode = 'line'
    if v > ML_CROSS:
        error = 0                                   # 교차로: 곧게
    else:
        error = (v - (ML_L + ML_R) / 2) * 200 / (ML_R - ML_L)
        error = max(-100, min(100, error))
    steering = kp * error + kd * (error - last_error) + kp * bias
    if steering > DEAD_RAMP:                        # 바닥 끌림 보정
        steering += ST_DEAD
    elif steering < -DEAD_RAMP:
        steering -= ST_DEAD
    else:
        steering = steering * (DEAD_RAMP + ST_DEAD) / DEAD_RAMP
    steering_drive(speed, steering)
    last_error = error

def lost_line(st, speed, dec):
    # 선이 안 보이면: 바로 전에 바깥 센서가 어두웠으면 코너(돈다), 아니면 끊긴 선(곧게)
    #   돌아도 없으면 되돌아 겨누고 곧게 찾는다 → 그래도 없으면 그 자리에서 다시 돈다
    global mode, last_error, lost_d, off_a, off_sign
    if mode == 'line' and rec_mode != '' and d - found_d < CONFIRM and (-1 if line == 'l' else 1) == off_sign and (a - off_a) * off_sign >= CONFIRM_A * turn_k:
        mode = rec_mode                             # 끊긴 선 조각을 잠깐 봤다 → 하던 것 이어가기 (처음 기준 방향·거리 그대로)
        note('조각이었다: 하던 것을 이어간다')
    elif mode == 'line':                            # 방금 잃었다: 코너인가 끊긴 선인가 한 번만 판정
        lost_d = d
        off_sign = -1 if line == 'l' else 1
        if d - line_d <= RECENT:
            mode = 'off'
            off_a = a
            note('코너: ' + side_name(off_sign) + '으로 돈다')
        else:
            mode = 'gap'
            note('끊긴 선: 곧게 간다')
    if mode == 'gap' and d - lost_d > GAP_HOLD:
        mode = 'off'
        off_a = a
        note('끊긴 선이 너무 길다: ' + side_name(off_sign) + '으로 돈다')
    if mode == 'search' and d - lost_d > SEARCH_MM:
        mode = 'off'
        off_a = a
        note('곧게 가도 없다: ' + side_name(off_sign) + '으로 다시 돈다')
    if mode == 'off' and (a - off_a) * off_sign > TURN_MAX * turn_k:
        mode = 'back'
        note('TURN_MAX까지 돌아도 없다: 되돌아 겨눈다')
    if mode == 'back' and (a - off_a) * off_sign < (TURN_MAX - REC_BACK) * turn_k:
        mode = 'search'
        lost_d = d
        note('곧게 가며 찾는다')

    if mode == 'gap' or mode == 'search':
        steering_drive(speed, 0)                    # 방향 그대로 곧게
    elif mode == 'back':
        steering_drive(speed - dec, -st * off_sign)     # 반대로 되돌아 돈다
    elif mk_side != 0:
        steering_drive(speed - dec, MARK_ST * off_sign) # 표시 쪽 갈래로 돈다
    else:
        steering_drive(speed - dec, st * off_sign)      # 코너를 돈다
    last_error = 0

def read_marks():
    # 바깥 센서로 기억하고 표시를 읽는다 (주행은 건드리지 않는다)
    global line, line_d, mk_side, mk_go, mk_d, mk_a, zone, zone_d
    if lv < BLACK or rv < BLACK:
        line = 'l' if lv < BLACK else 'r'           # 선을 잃으면 돌 쪽
    if lv < DARK or rv < DARK:
        line_d = d                                  # 코너인지 끊긴 선인지 가를 때 쓴다 (빠른 코너에선 가로선이 흐리게만 보인다)
    if mk_side != 0:
        line = 'l' if mk_side < 0 else 'r'          # 표시를 본 뒤 선을 잃으면 표시 쪽으로 돈다

    near = mode == 'line' and on_line and v <= ML_CROSS and abs(error + bias) < NEAR_ERR   # 선이 가운데 근처
    ok = near and abs(error + bias) < MARK_ERR      # 갈림 표시를 읽어도 되는 때
    if USE_MARK:
        side = check_mark(ok, near)
        if side != 0:
            mk_side = side
            mk_go = True
            mk_d = d
            mk_a = a
            note('표시 읽음: ' + side_name(side))
    if USE_ZONE:
        if not near or (lv >= BLACK and rv >= BLACK):
            zone_d = d                              # 아직 아니다 → 여기서부터 다시 잰다
        if d - zone_d >= ZONE_MIN and not zone:
            zone = True
            note('속도 제한 읽음')

def check_mark(ok, near):
    # 갈림 표시인가: 바깥 센서 하나만 어두운 동안의 길이를 재고, 끝난 뒤 조금 더 가도 선이 가운데 근처면 표시 → 그 쪽(−1·1)을 돌려준다
    global run_side, run_d, run_a, run_ok, run_err, run_black, wait_side, wait_d
    now = 0
    if lv < DARK and rv >= DARK:
        now = -1                                    # 왼쪽 바깥 센서만 어둡다
    elif rv < DARK and lv >= DARK:
        now = 1                                     # 오른쪽만
    if now * mk_side < 0:
        ok = False                                  # 표시를 본 뒤 반대쪽 검은색은 버린 갈래
    found = 0
    if wait_side != 0:                              # 표시 후보를 확인 중: 코너 가로선이면 곧 선이 옆으로 가거나 없어진다
        if not near or (rv if wait_side < 0 else lv) < DARK:
            note('표시 버림: ' + side_name(wait_side) + ', 뒤에 선이 가운데에 없음')
            wait_side = 0
        elif d - wait_d >= MARK_WAIT:
            found = wait_side
            wait_side = 0
    if now != run_side:                             # 어두운 구간이 끝났다(또는 시작했다)
        if run_side != 0 and run_black and MARK_MIN <= d - run_d <= MARK_MAX:
            if run_ok:
                wait_side = run_side                # 길이가 맞고 그동안 내내 조건이 맞았다 → 표시 후보
                wait_d = d
            else:
                note('표시 버림: ' + side_name(run_side) + ' ' + str(round(d - run_d)) + ' mm, 오차 ' + str(round(run_err))
                     + ' (' + str(MARK_ERR) + ' 밑이어야), 회전 ' + str(round(abs(a - run_a) / turn_k)) + '° (' + str(MARK_A) + '° 밑이어야)')
        run_side = now
        run_d = d
        run_a = a
        run_ok = ok
        run_err = 0
        run_black = False
    elif now != 0:
        if abs(error + bias) > run_err:
            run_err = abs(error + bias)
        if (lv if now < 0 else rv) < BLACK:
            run_black = True
        if not ok or abs(a - run_a) > MARK_A * turn_k:
            run_ok = False                          # 조건이 깨졌거나 그새 돌았다 → 이번 어두운 구간은 표시가 아니다
    return found

def avoid_obstacle():
    # 벽 피하기: 멈추고 다시 확인해서 10번 중 5번 이상 보이면 왼쪽으로 돌아 피한다 (한 번 시작하면 끝날 때까지 여기 있는다)
    global last_error, mode, mk_side, mk_go, zone_d
    stop()
    obstacle = 0
    for i in range(10):                             # 약 0.1초 동안 10번 확인 (기다림 없으면 같은 값을 10번 읽음)
        if ul.distance() < WALL_MM:
            obstacle += 1
        wait(10)
    if obstacle > 4:
        note('벽을 피한다')
        move(-100, 100, 315)                        # 왼쪽으로 제자리 회전
        wait(100)
        move(0, 90, 100)                            # 조금 앞으로
        wait(100)
        move(100, 100, 100)                         # 오른쪽으로 제자리 회전
        move_black(30, 90)                          # 오른쪽으로 둥글게 돌아 선을 만날 때까지
        move(0, 100, 70)                            # 조금 앞으로
        move_black(-100, 50)                        # 왼쪽으로 제자리 회전하며 선을 찾는다
        last_error = 0                              # 회피 뒤 라인 주행을 처음 상태로
        mode = 'line'
        mk_side = 0
        mk_go = False
        zone_d = 10 ** 9                            # 회피하며 간 거리를 속도 표시 길이로 세지 않게

def move(steering, power, angle):
    # 바깥 바퀴(왼쪽으로 돌면 오른쪽 바퀴, 아니면 왼쪽 바퀴)가 angle도 움직이면 멈춘다
    m = rmu if steering < 0 else lmu
    a0 = m.angle()                                  # reset_angle 대신 시작값을 기억 (주행 거리가 흐트러지지 않게)
    while abs(m.angle() - a0) < angle:
        steering_drive(power, steering)
    stop()

def move_black(steering, power):
    # 바깥 센서 하나가 검은색(50 밑)을 볼 때까지 간다. 바깥 바퀴가 BLACK_LIMIT도 돌도록 못 보면 멈춘다
    m = rmu if steering < 0 else lmu
    a0 = m.angle()
    while True:
        left, right = normalizing(reflect_list)
        steering_drive(power, steering)
        if left < 50 or right < 50:
            break
        if abs(m.angle() - a0) > BLACK_LIMIT:
            print('move_black: no line')            # 안전 한도: 선을 못 찾음 → 멈춘다
            break
    stop()

############################################## 기록 ##############################################

def side_name(side):
    return '왼쪽' if side < 0 else '오른쪽'

def note(text):
    # 판단이 바뀐 순간을 적어 둔다. 달리는 동안은 출력하지 않는다 (루프가 느려지지 않게)
    if len(notes) < 400:
        notes.append((clock.time(), round(d), text))

def trace_row():
    # TRACE: 10 ms마다 한 줄 (출력 창이 1000줄쯤만 남겨서 880줄까지)
    if trace_t.time() >= 10 and len(rows) < 880:
        trace_t.reset()
        rows.append((clock.time(), round(d), mode, round(error), round(last_steer), round(last_l), round(last_r),
                     round(lmu.speed() * MM_PER_DEG), round(rmu.speed() * MM_PER_DEG), round(a), v, round(lv), round(rv),
                     line, mk_side, 1 if zone else 0))

def print_records():
    # 정지 버튼을 누르면 한꺼번에 출력한다
    print('--- 기록: 시간(초) 거리(mm) 판단')
    for i in range(len(notes)):
        print('%6.2f %6d  %s' % (notes[i][0] / 1000, notes[i][1], notes[i][2]))
        if i % 20 == 19:
            wait(10)                                # 출력이 밀려 잘리지 않게
    if loops > 0:
        print('--- 루프 평균 %.1f ms · turn_k %.2f' % (clock.time() / loops, turn_k))
    if TRACE:
        print('t_ms,d_mm,mode,error,steer,out_l,out_r,v_l,v_r,angle,ml_mV,lv,rv,line,mk,zone')
        for i in range(len(rows)):
            print(','.join(str(x) for x in rows[i]))
            if i % 20 == 19:
                wait(10)
    print('끝')

######################################### 학생이 고칠 값 #########################################
# 증상이 보이면 옆에 적힌 쪽으로 값을 바꾼다. 한 번에 하나만 바꾸고 같은 구간을 다시 달려 본다
#
# pid_control(이탈후 조향값, speed, kp, kd, 감속값) ← 메인 루프에서 바로 고친다
#   이탈후 조향값  코너를 돌고 새 선 바깥에 서면 ↑, 안쪽으로 파고들면 ↓ (100 = 제자리 회전). 바꾸면 REC_BACK도 같이 볼 것
#   speed          빠르기. 50·70이 아닌 값이면 평지에서 불빛이 초록인지 먼저 볼 것
#   kp             코너 뒤 선 가운데로 늦게 오면 ↑, 1초에 2~3번 빠르게 흔들리며 느려지면 ↓
#   kd             그 흔들림이 남으면 ↑, 곧은 길이 느리면 ↓ (Maker Line 잡음에도 곱해져 조향이 떨고 그만큼 느려진다)
#   감속값         선을 잃고 돌 때 speed에서 뺄 값

# 한 동작씩 시험: 1) 셋 다 끄고 선·코너·끊긴 선 → 2) USE_MARK를 켠다 → 3) USE_ZONE·USE_WALL을 켠다
USE_MARK = True     # 갈림 표시를 읽는다
USE_ZONE = True     # 속도 제한 표시를 읽는다
USE_WALL = True     # 벽을 피한다
TRACE = False       # True면 10 ms마다 값을 모아 정지할 때 출력한다 (출발부터 8.8초까지)

# 선 따라가기
ST_DEAD = 20        # 바닥 끌림 보정(실측: 좌우 dc 차 약 20까지 몸이 안 돈다). 빠르게 흔들리면 ↓, 코너 뒤 선 가운데로 늦게 오면 ↑ (kp를 올리면 같이 내린다)

# 코너: TURN_MAX까지 돈다 → REC_BACK만큼 되돌아 겨눈다 → SEARCH_MM까지 곧게 찾는다 → 없으면 처음부터
TURN_MAX = 90       # 보통 직각에서 선을 찾기 전에 되돌아 돌면 ↑, 나란한 걸 넘어 더 돌면 ↓
REC_BACK = 30       # 선과 나란히 지나치면 ↑, 선을 넘어 반대쪽으로 벗어나면 ↓ (이탈후 조향값이 36쯤이면 0)
SEARCH_MM = 150     # 곧게 찾는 거리(mm). 끊김(최대 100)보다 길게

# 끊긴 선
GAP_HOLD = 150      # 곧게 기다리는 거리(mm). 끊긴 선에서 너무 일찍 돌면 ↑

# 갈림 표시: 읽으면 표시 쪽으로 비켜 서서 따라가다가, 표시 쪽 바깥 센서에 갈래가 오면 그쪽으로 돈다
#   「표시 버림」은 코너 가로선에서도 나온다. 표시 자리에서 나오면 코너 뒤 자리를 늦게 잡은 것 → kp ↑ 또는 ST_DEAD ↑
#   합류점에서 잘못 꺾으면 기록에 「표시 읽음」이 있었나 본다. 없으면 표시를 못 읽은 것
MARK_BIAS = 50      # 비켜 서는 양 (50 = 선을 반대쪽 10 mm에 둔다)
MARK_ST = 40        # 갈래로 돌 때 조향값. 읽었는데 곧은 갈래로 가면 ↓
MARK_TURN = 10      # 읽었는데 곧은 갈래로 가면 ↑, 갈래를 넘어가 버리면 ↓

# 속도 제한 구간
ZONE_SPEED = 50     # 표시를 읽은 뒤의 speed. 50이면 359 mm/s, 65면 492 mm/s (500 밑으로)

# 산
K_BOOST = 0.15      # 산 중턱에서 멈추면 ↑, 덜컥거리면 ↓
DOWN_SPEED = 0.9    # 내리막이 빠르면 ↓, 너무 느리면 ↑

# 벽
WALL_MM = 223       # 초음파가 이 거리(mm) 안을 보면 멈추고 확인한다

########################################## main program ##########################################

while Button.CENTER not in ev3.buttons.pressed():
    wait(10)
while Button.CENTER in ev3.buttons.pressed():
    wait(10)                                        # 손을 뗀 뒤 움직인다 (로봇을 건드리지 않게)

# 반사광값: 선 위에서 자동 측정 (좌백, 좌검, 우백, 우검 순서 — 바깥 컬러 센서 둘)
reflect_list = calibrate(30, 30)                    # (좌우로 훑는 각도, 도는 파워)
print('reflect_list =', [round(x, 1) for x in reflect_list], ' ML =', ml.voltage(), 'mV')
if min(reflect_list[0] - reflect_list[1], reflect_list[2] - reflect_list[3]) < 10:
    ev3.speaker.beep(200, 600)                      # 흰색·검은색 차이가 너무 작음 = 선을 못 훑음 → 경고 후 기본값으로 출발
    reflect_list = [27,4, 27,3]                     # 연습 경기장 실측(바닥 위 16 mm). 대회장에선 거기서 잰 값으로

clock.reset()
try:
    while True:
        read_sensors()                              # 센서를 한 번만 읽는다
        split_step()                                # 갈림 표시를 읽었으면 비켜 서기·갈래로 돌기
        pid_control(70, 50, 0.3, 5, 2)              # (이탈후 조향값, speed, kp, kd, 감속값)
        read_marks()                                # 바깥 센서로 표시를 읽는다
        if USE_WALL and ul.distance() < WALL_MM:
            avoid_obstacle()                        # 벽을 피한다
        loops += 1
        if TRACE:
            trace_row()
finally:
    stop()
    print_records()
