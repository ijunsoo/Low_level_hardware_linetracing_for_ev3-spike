from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Button, Color
from pybricks.tools import wait, StopWatch

# Create your objects here.
ev3 = EV3Brick()
ev3.speaker.beep()

# =============================================================
#  v7 (2026-10-31): v6 기능 그대로, 조향 값은 실기에서 부드러웠던 v3 값 (흔들림 없는 안전판)
#   실기 v6 기록(diag_logs/elf_2026-10-31_v6_bb.txt): 선 따라가기 조향의 44%가 ±100 넘게 꽉 차서 좌우로 크게 휘청임
#    → 거의 못 나아가 '표시 쪽 따라가기'(550 mm)가 5.6초 동안 안 꺼짐. 시뮬도 같은 정도로 흔들렸는데 평가에서 빠뜨렸음
#    주범: 미분을 12루프(38ms) 간격으로 잰 것(kd가 사실상 12배) + CF(가운데 흐려짐 보정) 0.57
#   → kp·kd 0.18·2.13(미분 1루프), 회전 감쇠 0, CF 0, 가장자리 0.5, 표시 쪽 따라가기 350 mm
#   시뮬(9월드): 조향 포화 0% · 1.5 m까지 8.6초(v3 8.3초, v6 16.7초) · 첫 Y자 대각선 3/9(합류 통과 1) — 실기 확인 전
#  v6 (2026-10-31): v5 + 선 따라가기 중 방향을 90° 축으로 펴기 (SNAP_K)
#   시뮬 분석: 노치 마지막 코너를 약 35° 비스듬히 빠져나와, 표시 옆(코너 뒤 200 mm)에서도 12° 틀어지고 선보다 5~15 mm 왼쪽
#   → 오른쪽 센서가 표시에 안 닿아 대각선을 못 고름. 센서가 바퀴축 164 mm 앞이라 그냥 따라가면 164 mm마다 1/3로만 펴진다
#   → 경기장 선은 대부분 출발 방향 기준 0·90·180°: 로봇 방향이 그 축에서 SNAP_WIN° 안이면 축 쪽으로 SNAP_K만큼 당긴다
#     (표시 쪽을 따라가는 중·표시 후보·빠르게 도는 중(곡선)에는 끔)
#     0° 축 = 출발 뒤 SNAP_LEARN_MM 동안 선 위를 곧게 갈 때 방향의 평균 (로봇을 조금 비뚤게 놓아도 선 방향을 따름)
#   시뮬(17월드): 첫 Y자 대각선 v4 2/17 · v5 6/17(합류 통과 5) → v6 11/17(합류 통과 9), 평균 진행 2341 → 2710 mm — 실기 확인 전
#   출발 때 로봇을 5° 비뚤게 놓으면 대각선 3~4/9로 떨어짐 → 선과 나란히 놓을 것
#   아직: v4부터 시뮬에서 곧은 선 속도가 공칭의 절반쯤 (문턱 보정이 안쪽 바퀴를 깎음) · 오른쪽 아래 코너 뒤 끊긴 선에서 멈춤
#  v5 (2026-10-31): v4 + 갈림길 표시 읽기 → 표시 쪽 갈래로 (첫 Y자에서 대각선)
#   규정: 갈림길의 짧은 쪽 길 옆, 갈림 100 mm 이상 앞에 15×30 mm 표시 (선에서 15 mm 떨어짐). 합류 앞에도 있음
#   표시 = 가운데 센서가 선 위인 채 바깥 센서 하나만 MARK_MIN~MARK_MAX mm 검정, 그 뒤에도 선이 MARK_AFTER mm 이어짐
#    (코너는 바깥이 검정을 본 직후 선이 끝나고, 교차로는 양쪽 바깥이 함께 검정, 넓은 선은 너무 길다)
#   표시를 보면 PREFER_MM 동안 그쪽 가장자리를 가운데 센서로 따라간다 → 갈림에서 그쪽 갈래로 (바깥 센서는 가운데가 선을 벗어났을 때만)
#   표시를 고르기 전, 바깥 센서 하나만 검정이면(표시·코너 신호) 그쪽으로 당겨지지 않게 조향을 멈춘다
#   v4 대비 값: kp·kd 0.535·2.95 → 0.765·3.92, K_YAW 0.375 → 0.18, D_N 8 → 12, CF(가운데가 흐려지면 마지막으로 본 쪽) 추가
#   시뮬(17월드): 첫 Y자에서 대각선 v4 2/17 → v5 6/17 (그중 5번은 합류점까지 지나감), 평균 진행은 비슷 — 실기 확인 전
#   한계: 노치 마지막 코너를 비스듬히(약 35°) 빠져나와 곧게 펴지는 데 300 mm쯤 걸린다. 센서가 바퀴축 164 mm 앞이라
#        센서를 선 위에 둔 채로는 164 mm 갈 때마다 방향 오차가 약 1/3로만 준다 → 표시 옆을 비스듬히 지나면 표시를 못 본다
#   블랙박스 모드 바이트: 64 = 왼쪽 가장자리를 따라가는 중(해석기 '표시L'), 128 = 오른쪽('표시R')
#  v4 (2026-10-31): v3 + 작은 조향도 실제로 돌게 (스키드 문턱 보정) + 회전 감쇠 + 이탈 회전 더 빨리
#   실기 v3 기록: 되돌기는 한 번도 안 나왔고(파워 70은 쓰이지 않음), 이탈 회전은 그대로 파워 48이었다
#   또 바퀴 4개가 바닥에 끌려서, 좌우 dc 차 중 약 25는 회전에 못 쓰고 먹힌다 (기록 3개를 시뮬 바퀴 모형에 넣어 맞춤)
#   → 선 따라가기 조향은 최대 0.18 × 100 = 18이라 거의 안 돌았다 (조향 −15를 0.9초 줘도 엔코더 회전 0~16°/s)
#   → 첫 Y자에서 오른쪽 센서가 대각선을 봤는데도 못 꺾고 직진, 선을 바깥 센서에 걸친 채 나란히 감
#   → 선 따라가기·끊긴 선·찾기의 조향에 ST_DEAD를 보태 실제로 돌게 함
#   → 세게 돌게 하면 코너 뒤에 지나쳐 돌며 선을 비스듬히 가로지른다 → 회전 감쇠 K_YAW(엔코더 회전 속도)와
#     느린 미분(D_N 루프 전 error와 비교)으로 잡음. 이탈 회전은 조향 85 → 100 (제자리 회전, 파워는 48 그대로)
#   시뮬(문턱·루프 318번/초를 실기에 맞춘 뒤, 9월드): Y자에서는 둘 다 곧은 먼 길로 감. 사각형을 돌아 계속 간 판 v3 0/9 → v4 4/9
#   대각선(지름길)을 고르려면 갈림길 표시를 읽어야 함 (아직 없음) — 실기 확인 전
#  v3 (2026-10-31): v2 + 되돌기를 빠른 제자리 회전으로, 찾기는 목표 방향을 지킴
#   실기 v2 기록: 되돌기(조향 85·파워 48)가 30°에 0.5초 — 안쪽 바퀴 −34로는 제자리 회전 힘이 모자라 중간에 멈춤
#   → 되돌기 = 조향 BACK_ST·파워 BACK_POWER 제자리 회전, 찾기 = 원래 겨눌 방향(되돌기 목표)을 지킴 (넘어가도 바로잡음)
#  v2 (2026-10-31): 블랙박스 판 + '찾기'·'끊긴 선'에서 방향 유지
#   실기: 첫 Y자에서 '찾기'(search)로 곧게 가야 하는데 앞 회전이 남아 휘면서 다른 길로 감
#   → 찾기·끊긴 선에 들어가는 순간의 방향(엔코더 각도)을 기억하고, 그 방향에서 벗어난 만큼 반대로 조향 (K_HOLD)
#  블랙박스: 4ms마다 기록을 남겼다가 멈출 때 출력한다
#   기록: 센서 3개 원값 · 조향 · 파워 · 모드(선·끊김·이탈 회전·되돌기·찾기) · 오르막/내리막 · 엔코더 회전 속도
#   멈추는 법: 정지 버튼, 또는 선 따라가기(line)가 아닌 채 AUTO_STOP_MS가 지나면 스스로 멈춤 (실패한 순간이 남게)
#   멈추면 'EBB'로 시작하는 줄부터 끝까지 전부 복사해서 보내기 (출력에 몇 초 걸림)
#   PC: python3 sim/tools/elf_bb.py 로그.txt
# =============================================================
LOG_MS = 4                          # 기록 간격(ms)
LOG_N = 2500                        # 기록 수 (2500 × 약 4ms = 10초)
AUTO_STOP_MS = 3000                 # 선 따라가기가 아닌 채 이만큼(ms) 지나면 멈춤. 0 = 끔
LOG = bytearray(LOG_N * 8)          # [좌·가운데·우 원값, 조향+128, 파워, 모드, 회전속도/8+128, 앞 기록과의 간격 ms]
BB = [0, 0, 0, 0, 0, 0, 0, 0, 0]    # [기록 수, 제어 횟수, 마지막 기록 시각, 좌·가운데·우 원값, 좌·우 바퀴 속도 mm/s]
BB_T = StopWatch()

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

# 장애물 회피
K_HOLD = 5                          # 찾기·끊긴 선: 지킬 방향에서 1도(엔코더 각도) 벗어날 때마다 줄 조향 (곧게 안 펴지면 ↑, 좌우로 흔들리면 ↓)
HOLD_MAX = 80                       # 그 조향 한도
BACK_ST = 100                       # 되돌기 조향 (100 = 제자리 회전)
BACK_POWER = 70                     # 되돌기 파워 (48로는 제자리 회전 힘이 모자라 멈췄음. 너무 지나쳐 돌면 ↓)
BACK_LEAD = 10                      # 목표 이 각도(도) 앞에서 되돌기를 끝냄 — 도는 힘이 남아 더 돌고, 나머지는 찾기의 방향 유지가 맞춤
OFF_POWER = 48                      # 이탈 회전 파워 (v3와 같음). 빨라진 건 조향 85 → 100(제자리 회전, 안쪽 바퀴 −34 → −48) 덕
                                    #  시뮬: 55~70으로 올리면 코너를 지나쳐 돌아 오히려 느렸다. 코너에서 선을 못 찾고 멈칫하면 ↑
ST_DEAD = 20                        # 스키드 문턱 보정: 선 따라가기·끊긴 선·찾기 조향에 보태는 양 (실측 문턱은 좌우 dc 차 약 25)
                                    #  곧은 선에서 좌우로 떨면 ↓, 선이 바깥 센서로 밀려도 안 돌아오면 ↑
DEAD_RAMP = 4                       # 조향이 이만큼보다 작으면 보정도 그 비율만큼만 (0 근처에서 좌우로 튀지 않게)
K_YAW = 0.0                         # 회전 감쇠: 선 따라가기 중 엔코더로 본 회전 1°/s마다 반대로 줄 조향
                                    #  코너 뒤 선을 지나쳐 반대쪽으로 넘어가면 ↑, 곡선·코너를 못 따라 돌면 ↓
D_N = 1                             # 미분: error를 이만큼 전 루프와 비교 (1 = 바로 앞 루프, v3와 같음). 루프가 3ms라 바로 앞 루프와 비교하면 변화가 너무 작다
MARK_MIN = 12                       # 갈림길 표시: 바깥 센서 하나만 검정인 길이(mm)가 MARK_MIN 이상
MARK_MAX = 60                       #  MARK_MAX 이하이고 (표시 30 mm + 센서가 보는 폭)
MARK_AFTER = 20                     #  그 뒤로도 가운데 센서가 이만큼(mm) 선 위면 표시 (코너는 곧 선이 끝난다)
PREFER_MM = 350                     # 표시를 본 뒤 이 거리(mm) 동안 표시 쪽 가장자리를 따라간다 (표시는 갈림 100 mm 이상 앞)
EDGE_K = 0.5                        # 가장자리 따라가기 세기: 가운데 센서가 회색(50)이 되게 (갈림에서 갈래를 놓치면 ↑, 흔들리면 ↓)
CF = 0.0                            # 바깥 둘 다 흰색인데 가운데가 흐려지면: 선이 마지막으로 본 쪽으로 밀린 것으로 보고 그만큼 조향
                                    #  (가운데 하나만 선을 볼 때 생기는 '모르는 구간'을 줄임. EV3 최종판의 CF_GAIN과 같은 생각)
SNAP_K = 1.0                        # 90° 축으로 펴기: 축에서 1°(엔코더 각도) 벗어날 때마다 줄 조향 (코너 뒤 오래 비스듬하면 ↑, 곧은 선에서 흔들리면 ↓)
SNAP_WIN = 25                       # 로봇 방향이 축에서 이 각도(실제 °) 안일 때만 (대각선 30°·60° 갈래는 건드리지 않게)
SNAP_RATE = 60                      # 엔코더 회전 속도가 이보다(°/s) 빠르면 끔 — 곡선을 도는 중
SNAP_LEARN_MM = 250                 # 출발 뒤 이 거리(mm) 동안의 곧은 선 방향을 0° 축으로 삼는다 (그동안은 펴기를 안 함)
BLACK_LIMIT = 1500                  # move_black 안전 한도: 바퀴가 이만큼(도, 약 1 m) 돌도록 검은색을 못 만나면 멈춘다

############################################ function ############################################

def normalizing(reflect_list):
    # 센서마다 흰색 → 100, 검은색 → 0 으로 바꾸고, 0~100 밖은 자른다
    raw = (lc.reflection(), cc.reflection(), rc.reflection())
    BB[3], BB[4], BB[5] = raw               # 블랙박스용 원값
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
    BB[6] = real_l                                  # 블랙박스용
    BB[7] = real_r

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
line = ''                           # 바깥 센서가 마지막으로 검은색을 본 쪽 ('l' / 'r')
line_d = -10000                     # 바깥 센서가 마지막으로 조금이라도 어두웠던 거리(mm)
mode = 'line'
lost_d = 0                          # 선을 잃은 거리(mm). 'search'에서는 곧게 가기 시작한 거리
off_a = 0                           # 이탈 회전을 시작한 방향(도)
off_sign = 1                        # 이탈 회전 방향 (오른쪽 1, 왼쪽 -1)
found_d = -10000                    # 1)~3) 중에 선이 다시 보인 거리(mm)
rec_mode = ''                       # 그때 하던 것 ('off' / 'back' / 'search'), 아니면 ''
hold_a = 0                          # 찾기·끊긴 선에서 지킬 방향(도, robot_angle)
err_hist = [0] * D_N                # 지난 D_N 루프의 error (미분용, 돌아가며 덮어씀)
err_i = 0                           # 다음에 덮어쓸 자리
mk_state = 0                        # 갈림길 표시: 0 없음 · 1 후보(가운데 검정 + 바깥 하나 검정) · 2 선이 이어지나 보는 중
mk_side = ''                        # 후보 쪽 ('l' / 'r')
mk_d = 0                            # 후보(또는 확인)를 시작한 거리(mm)
prefer = ''                         # 표시를 봤다 → 이쪽 가장자리를 따라간다 ('l' / 'r' / '')
prefer_d = -10000                   # 표시를 확인한 거리(mm)
snap_a0 = 0                         # 90° 축 펴기의 0° 축(엔코더 각도) — 출발 뒤 곧은 선에서 잰다
snap_n = 0                          # 그 평균에 넣은 횟수

MODES = {'line': 0, 'gap': 1, 'off': 2, 'back': 3, 'search': 4}

def bb_log(steering, power):
    # 블랙박스 한 줄 (LOG_MS마다): 조향·파워는 이번에 준 값, 회전 속도는 엔코더 바퀴 속도 차(좌회전 +)
    BB[1] += 1
    now = BB_T.time()
    if now - BB[2] < LOG_MS:
        return
    gap = now - BB[2]
    BB[2] = now
    j = BB[0] % LOG_N * 8
    for q in range(3):
        x = int(BB[3 + q])
        LOG[j + q] = 0 if x < 0 else (255 if x > 255 else x)
    x = int(steering) + 128
    LOG[j + 3] = 0 if x < 0 else (255 if x > 255 else x)
    x = int(power)
    LOG[j + 4] = 0 if x < 0 else (255 if x > 255 else x)
    LOG[j + 5] = (MODES.get(mode, 7) | (8 if uphill else 0) | (16 if shown == Color.RED else 0)
                  | (32 if line == 'r' else 0) | (64 if prefer == 'l' else 0) | (128 if prefer == 'r' else 0))
    yr = (BB[7] - BB[6]) / AXLE * 57.2958           # 엔코더로 본 회전 속도 (°/s, 좌회전 +) — 미끄러짐 때문에 실제보다 turn_k배쯤 큼
    x = int(yr) // 8 + 128
    LOG[j + 6] = 0 if x < 0 else (255 if x > 255 else x)
    LOG[j + 7] = gap if gap < 255 else 255
    BB[0] += 1

def bb_print():
    # 멈출 때: 모터 세우고 기록 출력 (최신 → 과거, 출력이 잘려도 멈춘 순간이 남게)
    stop()
    print('STAT,base,loops,%d,ms,%d' % (BB[1], BB_T.time()))
    n = BB[0]
    m = n if n < LOG_N else LOG_N
    print('EBB,%d,%d,%s,%d,v7,new' % (LOG_MS, m, ','.join(str(int(v)) for v in reflect_list), int(turn_k * 100)))
    hx = '0123456789abcdef'
    s = ''
    for k in range(n - 1, n - 1 - m, -1):
        j = k % LOG_N * 8
        for q in range(8):
            b = LOG[j + q]
            s += hx[b >> 4] + hx[b & 15]
        if len(s) >= 192:
            print('EBD,' + s)
            s = ''
            wait(30)
    if s:
        print('EBD,' + s)
    print('# 끝 — EBB 줄부터 여기까지 복사해서 보내기')

def mark_read(lv, cv, rv, d):
    # 갈림길 표시 읽기 (위 「갈림길 표시」): mk_state 0 → 1 → 2 → prefer
    global mk_state, mk_side, mk_d, prefer, prefer_d
    l_blk = lv < 35
    r_blk = rv < 35
    if mk_state == 0:
        if cv < 55 and l_blk != r_blk:
            s = 'l' if l_blk else 'r'
            if prefer == '' or prefer == s:             # 고른 뒤엔 반대쪽(갈라져 나가는 다른 길)은 표시로 보지 않는다
                mk_state = 1
                mk_side = s
                mk_d = d
    elif mk_state == 1:
        side_blk = l_blk if mk_side == 'l' else r_blk
        other_blk = r_blk if mk_side == 'l' else l_blk
        if other_blk or d - mk_d > MARK_MAX:
            mk_state = 0                                # 양쪽 다 검정(교차로) · 너무 김(넓은 선·갈래)
        elif not side_blk:
            if d - mk_d >= MARK_MIN and cv < 75:
                mk_state = 2                            # 짧게 끝났고 가운데는 아직 선 위 → 선이 이어지는지 본다
                mk_d = d
            else:
                mk_state = 0
    elif mk_state == 2:
        side_v = lv if mk_side == 'l' else rv
        other_blk = r_blk if mk_side == 'l' else l_blk
        if cv > 85 or other_blk or side_v < 15:
            mk_state = 0                                # 선이 끝남(코너: 가운데가 거의 흰색) · 반대쪽 검정 · 같은 쪽에 또 검정
                                                        #  (표시 끝의 회색 깜빡임은 무시: 같은 쪽은 15 밑일 때만)
        elif d - mk_d > MARK_AFTER:
            prefer = mk_side                            # 표시 확인
            prefer_d = d
            mk_state = 0
    if prefer != '' and d - prefer_d > PREFER_MM:
        prefer = ''

def pid_control(st, speed, kp, kd):         # (이탈후 조향값, speed, kp, kd)
    # 함수 밖의 변수를 고쳐 쓴다 (위 「pid_control()이 기억하는 것」)
    global line, line_d, mode, lost_d, off_a, off_sign, found_d, rec_mode, hold_a, err_i
    global mk_state, mk_side, mk_d, prefer, prefer_d, snap_a0, snap_n
    respeed = speed
    # 라인트레이싱 - PID control
    lv, cv, rv = normalizing(reflect_list)
    d = (lmu.angle() + rmu.angle()) / 2 * MM_PER_DEG    # 주행 거리(mm) = 좌우 바퀴 평균
    a = robot_angle()                                   # 로봇이 돈 각도(도, 오른쪽 +)
    error = (lv + cv) - (cv + rv)                       # 선이 왼쪽 센서 쪽이면 − (왼쪽으로 돈다), 오른쪽이면 +
    if lv > 71 and rv > 71:
        error = error + CF * cv * (1 if line == 'r' else (-1 if line == 'l' else 0))
    mark_read(lv, cv, rv, d)
    if prefer != '':
        # 표시 쪽 가장자리를 가운데 센서로 따라간다 (가운데가 회색 50): 갈림에서 가장자리가 그쪽 갈래로 이어진다
        # 바깥 센서의 검정(다른 갈래·표시)은 가운데가 선을 벗어났을 때만 본다
        error = EDGE_K * (50 - cv) * (1 if prefer == 'r' else -1)
        if cv > 70:
            error = error + (lv - rv)
    if mk_state == 1 and prefer == '':
        error = 0                                       # 가운데가 선 위인데 바깥 하나만 검정(표시·코너 신호): 끌려가지 않는다
    differential = error - err_hist[err_i]              # D_N 루프 전과 비교한 변화
    err_hist[err_i] = error
    err_i = (err_i + 1) % D_N
    steering = (kp * error) + (kd * differential)

    # 라인 이탈여부 판단: 세 센서가 모두 흰색(71 넘게)이면 선을 잃은 것
    if lv > 71 and cv > 71 and rv > 71:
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
            else:
                mode = 'gap'                        # 아니면 끊긴 선
                hold_a = a                          # 이 방향으로 곧게
        if mode == 'gap' and d - lost_d > GAP_HOLD:
            mode = 'off'                            # 끊긴 선 너머가 너무 오래 안 나온다 → 코너처럼 돈다
            off_a = a
        if mode == 'search' and d - lost_d > SEARCH_MM:
            mode = 'off'                            # 3)에서도 없다 → 이 자리에서 1)부터 다시
            off_a = a
        if mode == 'off' and (a - off_a) * off_sign > TURN_MAX * turn_k:
            mode = 'back'                           # 1) 이만큼 돌아도 없다 → 2) 조금 되돌아 선 쪽으로 겨눈다
        if mode == 'back' and (a - off_a) * off_sign < (TURN_MAX - REC_BACK + BACK_LEAD) * turn_k:
            mode = 'search'                         # 2) REC_BACK만큼 되돌았다 → 3) 곧게 가며 찾는다
            hold_a = off_a + (TURN_MAX - REC_BACK) * turn_k * off_sign   # 겨눌 방향 = 되돌기 목표 (빨리 돌다 넘어간 만큼은 아래에서 되잡음)
            lost_d = d

        # 모드대로 조향
        if mode == 'gap' or mode == 'search':
            steering = K_HOLD * (hold_a - a)        # 기억한 방향으로 곧게: 오른쪽으로 더 돌았으면(+) 왼쪽으로
            steering = max(-HOLD_MAX, min(HOLD_MAX, steering))
        else:
            if mode == 'off':
                steering = st * off_sign            # 이탈: 마지막으로 본 쪽으로 회전
                respeed = OFF_POWER
            else:
                steering = -BACK_ST * off_sign      # 'back': 반대로 조금 되돌아 돈다 (빠른 제자리 회전)
                respeed = BACK_POWER
    else:                                           # 선이 보인다 → 선 따라가기
        if mode == 'off' or mode == 'back' or mode == 'search':
            found_d = d                             # 찾던 중 선이 보였다 → 조각인지 잠깐 지켜본다
            rec_mode = mode
        elif mode == 'gap':
            rec_mode = ''
        respeed = speed
        mode = 'line'
    yaw = (BB[7] - BB[6]) / AXLE * 57.2958             # 엔코더로 본 회전 속도 (°/s, 왼쪽 +)
    if mode == 'line' and d < SNAP_LEARN_MM:
        if cv < 40 and lv > 71 and rv > 71 and abs(yaw) < 30:
            snap_n += 1
            snap_a0 = snap_a0 + (a - snap_a0) / snap_n  # 출발 뒤 곧은 선에서의 방향 평균 = 0° 축
    elif mode == 'line' and prefer == '' and mk_state == 0 and abs(yaw) < SNAP_RATE:
        # 90° 축으로 펴기: 0° 축(snap_a0)에서 90°씩 떨어진 축 중 가장 가까운 쪽으로 당긴다
        q = 90 * turn_k
        ax = snap_a0 + round((a - snap_a0) / q) * q
        if abs(a - ax) < SNAP_WIN * turn_k:
            steering = steering + SNAP_K * (ax - a)
    if mode == 'line':
        # 회전 감쇠: steering_drive()가 지난번에 잰 좌우 바퀴 속도(BB[6]·BB[7], mm/s)로 본 회전을 반대로 잡는다
        # (왼쪽으로 돌고 있으면 + → 오른쪽으로). 코너에서 선을 찾은 뒤 지나쳐 도는 것을 멈춘다
        steering = steering + K_YAW * (BB[7] - BB[6]) / AXLE * 57.2958
    if mode != 'off' and mode != 'back':
        # 스키드 문턱 보정: 바퀴 4개가 바닥에 끌려 좌우 dc 차 약 25는 회전에 못 쓴다 → 그만큼 보태서 작은 조향도 실제로 돌게
        steering = steering + ST_DEAD * max(-1, min(1, steering / DEAD_RAMP))
    # steering_drive() 함수로 구동
    steering_drive(respeed, steering)

    # 두개의 컬러센서 중 어느것이 검은색을 측정하였는가? (바깥 센서 47 밑) → 선을 잃으면 그쪽으로 돈다
    if lv < 47 or rv < 47:
        if lv < 47 and not (prefer == 'r' and cv < 50):
            line = 'l'
        elif rv < 47 and not (prefer == 'l' and cv < 50):
            line = 'r'
    # 바깥 센서가 조금이라도 어두웠던(71 밑) 거리: 코너인지 끊긴 선인지 가를 때 쓴다
    # (빨리 지나가는 코너에선 가로선을 흐리게만 볼 수 있다 → 애매하면 원래처럼 도는 쪽으로)
    if lv < 71 or rv < 71:
        line_d = d

    bb_log(steering, respeed)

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

not_line = StopWatch()                              # 선 따라가기가 아닌 채 지난 시간
BB_T.reset()                                        # 블랙박스 시각은 출발부터 (STAT의 ms = 달린 시간 → 초당 제어 횟수가 맞게)
try:
    while True:
        # speed를 50·70이 아닌 값으로 바꾸면 평지에서 불빛이 초록인지 먼저 볼 것 (평지 속도식은 50·70에서 잰 값)
        # 이탈후 조향값 85: 코너에서 앞으로 나아가며 도는 정도 (100이면 제자리)
        pid_control(100, 50, 0.18, 2.13)    # (이탈후 조향값, speed, kp, kd) — v3 값 (v6 0.765·3.92는 실기에서 크게 흔들림)
                                            # v3까지 (85, 50, 0.18, 2.13): 스키드 문턱 탓에 kp 0.18로는 거의 안 돌았음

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
                for i in range(D_N):
                    err_hist[i] = 0                     # 회피 뒤 라인 주행을 처음 상태로 (미분 기록 비우기)
                mode = 'line'
        if mode == 'line':
            not_line.reset()
        elif AUTO_STOP_MS and not_line.time() > AUTO_STOP_MS:
            print('AUTO_STOP: 선을 못 찾은 채', AUTO_STOP_MS, 'ms')
            break
finally:
    bb_print()
