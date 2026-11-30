from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Color
from pybricks.tools import wait, StopWatch
try:
    from pybricks.iodevices import LUMPDevice   # 센서 모드를 직접 골라 읽음 (빨간 불 반사광)
except ImportError:
    LUMPDevice = None

# =============================================================
#  Robotex Line Following Enhanced — EV3 · 오른쪽 가장자리 따라가기 (2026-10-31) · Pybricks v4
#  elf_merge3 (2026-10-31 밤) = elf_merge2에서 '흰색이면 곧게'를 진짜 끊긴 선일 때만 하도록 바꾼 판 — 맨 아래 한 줄은 그대로
#   · 곧게 가는 건 라인이 갑자기 끝났고(가운데가 가장자리에서 GAP_FAST_MM 안에 흰색) 로봇이 거의 안 돌고 있었을 때만
#     (최근 회전 속도 평균 < GAP_YAW). 흔들리다 놓친 것은 곧게 가지 않고 바로 라인 쪽으로 돌아옴
#   · 끊긴 곳에서는 지금 방향이 아니라 직전 몇 cm의 평균 방향(엔코더)을 지킴. 코너 뒤 POST_CORNER_MM 안이면
#     '코너 들어가기 전 방향 ± 90°'를 지킴 → 점선 구간·오른쪽 아래 '코너 → 짧은 선 → 끊김'에서 몸이 덜 돌아 있어도 똑바로
#   · 코너에서 75°까지 돌아도 못 찾으면 곧게 가던 것도 지금 방향이 아니라 '코너 앞 방향 ± 90°'로
#   · 시뮬(17월드): 대각선 96%, 합류점 71 → 76%, 평균 진행 4.0 → 4.6m, 흔들림 14 → 19°/m (elf_merge 22)
#  elf_merge2 (2026-10-31 밤) = elf_merge(실기에서 가장 멀리 감, 60초)에서 좌우 흔들림만 줄인 판 — 맨 아래 한 줄은 그대로 실행
#   · 바꾼 값 (elf_merge → elf_merge2): POWER 50 → 45, KP_SIDE 0.514 → 0.353 (가운데가 흰색이고 옆 센서가 라인을 볼 때
#     꺾는 세기 — 실기 지그재그는 대부분 여기서 세게 꺾어 반대쪽으로 넘어감), KD 2.834 → 2.129, DEAD_RAMP 6 → 8
#     (문턱 보정이 0 근처에서 ±16씩 뒤집히는 것을 부드럽게), KG 80 → 82
#   · 시뮬(17월드): 흔들림 22 → 14°/m, 첫 Y자 대각선 96% 그대로, 1.65m 8.5 → 9.4초(조금 느림), 합류점 76 → 71%
#  elf_merge = elf_edge(가장자리 따라가기) + elf_final2에서 실기로 확인된 고침
#  = elf_final.py(합친 코드)의 뼈대(장치 연결·센서 대기·자동보정·산·벽 피하기·속도 제한·블랙박스) + 새 라인 따라가기
#  왜 바꿨나 (실기 elf_final 블랙박스 diag_logs/elf_2026-10-31_final_bb.txt):
#   · 가운데 센서를 라인 한가운데에 두면 작은 조향(±18)은 바퀴 4개 스키드 문턱(좌우 파워 차 약 25)을 못 넘어 안 돌고,
#     라인을 놓친 뒤 ±100 강제 회전으로만 돌아와 지그재그 (2.4초에 조향 포화 88번)
#   · 오른쪽 센서가 선 중심에서 24mm라 오른쪽 표시(선 중심에서 22.5~37.5mm)에 반만 걸려 곧게 들어가도 못 봄
#  어떻게 따라가나 (사용자 제안: 왼쪽·가운데로 따라가고 오른쪽은 감지):
#   · 가운데 센서를 라인 오른쪽 가장자리(회색 EDGE%)에 둔다. 가장자리 ±5mm 안에서는 값이 고르게 변해서 작은 벗어남도
#     크기와 방향이 함께 보임. 오른쪽 센서는 선 중심에서 약 31mm = 오른쪽 표시 한가운데
#   · 오른쪽 가장자리는 갈림길에서 오른쪽 갈래로 이어짐 → 첫 Y자에서 대각선(지름길), 합류점에서 남쪽으로 저절로 감
#   · 가운데가 흰색이고 왼쪽 센서가 라인을 봄 → 오른쪽으로 많이 벗어남 → 세게 왼쪽 (KP_SIDE)
#     가운데가 흰색이고 오른쪽 센서가 라인을 봄 → 라인을 왼쪽으로 넘어감 → 세게 오른쪽
#   · 스키드 문턱 보정 ST_DEAD: 조향에 문턱만큼 보태 작은 조향도 실제로 돌게 (DEAD_RAMP 안에선 비율만큼)
#   · 오른쪽 표시(15×30mm): 오른쪽 센서만 15~45mm 검정 → MARK_KEEP 동안 교차로 규칙(모두 검정 → 곧게)을 끄고
#     왼쪽 센서의 검정(왼쪽 갈래)을 무시 → 합류점의 검정 덩어리를 교차로로 착각하지 않고 오른쪽으로
#   · 속도 제한 표시(15×60mm): 오른쪽 센서만 ZONE_MM 넘게 검정 → 끝까지 ZONE_POWER
#   · 세 센서 모두 흰색 = 놓침, 세 가지로 나눔
#       코너: 놓치기 직전 GAP_SIDE_MM 안에 옆 센서가 꺾인 선을 봄 → CORNER_PAST 곧게 → 그쪽으로 제자리 회전(CORNER_DEG까지)
#       끊긴 선: 가운데가 가장자리에서 GAP_FAST_MM 안에 갑자기 흰색 → GAP_MM까지 곧게
#       흘러 나감: 천천히 흰색 → 기억 쪽으로 DRIFT_ST부터 1mm마다 DRIFT_K씩 세게, DRIFT_MM 넘으면 제자리 회전
#   · 놓쳤을 때 돌 쪽(기억): 왼쪽 센서 검정 → 왼쪽 / 오른쪽 센서 검정이고 가운데가 라인 근처 → 오른쪽(직각·갈래)
#     / 가운데가 가장자리에서 흰색 → 왼쪽 / 가운데가 검정을 지나 흰색(라인을 가로지름) → 오른쪽
#   · 왼쪽 표시는 못 봄 → 지름길이 왼쪽인 갈림길(두 번째 Y자)은 먼 길로 (규정상 먼 길도 됨)
#   · 출발 전 스윕 보정(SWEEP_CAL): 제자리에서 좌우로 20°씩 돌며 세 센서가 라인을 지나가게 해서 흰·검을 직접 잼.
#     가장자리 따라가기는 가운데 센서의 흰색 값이 틀리면 흰 바닥을 회색 가장자리로 착각해 라인 밖을 곧게 감
#     (실기 2026-10-31: VALUE 가운데 흰색 37 → 실제 흰 바닥 31, diag_logs/elf_2026-10-31_edge_bb.txt)
#   · 산·시소(오르막 힘 보태기·내리막 덜 주기)와 벽 피하기(초음파 S4)는 elf_final 그대로
#  값은 실기에 맞춘 시뮬(루프 318번/초, 스키드 문턱 25)과 무작위 월드로 맞춘 것 — 실기에서는 다를 수 있음
#
#  사용법
#   1) ev3/ev3_value.py로 빛값을 재서, 나온 VALUE 줄을 맨 아래 line_trace(...)의 VALUE에 붙여 넣는다
#      (빨간 불로 달릴 땐 두 파일 다 RED_LIGHT = True: ev3_value.py가 주는 VALUE_RED·VALUE0 줄을 고급 설정에)
#   2) 로봇을 라인 위에 놓고(가운데 센서는 라인 위, 좌우 센서는 흰 바닥) 실행 → 센서가 준비되면 제자리에서
#      좌우로 한 번 흔들어(스윕 보정, 약 1초) 센서를 잰 뒤 출발 — 출발 문 뒤에서 하므로 기록에 안 들어감
#   3) 브릭 화면: START · PORT WAIT(장치 연결 다시 시도) · SENSOR CHECK · WAIT(주황 불, 센서 기다림) · READY
#      · ERROR(빨간 불) · LOG...(기록 출력 중) → DONE
#      주행 중 불빛: 초록 = 라인 다시 찾음 · 노랑 = 제자리 회전(코너·오래 놓침)
#   4) 연습 땐 AUTO_STOP=True: 라인을 오래 잃으면 스스로 멈추고 마지막 2초 기록을 출력한다
#      (python3 sim/bb_parse.py 로그.txt 로 해석 — 머리줄 끝 'edge'로 이 방식의 상태를 읽음). 대회 땐 AUTO_STOP=False
#  배선: 컬러센서 S1 좌 · S2 가운데 · S3 우 (일렬 24.2mm 간격, 바퀴축 앞 16.4cm) / 초음파 S4 / 모터 A·B 좌 · C·D 우
#  자이로 없이 좌우 모터 각도 차로 회전 속도를 잰다 (YAW_ENC_K)
#  센서: 기본은 RGB 반사광 — ColorSensor.reflection()은 Pybricks 4.1부터 빨강·초록·파랑 세 색으로 잰 반사광의
#   평균이다(그래서 컬러빛이 깜빡임). 실기(2026-10-24)에서 빨간 불 반사광보다 라인을 잘 따라가서 기본으로 쓴다.
#   RED_LIGHT = True면 SPIKE 최종판처럼 빨간 불 반사광 (LUMPDevice raw 모드 3, 안 되면 반사광 % 모드 0)
#  모든 회전은 파워 그대로 조향만으로 한다 (코너는 조금 더 간 뒤 제자리 회전, 브레이크 없음)
#  만든 과정·실험 기록: README.md, github.com/ijunsoo/Low_level_hardware_linetracing_for_ev3-spike
# =============================================================

# ======= 고급 설정 (실험으로 맞춘 값 — 보통은 그대로. 바꿀 값은 맨 아래 한 줄) ======= #
RED_LIGHT = False       # 센서 빛: False = RGB 반사광(기본, 실기에서 더 잘 달림) / True = 빨간 불 반사광 → 아래 세 줄을 씀
VALUE_RED = [87, 17, 121, 21, 121, 19]  # 빨간 불 raw 빛값 (EV3 실측 2026-10-24) — RED_LIGHT = True면 맨 아래 VALUE 대신 씀
RAW_MODE = True         # 빨간 불: raw 모드 3 (% 반사광보다 값이 약 3배 촘촘). False면 반사광 %(모드 0)와 VALUE0
VALUE0 = [22, 2, 22, 2, 37, 4]  # 빨간 불 반사광 %(모드 0) 빛값 — raw가 3초 넘게 0만 줄 때도 이걸로 바꿔 씀 (지금은 SPIKE 임시값)
AUTO_CAL = True         # 출발 자세(가운데 = 라인, 좌우 = 흰 바닥)에서 흰색을 다시 재서 VALUE 보정
SWEEP_CAL = True        # 출발 전 제자리에서 좌우로 SWEEP_DEG씩 돌며 세 센서가 라인을 지나가게 해서 흰·검을 직접 잼
                        #  (가장자리 따라가기는 가운데 센서의 흰색 값이 틀리면 흰 바닥을 회색 가장자리로 착각함)
SWEEP_DEG = 20          #  좌우로 도는 각도(°, 엔코더) — 센서가 옆으로 약 6cm 움직임
SWEEP_POWER = 35        #  그때 바퀴 파워
SWEEP_MIN = 8           #  센서마다 흰·검 차이가 이보다 작으면(라인을 못 지남) 스윕 값을 안 씀
G_CLAMP = 90            # 회전 감쇠가 조향에 더할 수 있는 최대값
MAX_STEER_DELTA = 68    # 한 번에 바꿀 수 있는 조향 크기
W_NORM = 81             # 흰색 문턱 (정규화 0~100)
BLACK_MID = 51          # 검정 문턱
FORCE_MS = 2            # 센서 값이 안 바뀌어도 이 간격(ms)마다 한 번은 제어
OFF_STOP_MS = 1800      # AUTO_STOP: 세 센서가 모두 흰색으로 이만큼(ms) 지속되면 멈춤 (코너 지나가기+회전+끊긴 선)
DARK_STOP_MS = 300      #            모두 검정
GRAY_STOP_MS = 600      #            모두 회색 (매트 밖)
LOG_MS = 4              # 블랙박스 기록 간격 (ms)
LOG_N = 500             # 블랙박스 기록 수 (500 × 4ms = 2초)
# ---- Line Following Enhanced 추가 ---- #
WHEEL_MM = 81.6         # 바퀴 지름 (주행 거리 계산용, 모터각 = 바퀴각)
GAP_MM = 150            # 끊긴 선: 이 거리(mm)까지 곧게 (규정: 끊김 ≤ 10cm)
EDGE = 67               # 가장자리 따라가기: 가운데 센서를 이 회색(정규화 %)에 둠 (얇은 선은 가장 진해도 50% 정도라 50보다 높게)
BLK = 28                # 이보다 어두우면 검정 (정규화 %)
WHT = 80                # 이보다 밝으면 흰색
KP_SIDE = 0.353           # 가운데가 흰색이고 옆 센서가 라인을 볼 때(많이 벗어남)의 게인 — 맨 아래 KP는 가운데가 가장자리 근처일 때
KD = 2.129                # 오차 변화(D_N 루프 사이)에 곱하는 값 — 좌우로 출렁이면 ↑, 덜덜 떨면 ↓
D_N = 4                 # 미분: 이만큼 전 루프와 비교 (루프 약 3ms)
D_MAX = 25              # 미분이 조향에 더할 수 있는 최대 크기 (가장자리 ↔ 옆 센서 구간이 바뀔 때 오차가 튀어서 −109 같은 큰 조향이 나오던 것 막음)
ST_DEAD = 16            # 스키드 문턱 보정: 라인을 볼 때 조향에 보탬 (실기 문턱 좌우 파워 차 약 25) — 덜덜 떨면 ↓
DEAD_RAMP = 8           #  조향이 이만큼보다 작으면 보정도 그 비율만큼만
GAP_FAST_MM = 10        # 가운데가 가장자리에서 흰색이 되기까지 이 거리(mm)보다 짧고 …
GAP_YAW = 40            #  … 그때 로봇이 거의 안 돌고 있었으면(최근 회전 속도 평균 °/s 이하) 끊긴 선 → 곧게.
                        #  흔들리다 놓친 것(실기: 가장자리 회색 꼬리)은 회전 속도가 커서 곧게 가지 않고 라인 쪽으로 돌아옴
POST_CORNER_MM = 450    # 코너 뒤 이 거리(mm) 안의 끊긴 선은 '코너 앞 방향 ± CORNER_TURN°'로 곧게 (코너 직후엔 몸이 덜 돌아 있어서
CORNER_TURN = 90        #  지금 방향이나 평균 방향은 틀림 — 연습장의 오른쪽 아래 '코너→짧은 선→끊김', 왼쪽 점선 구간)
GAP_HK = 1.0            # 끊긴 선을 곧게 갈 때: 직전 평균 방향에서 1° 틀어질 때마다 이만큼 반대로 조향 (점선 사이를 똑바로)
GAP_RUN_MM = 160        # 끊긴 선을 지난 뒤 이 거리(mm) 안에 또 놓치면 그것도 끊긴 선 (점선 구간)
GAP_KICK = 0            # 끊긴 선으로 곧게 가기 전에 기억 쪽(보통 왼쪽)으로 이만큼 살짝 꺾음 (0 = 끔, 얇은 선 시험 중) …
GAP_KICK_MM = 12        #  … 이 거리(mm) 동안 — 굵은 선 끝에 얇은 선(5mm)이 왼쪽으로 붙은 곳에서 얇은 선을 찾게
DRIFT_ST = 47           # 가장자리에서 천천히 흘러 나가 놓쳤을 때 기억 쪽으로 이만큼 조향하고 …
DRIFT_K = 1.476           #  … 1mm 갈 때마다 이만큼 더 세게 (갑자기 세게 꺾으면 반대로 넘어가 출렁임) …
DRIFT_MM = 126           #  … 이 거리(mm)까지. 그래도 못 찾으면 제자리 회전
DARK_K = 0.0            # 가운데가 검정(라인 안)에 머문 1mm마다 오차를 이만큼 더 (오래 안쪽이면 점점 세게 오른쪽)
CORNER_PAST = 44       # 코너(옆 센서가 꺾인 선을 본 뒤 놓침): 이 거리(mm)만큼 곧게 더 가서 바퀴축을 코너 가까이 둔 뒤 제자리 회전
CORNER_DEG = 75         #  제자리 회전은 코너 앞 방향에서 이 각도(°, 엔코더)까지 — 그래도 못 찾으면 곧게(끊긴 선) 갔다가 다시 회전
CORNER_REF_MM = 0     #  같은 쪽 코너로 이 거리(mm) 안에 또 놓치면(코너 뒤 짧은 선 → 끊김) 같은 코너로 보고 처음 방향에서 잼
FOUND_MARGIN = 12       # 놓친 뒤에는 WHT보다 이만큼 더 진해야 '다시 찾음' (흰 바닥 떨림으로 놓침 상태가 풀리지 않게)
CROSS_MM = 47           # 가운데가 검정을 본 뒤 이 거리(mm) 안에 흰색이 되면 라인을 가로질러 나간 것 → 라인은 오른쪽
MARK_KEEP = 300         # 오른쪽 표시(15×30mm)를 본 뒤 이 거리(mm) 동안: 교차로 규칙(모두 검정 → 곧게)을 끄고 왼쪽 갈래는 무시 → 합류·갈림에서 오른쪽
GAP_SIDE_MM = 40        # 놓치기 전 이 거리(mm) 안에 옆 센서가 꺾인 선을 봤으면 코너 → CORNER_PAST 뒤 제자리 회전
MARK_MIN = 15           # 표시: 오른쪽 센서에만 검정이 이 길이(mm) 이상 …
MARK_SPLIT = 45         #  … 이하 = 갈림길·합류 표시(15×30mm) → MARK_KEEP 동안 오른쪽 길
ZONE_MM = 40            # 오른쪽 센서가 이 길이(mm) 넘게 검정 = 속도 제한 표시(15×60mm, 갈림길 표시는 30mm)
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


def run(VALUE, POWER, KP, KG, ST_BANK, AUTO_STOP):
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
    if SWEEP_CAL:                                   # 제자리 스윕: 오른쪽 → 왼쪽 → 처음 방향
        show("SWEEP")
        buf = ([], [], [])                          # 세 센서 읽은 값 전부
        a0 = encR.angle() - encL.angle()
        lim = SWEEP_DEG * 1000 // YAW_K             # 그 각도만큼의 (우 − 좌) 모터 각도
        for tgt, sgn in ((-lim, 1), (lim, -1), (0, 1)):
            t_sw = StopWatch()
            while t_sw.time() < 1500:
                h = encR.angle() - encL.angle() - a0
                if (sgn > 0 and h <= tgt) or (sgn < 0 and h >= tgt):
                    break
                for m in LM:
                    m.dc(sgn * SWEEP_POWER)         # sgn +1 = 오른쪽으로 제자리 회전
                for m in RM:
                    m.dc(-sgn * SWEEP_POWER)
                v = rd3()
                for i in range(3):
                    buf[i].append(v[i])
        for m in LM + RM:
            m.brake()
        wait(200)
        cal = []
        for q in buf:                               # 흰색 = 밝은 쪽 절반의 가운데값, 검정 = 어두운 쪽 1/4의 가운데값 (잡음에 안 치우침)
            hi, lo = max(q), min(q)
            if len(q) < 10 or hi - lo < SWEEP_MIN:
                break
            mid = (hi + lo) // 2
            up = sorted([x for x in q if x > mid])
            dn = sorted([x for x in q if x <= (lo + mid) // 2])
            w = up[len(up) // 2]
            b = dn[len(dn) // 2]
            if w - b < SWEEP_MIN:
                break
            cal += [w, b]
        if len(cal) == 6:
            wL, bL, wR, bR, wF, bF = cal
            print("스윕 보정 VALUE", cal)
        else:
            print("스윕 보정 안 함 (센서가 라인을 못 지남) — 로봇을 라인 위에 놓고 출발할 것")
    RUN_VAL[0] = [wL, bL, wR, bR, wF, bF]          # 자동보정 뒤 실제로 쓴 값
    gL, gR, gF = wL - bL, wR - bR, wF - bF

    pL, pR, pF = rd3()

    prev_steer = 0
    mem = -1                # 라인을 놓쳤을 때 돌 쪽 (−1 왼쪽, +1 오른쪽)
    yema = 0                # 최근 회전 속도 크기 평균 (°/s × 16, 약 0.1초)
    h_avg = encR.angle() - encL.angle()     # 라인을 따라갈 때의 평균 방향 (우 − 좌 모터 각도)
    h_hold = h_avg          # 끊긴 선에서 지킬 방향
    h_line = h_avg          # 마지막 코너를 다 돈 뒤의 라인 방향
    p_nF = 0                # 지난번 가운데 정규화 값 (가장자리에서 흰색으로 벗어나는 순간을 봄)
    e_hist = [0] * D_N      # 지난 D_N 루프의 오차 (미분용)
    e_i = 0
    lost_d = -1.0           # 라인을 놓친 거리(mm), 아니면 −1
    side_d = -10000.0       # 옆 센서가 꺾인 선(왼쪽 검정, 또는 가운데가 라인 근처일 때 오른쪽 검정)을 마지막으로 본 거리
    edge_d = 0.0            # 가운데가 가장자리(EDGE)보다 진했던 마지막 거리
    gap_d = -10000.0        # 끊긴 선으로 놓친 마지막 거리
    lmode = 0               # 이번 놓침: 0 흘러 나감(기억 쪽으로) · 1 끊긴 선(곧게) · 2 코너(곧게 조금 → 회전)
    h_ref = 0               # 코너를 시작할 때 (우 − 좌) 모터 각도 = 코너 앞 라인 방향
    ep_d = -10000.0         # 그 코너를 시작한 거리
    ep_mem = 0              # 그 코너의 방향
    past = False            # 이번 놓침에서 코너를 지나가기(CORNER_PAST)를 하나
    c_dark_d = -10000.0     # 가운데가 마지막으로 검정(라인 안)을 본 거리
    dark0 = 0.0             # 가운데가 검정이 된 거리 (계속 검정인 동안)
    mark_d = -10000.0       # 오른쪽 표시를 마지막으로 본 거리
    li = 0                  # 블랙박스 기록 수
    t_log = 0
    t_step = 0
    t_allw = -1             # 세 센서 모두 흰색이 시작된 시각 (AUTO_STOP)
    t_alld = -1             # 모두 검정
    t_allg = -1             # 모두 회색
    zd = -1.0               # 오른쪽 센서만 검정이 시작된 거리 (속도 제한 표시 15×60mm 찾기)
    zone = False
    t_us = 0
    shown = 0
    sw = StopWatch()

    def nrm():
        # 벽 피하기에서 선 찾기용: 좌·우 정규화 값
        a, b, c = rd3()
        return (min(max(a, bL), wL) - bL) * 100 // gL, (min(max(b, bR), wR) - bR) * 100 // gR

    while True:
        # ---- 센서 읽기 ---- #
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
        if rL == pL and rR == pR and rF == pF and now - t_step < FORCE_MS:
            continue                                # 새 센서 값이 올 때만 제어
        pL, pR, pF = rL, rR, rF
        STAT[0] += 1
        t_step = now
        yr = yaw_rate()                             # 회전 속도(좌 +) — 엔코더 각도도 여기서 한 번 읽음
        yema += ((yr if yr > 0 else -yr) * 16 - yema) // 32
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

        # ---- 놓쳤을 때 돌 쪽 기억 ---- #
        if nF < BLK:
            if d - c_dark_d > 3:
                dark0 = d                           # 검정이 새로 시작
            c_dark_d = d
        if nL < BLK and d - mark_d > MARK_KEEP:
            mem = -1                                # 왼쪽 센서가 라인을 봄 → 라인은 왼쪽 (오른쪽 표시 뒤에는 왼쪽 갈래라 무시)
            side_d = d
        elif nR < BLK and nF < WHT:
            mem = 1                                 # 오른쪽 센서 검정 + 가운데도 라인 근처 → 오른쪽 직각·갈래
            side_d = d
        elif nF > WHT and nR <= WHT and nL > WHT:
            mem = 1                                 # 가운데는 흰색, 오른쪽 센서 쪽에 라인 → 라인은 오른쪽
        elif nF > WHT and p_nF <= WHT and nL > WHT and nR > WHT and d - side_d > CROSS_MM:
            if d - c_dark_d <= CROSS_MM:
                mem = 1                             # 가운데가 라인을 가로질러 흰색으로 → 라인은 오른쪽
            else:
                mem = -1                            # 가운데가 가장자리에서 흰색으로 벗어남(오른쪽으로 흘러감) → 라인은 왼쪽
        if nF <= EDGE:
            edge_d = d
        p_nF = nF

        # ---- 오른쪽 표시: 오른쪽 센서만 검정 (가운데는 가장자리, 왼쪽은 흰색) — 15~45mm = 갈림·합류 표시, ZONE_MM 넘게 = 속도 제한 ---- #
        if nR < BLK and nF > BLK and nL > WHT:
            if zd < 0:
                zd = d
            elif d - zd >= ZONE_MM:
                zone = True
        else:
            if zd >= 0 and MARK_MIN <= d - zd <= MARK_SPLIT:
                mark_d = d                          # 다음 갈림·합류는 오른쪽 (가장자리 따라가기가 저절로 오른쪽으로 감)
            zd = -1.0

        # ---- 조향 ---- #
        st = 0                                      # 블랙박스 상태 비트
        wl = WHT - FOUND_MARGIN if lost_d >= 0 else WHT
        if nL < BLK and nF < BLK and nR < BLK and d - mark_d > MARK_KEEP:
            steer = 0                               # 교차로: 곧게
            lost_d = -1.0
            st = 1 | 64
        elif nF <= wl or nL <= wl or nR <= wl:
            kp = KP_SIDE
            if nF > WHT and nL <= WHT:
                e = -50 - (100 - nL) // 2           # 라인이 왼쪽 센서 쪽 → 세게 왼쪽 (−50 ~ −100)
            elif nF > WHT and nR <= WHT:
                e = 50 + (100 - nR) // 2            # 가운데가 흰색인데 오른쪽 센서가 봄 → 라인이 오른쪽으로 넘어감
            else:
                e = EDGE - nF                       # 가운데를 가장자리에: 검정 쪽이면 오른쪽(+), 흰색 쪽이면 왼쪽(−)
                if nF < BLK:
                    e += int(DARK_K * (d - dark0))  # 라인 안에 오래 있으면 점점 세게
                kp = KP
            if lost_d >= 0:                         # 다시 찾음: 미분이 튀지 않게
                for i in range(D_N):
                    e_hist[i] = e
                lost_d = -1.0
                if shown != 1:
                    ev3.light.on(Color.GREEN)
                    shown = 1
            old = e_hist[e_i]
            e_hist[e_i] = e
            e_i = e_i + 1 if e_i + 1 < D_N else 0
            g = (KG * yr) // 1000                   # 회전 감쇠 (왼쪽으로 돌고 있으면 + = 오른쪽)
            if g > G_CLAMP:
                g = G_CLAMP
            elif g < -G_CLAMP:
                g = -G_CLAMP
            dd = int(KD * (e - old))
            if dd > D_MAX:
                dd = D_MAX
            elif dd < -D_MAX:
                dd = -D_MAX
            steer = int(kp * e) + dd + g
            if steer > DEAD_RAMP:                   # 스키드 문턱 보정
                steer += ST_DEAD
            elif steer < -DEAD_RAMP:
                steer -= ST_DEAD
            else:
                steer = steer * (DEAD_RAMP + ST_DEAD) // DEAD_RAMP
            h_avg += (_YA[1] - _YA[0] - h_avg) // 24    # 라인을 따라가는 동안의 평균 방향
            st = 1
        else:
            # 모두 흰색: 놓침
            if lost_d < 0:
                lost_d = d
                past = False
                if d - side_d <= GAP_SIDE_MM:
                    lmode = 2                       # 옆 센서가 방금 꺾인 선을 봄 → 코너
                    if mem != ep_mem or d - ep_d > CORNER_REF_MM:
                        ep_d = d                    # 새 코너: 지금 방향(코너 앞 라인 방향)에서 회전을 잼
                        ep_mem = mem
                        h_ref = _YA[1] - _YA[0]
                        h_line = h_ref - mem * CORNER_TURN * 1000 // YAW_K   # 코너를 다 돈 뒤의 라인 방향 (좌 +)
                        past = True
                elif yema < GAP_YAW * 16 and (d - edge_d <= GAP_FAST_MM or d - gap_d <= GAP_RUN_MM):
                    lmode = 1                       # 곧게 잘 가다 갑자기 흰색 → 선이 끊김: 직전 평균 방향 그대로
                    gap_d = d
                    h_hold = h_line if d - ep_d < POST_CORNER_MM else h_avg
                else:
                    lmode = 0                       # 천천히 흘러 나감 → 기억 쪽으로 돌아옴
            if lmode == 2 and past and d - lost_d < CORNER_PAST:
                steer = 0                           # 코너: 바퀴축이 코너에 가까워질 때까지 곧게
                st = 4 | 128
            elif lmode == 2:
                a = (_YA[1] - _YA[0] - h_ref) * YAW_K // 1000     # 코너 앞 방향에서 돈 각도(좌 +)
                if a * mem <= -CORNER_DEG:
                    lost_d = d                      # 다 돌았는데 못 찾음 → 코너 뒤 끊긴 선: 코너를 다 돈 방향으로 곧게
                    lmode = 1
                    gap_d = d
                    h_hold = h_line
                    steer = 0
                else:
                    steer = mem * ST_BANK
                st = 4 | 8
            elif lmode == 1 and d - lost_d < GAP_MM:
                hd = (_YA[1] - _YA[0] - h_hold) * YAW_K // 1000   # 끊기기 전 방향에서 돈 각도(좌 +)
                steer = int(GAP_HK * hd)            # 그만큼 반대로 → 지난 방향 그대로 곧게
                if steer > 40:
                    steer = 40
                elif steer < -40:
                    steer = -40
                st = 4 | 128
            elif lmode == 0 and d - lost_d < DRIFT_MM:
                steer = DRIFT_ST + int(DRIFT_K * (d - lost_d))
                if steer > ST_BANK:
                    steer = ST_BANK
                steer *= mem
                st = 4
            else:
                steer = mem * ST_BANK
                st = 4 | 8
                if shown != 2:
                    ev3.light.on(Color.YELLOW)
                    shown = 2
        if mem > 0:
            st |= 16 | 32

        delta = steer - prev_steer                  # 한 번에 너무 크게 바뀌지 않게
        if delta > MAX_STEER_DELTA:
            steer = prev_steer + MAX_STEER_DELTA
        elif delta < -MAX_STEER_DELTA:
            steer = prev_steer - MAX_STEER_DELTA
        prev_steer = steer
        power = POWER
        if zone and power > ZONE_POWER:
            power = ZONE_POWER                      # 속도 제한 구역 (본 기록은 구역 앞에서 끝남)

        if now - t_log >= LOG_MS:                   # 블랙박스 기록 [좌·우·가운데 원값, 조향+128, 파워, 상태, 회전/8+128, 간격]
            gap = now - t_log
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
            LOG[j + 5] = st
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
                    lost_d = -1.0
                    t_step = t_us = sw.time()
                    continue
        steering_dc(steer, power)


# =============================== 메인 =============================== #
def line_trace(VALUE, YAW_ENC_K, POWER, KP, KG, ST_BANK, AUTO_STOP, BB_PRINT):
    # 주행 → 멈추면(정지 버튼·AUTO_STOP·오류) 모터 세우고 블랙박스 출력
    global YAW_K
    YAW_K = YAW_ENC_K
    wait(200)                   # 켜진 직후 센서 값이 자리 잡을 때까지
    print("회전 속도 = 모터 엔코더 (자이로 없음)")
    t_run = StopWatch()
    err = False
    try:
        run(VALUE, POWER, KP, KG, ST_BANK, AUTO_STOP)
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
            print("BB,%d,%d,8,%s,new,edge" % (LOG_MS, m, ",".join(str(x >> RUN_VAL[1]) for x in (RUN_VAL[0] or VALUE))))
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
#  POWER        속도 (0~100)
#  KP           가장자리 따라가기 세기: 가운데 센서가 회색(EDGE)에서 벗어난 만큼 조향. 좌우로 출렁이면 ↓, 곡선에서 밀려나면 ↑
#  KG           회전 감쇠: 돌고 있는 반대쪽으로 조금 조향 (출렁이면 ↑, 코너에서 덜 돌면 ↓)
#  ST_BANK      코너·놓침에서 제자리 회전 세기 (100 = 안쪽 바퀴 거꾸로)
#  AUTO_STOP    연습 = True (라인을 오래 잃으면 스스로 멈춤) / 대회 = False
#  BB_PRINT     멈출 때 블랙박스(마지막 2초) 출력. False면 멈추자마자 바로 끝남
#  (가장자리·놓침·코너의 자세한 값은 위 고급 설정의 EDGE ~ MARK_KEEP)
line_trace(VALUE=[31, 4, 44, 6, 30, 4], YAW_ENC_K=220, POWER=45, KP=0.822, KG=82, ST_BANK=80, AUTO_STOP=True, BB_PRINT=True)
