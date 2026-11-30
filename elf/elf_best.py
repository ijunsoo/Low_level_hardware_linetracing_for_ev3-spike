from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Color
from pybricks.tools import wait, StopWatch
try:
    from umath import sin, cos, atan2, sqrt
except ImportError:
    from math import sin, cos, atan2, sqrt
try:
    from pybricks.iodevices import LUMPDevice   # 센서 모드를 직접 골라 읽음 (빨간 불 반사광)
except ImportError:
    LUMPDevice = None

# =============================================================
#  Robotex Line Following Enhanced — EV3 · 오른쪽 가장자리 따라가기 (2026-10-31) · Pybricks v4
#  elf_best (2026-11-01) = 덜덜 떨던 조향을 고친 판 — 맨 아래 한 줄은 그대로 실행
#   · 왜: 실기 블랙박스에서 라인을 따라가는 동안 조향이 1초에 20~40번 ±30씩 좌우로 뒤집힘. 가운데 센서는 흰·검 차이가
#     23칸뿐(흰 30 · 검 7)이라 1칸(가장자리에서 약 0.5mm) 흔들림이 미분(4루프 ≈ 6ms)과 스키드 문턱 보정(ST_DEAD)을 거쳐
#     ±30 조향이 됨 — 시뮬에서도 같은 떨림(1초 38번)
#   · 고침: 조향에 쓰는 가운데 값을 약 10ms 평균으로 거름(NF_A) + 미분을 12루프(약 19ms)로 길게 (KD는 같은 시간에 같은 세기)
#     → 시뮬 떨림 1초 38 → 5.5번, 루프당 조향 변화 17 → 3.6. 구간 통과(4구간 × 미끄러짐 있음·없음 × 11월드)는 59/88 그대로
#   · 블랙박스: STAT 줄 끝에 멈춘 자리까지 간 거리(mm), 장애물을 피했으면 AV 줄 (단계마다 바퀴축 위치)
#  elf_best (2026-10-31 밤) = elf_merge3 + 장애물 피하기 새로 씀 — 맨 아래 한 줄은 그대로 실행
#   · 라인 따라가기·코너·끊긴 선·표시는 elf_merge3 그대로 (실기에서 가장 멀리 간 elf_merge 계열 중 시뮬에서 흔들림이
#     가장 적으면서 진행이 같은 판: 바퀴 미끄러짐을 넣은 시뮬 13월드에서 진행 5.0m · 흔들림 26°/m, elf_merge는 49°/m)
#   · 장애물 피하기 (예전 avoid는 다른 로봇용 바퀴 각도라 이 로봇에서는 제자리에서 약 140° 돌아 엉뚱한 데로 감):
#     ① 초음파 26cm 안에 3번 보이면 천천히(AV_APPROACH) 라인을 따라 11cm까지 다가가며 라인 가장자리 점을 5mm마다 기록
#     ② 멈춰서 그 점들에 맞춘 직선 = 라인 방향 (코너 바로 뒤라 점이 모자라면 코너 앞 직선 방향 + 몸이 돈 각도를 90° 단위로)
#     ③ 왼쪽으로 75° 나가 바퀴축을 28.5cm 옆으로 → 장애물 반대쪽으로 5° 기울여 장애물 뒤끝(앞면 + 15cm 가정) + 14cm까지
#     ④ 라인 쪽으로 90° 돌아 센서가 라인을 보면 바퀴축을 라인에 올림 → 제자리에서 돌다 가운데 센서가 오른쪽 가장자리에 오면
#        따라가기로. 위치는 엔코더로 회전 중·멈추며 미끄러진 거리까지 계속 더함
#     왜 (장애물을 넣은 시뮬에서 찾음): 코너 직후 장애물을 보는데 약 15cm 평균 방향은 그때 최대 70° 틀림 / 회전 직전 관성으로
#     간 약 5cm씩을 안 세어 10cm 늦게 돌아옴 / 센서를 라인 위에 둔 채 몸을 펴면 라인을 따라 38cm를 가서 뒤 코너를 넘김 /
#     라인 위에서 돌 때 몸 뒤 모서리가 바퀴축 117mm 뒤까지 휘둘러짐
#   · 규정(Robotex 2026 LFE, 08.02.2026판): 장애물 최대 25×15×10cm, 닿아도 됨, 지나서 30cm 안에 다시 라인 위,
#     장애물 뒤 라인은 20cm 이상 곧음, 라인 양옆 25cm는 비어 있음
#   · 시뮬(실기 크기 로봇, 무작위 26월드 = 회전 비율 ±7%·구동 지연·스키드 문턱·센서 모양, 절반은 몸체 미끄러짐):
#     연습장 아래 직선에 10×25cm 상자 — 장애물까지 온 19번 충돌 0, 18번 장애물 뒤 25cm 넘게 감, 라인 방향 오차 ±7° 안.
#     15cm 깊이 상자는 7/19 충돌 (회전 비율이 틀린 월드에서 돌아오는 자리가 ±5cm 틀림), 25cm를 라인 따라 길게 놓으면
#     거의 충돌 (AV_DEPTH 가정 밖). 장애물이 없으면 elf_merge3와 결과가 똑같음 (웹 기본 월드 47.7초 완주)
#     한 바퀴 전체는 라인 따라가기가 막음: 장애물 없는 판도 무작위 월드 26개 중 1개만 완주 (반원·가는 선·T자 표시·교차로)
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
GAP_MM = 158            # 끊긴 선: 이 거리(mm)까지 곧게 (규정: 끊김 ≤ 10cm)
EDGE = 67               # 가장자리 따라가기: 가운데 센서를 이 회색(정규화 %)에 둠 (얇은 선은 가장 진해도 50% 정도라 50보다 높게)
BLK = 28                # 이보다 어두우면 검정 (정규화 %)
WHT = 77                # 이보다 밝으면 흰색
KP_SIDE = 0.353           # 가운데가 흰색이고 옆 센서가 라인을 볼 때(많이 벗어남)의 게인 — 맨 아래 KP는 가운데가 가장자리 근처일 때
KD = 0.71                 # 오차 변화(D_N 루프 사이)에 곱하는 값 — 좌우로 출렁이면 ↑, 덜덜 떨면 ↓
                          #  (2026-11-01: 4루프 2.129 → 12루프 0.71, 같은 시간에 같은 세기)
NF_A = 0.15             # 가운데 센서 거르기: 루프마다 새 값 쪽으로 이만큼만 따라감 (약 10ms 평균). 가운데 센서는 흰·검 차이가
                        #  23칸뿐이라 1칸(약 0.5mm) 흔들림에도 조향이 ±30씩 뒤집혀 덜덜 떨었음 (실기 블랙박스 1초에 20~40번,
                        #  시뮬도 같음 → 걸러서 시뮬 38번 → 5.5번, 구간 통과는 그대로). 1.0 = 거르지 않음 (예전 판)
D_N = 12                # 미분: 이만큼 전 루프와 비교 (실기 루프 약 1.6ms → 약 19ms)
D_MAX = 25              # 미분이 조향에 더할 수 있는 최대 크기 (가장자리 ↔ 옆 센서 구간이 바뀔 때 오차가 튀어서 −109 같은 큰 조향이 나오던 것 막음)
ST_DEAD = 16            # 스키드 문턱 보정: 라인을 볼 때 조향에 보탬 (실기 문턱 좌우 파워 차 약 25) — 덜덜 떨면 ↓
DEAD_RAMP = 8           #  조향이 이만큼보다 작으면 보정도 그 비율만큼만
GAP_FAST_MM = 10        # 가운데가 가장자리에서 흰색이 되기까지 이 거리(mm)보다 짧고 …
GAP_YAW = 40            #  … 그때 로봇이 거의 안 돌고 있었으면(최근 회전 속도 평균 °/s 이하) 끊긴 선 → 곧게.
                        #  흔들리다 놓친 것(실기: 가장자리 회색 꼬리)은 회전 속도가 커서 곧게 가지 않고 라인 쪽으로 돌아옴
POST_CORNER_MM = 490    # 코너 뒤 이 거리(mm) 안의 끊긴 선은 '코너 앞 방향 ± CORNER_TURN°'로 곧게 (코너 직후엔 몸이 덜 돌아 있어서
CORNER_TURN = 90        #  지금 방향이나 평균 방향은 틀림 — 연습장의 오른쪽 아래 '코너→짧은 선→끊김', 왼쪽 점선 구간)
GAP_HK = 1.0            # 끊긴 선을 곧게 갈 때: 직전 평균 방향에서 1° 틀어질 때마다 이만큼 반대로 조향 (점선 사이를 똑바로)
GAP_RUN_MM = 160        # 끊긴 선을 지난 뒤 이 거리(mm) 안에 또 놓치면 그것도 끊긴 선 (점선 구간)
GAP_KICK = 2            # 끊긴 선으로 곧게 가기 전에 기억 쪽(보통 왼쪽)으로 이만큼 살짝 꺾음 (0 = 끔, 얇은 선 시험 중) …
GAP_KICK_MM = 12        #  … 이 거리(mm) 동안 — 굵은 선 끝에 얇은 선(5mm)이 왼쪽으로 붙은 곳에서 얇은 선을 찾게
DRIFT_ST = 38           # 가장자리에서 천천히 흘러 나가 놓쳤을 때 기억 쪽으로 이만큼 조향하고 …
DRIFT_K = 1.431           #  … 1mm 갈 때마다 이만큼 더 세게 (갑자기 세게 꺾으면 반대로 넘어가 출렁임) …
DRIFT_MM = 126           #  … 이 거리(mm)까지. 그래도 못 찾으면 제자리 회전
DARK_K = 0.0            # 가운데가 검정(라인 안)에 머문 1mm마다 오차를 이만큼 더 (오래 안쪽이면 점점 세게 오른쪽)
CORNER_PAST = 44       # 코너(옆 센서가 꺾인 선을 본 뒤 놓침): 이 거리(mm)만큼 곧게 더 가서 바퀴축을 코너 가까이 둔 뒤 제자리 회전
CORNER_DEG = 75         #  제자리 회전은 코너 앞 방향에서 이 각도(°, 엔코더)까지 — 그래도 못 찾으면 곧게(끊긴 선) 갔다가 다시 회전
CORNER_REF_MM = 0     #  같은 쪽 코너로 이 거리(mm) 안에 또 놓치면(코너 뒤 짧은 선 → 끊김) 같은 코너로 보고 처음 방향에서 잼
FOUND_MARGIN = 19       # 놓친 뒤에는 WHT보다 이만큼 더 진해야 '다시 찾음' (흰 바닥 떨림으로 놓침 상태가 풀리지 않게)
CROSS_MM = 39           # 가운데가 검정을 본 뒤 이 거리(mm) 안에 흰색이 되면 라인을 가로질러 나간 것 → 라인은 오른쪽
MARK_KEEP = 300         # 오른쪽 표시(15×30mm)를 본 뒤 이 거리(mm) 동안: 교차로 규칙(모두 검정 → 곧게)을 끄고 왼쪽 갈래는 무시 → 합류·갈림에서 오른쪽
GAP_SIDE_MM = 39        # 놓치기 전 이 거리(mm) 안에 옆 센서가 꺾인 선을 봤으면 코너 → CORNER_PAST 뒤 제자리 회전
MARK_MIN = 15           # 표시: 오른쪽 센서에만 검정이 이 길이(mm) 이상 …
MARK_SPLIT = 45         #  … 이하 = 갈림길·합류 표시(15×30mm) → MARK_KEEP 동안 오른쪽 길
ZONE_MM = 40            # 오른쪽 센서가 이 길이(mm) 넘게 검정 = 속도 제한 표시(15×60mm, 갈림길 표시는 30mm)
ZONE_POWER = 45         # 속도 제한 구역 파워 (0.5 m/s ≈ 66 → 여유 두고 45 ≈ 0.32 m/s)
US_MS = 25              # 초음파는 이 간격(ms)마다만 읽음
US_MM = 260             # 이보다 가까우면 장애물 → 천천히 라인을 따라 다가감
AV_NEAR = 110           # 초음파가 이보다 가까워지면 멈추고 비켜 감 (앞면이 바퀴축 앞 약 28cm: 제자리에서 돌 때 앞 모서리가
                        #  닿는 20.5cm + 여유). 처음 본 26cm에서 바로 돌면 코너 직후라 라인 방향을 아직 모름
AV_APPROACH = 30        # 그동안 파워 (천천히 → 라인 가장자리를 고르게 따라가 방향을 정확히 잼)
PT_MM = 5               # 라인 가장자리 점을 이 거리(mm)마다 기록 → 장애물 앞에서 이 점들에 맞춘 직선 = 라인 방향
FIT_RMS = 3.0           #  점들이 그 직선에서 평균 이만큼(mm) 넘게 벗어나면 굽은 곳이 섞인 것 → 더 짧게 다시
US_FWD = 170            # 초음파 센서가 바퀴축 앞에 있는 거리 (mm, 사진: 앞 끝 약 175mm)
MARK_YAW = 50           # 갈림길 표시도 최근 회전 속도가 이 °/s보다 작을 때만 읽음
US_YAW = 60             # 최근 회전 속도가 이 °/s보다 작을 때(거의 곧게)만 장애물을 봄
US_AFTER = 400          # 장애물을 비켜 간 뒤 이 거리(mm)는 다시 안 봄
SENSOR_FWD = 155.0      # 컬러센서 줄이 회전 중심(바퀴축) 앞에 있는 거리 (mm, 실기 스캔: 세 센서가 라인을 지난 방향 차 8.9° → 155)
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


# ---- 장애물 피하기 (2026-10-31 새로 씀): 엔코더로 방향·거리를 재며 옆으로 비켜 지나가 라인으로 돌아옴 ---- #
#  규정(Robotex 2026 LFE): 장애물은 최대 25×15×10cm, 닿아도 됨, 지나서 30cm 안에 다시 라인 위, 장애물 뒤 라인은 20cm 이상 곧음
#  (예전 avoid는 다른 로봇용 바퀴 각도라 이 로봇에서는 약 140° 돌아 버림 — 시뮬로 확인)
#  ① 비켜 나감: AV_SIDE 쪽으로 AV_ANG° 제자리 회전 → 바퀴축이 라인에서 AV_OUT mm 옆에 올 때까지 곧게
#  ② 나란히: 라인 방향으로 돌아 장애물 뒤끝(앞면 + AV_DEPTH)을 AV_CLEAR 지날 때까지 곧게
#  ③ 돌아옴: 라인 쪽으로 90° 돌아 센서가 검정을 볼 때까지 곧게 → 바퀴축이 라인 위에 올 때까지 더 감
#  ④ 폄: 제자리에서 라인 방향으로 돌다 가운데 센서가 라인 오른쪽 가장자리에 오면 멈춤 → 라인 따라가기에 넘김
#     (센서가 라인에 닿은 자리에서 센서를 라인 위에 둔 채 몸을 펴면, 센서가 바퀴축 앞 155mm 팔 끝이라 펴는 동안 라인을
#      따라 약 38cm를 가서 장애물 뒤 짧은 곧은 선을 넘김. 바퀴축을 라인에 올리고 돌면 15cm 앞에서 바로 라인 위 — 시뮬)
#  위치는 바퀴 엔코더로 계속 더함 (회전 중·멈추며 미끄러져 간 거리도). 곧게 가다 멈출 때는 끝 AV_RAMP mm에서 천천히
AV_SIDE = 1             # 비켜 갈 쪽 (1 = 왼쪽, −1 = 오른쪽)
AV_ANG = 75             # 나갈 때 라인과 이루는 각도 (°) — 가팔라야 다시 라인 방향으로 돌 때 앞 모서리가 장애물 모서리에서 멂
                        #  (60°면 회전이 덜 된 월드에서 그 회전 중에 닿았음 — 시뮬)
AV_OUT = 285            # 바퀴축을 라인에서 이만큼(mm) 옆으로 (장애물 반폭 최대 125 + 로봇 반폭 106 + 방향 오차 2°로 55cm 갈 때 20 + 여유)
AV_DEPTH = 150          # 장애물 길이(라인 방향, mm) — 잴 수 없음. 규정 최대 25×15cm를 라인을 가로질러 놓았다고 봄(15cm).
                        #  길쭉하게 라인을 따라 놓는 대회라면 250으로
AV_CLEAR = 140          # 장애물 뒤끝을 바퀴축이 이만큼 지나서 돌아옴: 라인 위에서 라인 방향으로 돌 때 몸 뒤 모서리가 바퀴축
                        #  117mm 뒤까지 휘둘러짐 + 여유 (회전이 몇 % 덜·더 되는 월드에서 이 위치가 ±4cm 틀림 — 시뮬)
AV_TILT = 5             # 나란히 갈 때 장애물 반대쪽으로 이만큼(°) 기울임 — 라인 방향을 몇 도 틀리게 알아도 장애물 쪽으로 붙지 않게
AV_POWER = 55           # 피하는 동안 곧게 갈 때 파워
AV_SLOW = 15            # 멈추기 직전 파워
AV_RAMP = 120           # 멈출 자리 이만큼(mm) 앞부터 AV_POWER → AV_SLOW로 줄임 (관성으로 덜 미끄러짐: 모터가 약 0.1초 늦게
                        #  따라오므로 60mm면 약 30mm 더 미끄러져 바퀴축이 라인을 지나쳤음 — 시뮬)
AV_TURN_P = 38          # 제자리 회전 파워 (느릴수록 덜 미끄러져 방향이 정확)
AV_HK = 0.6             # 곧게 갈 때 방향 어긋남(우 − 좌 모터 각도 1도)마다 파워 차
AV_POS = [0.0, 0.0]     # 피하는 동안 바퀴축 위치 (라인 좌표 mm: 라인 방향 x, 왼쪽 y — 장애물을 본 자리 = x 0)
AV_ODO = [0, 0, 0.0]    # [마지막 (좌 + 우) 모터 각도, 라인 방향 h0, (우 − 좌) 모터 각도 1 → 몸 rad]
AVL = []                # 피하기 기록 — 멈춘 뒤 블랙박스 다음 'AV' 줄로 출력 (실기에서 어디가 틀렸는지 보려고). 장애물마다:
AV_LBL = ("시각ms", "주행mm", "초음파mm", "맞춤", "몸°", "축y", "나감x", "y", "나란x", "y", "라인x", "y", "끝x", "y", "끝°",
          "찾음", "걸린ms")   # 맞춤 = 라인 방향을 맞춘 직선의 벗어남 mm×10 (−1 = 15cm 평균 방향, −2 = 코너 앞 직선 + 90°)
                            #  x·y = 단계마다 바퀴축 위치 (라인 좌표 mm, 장애물을 본 자리 x 0, 왼쪽 +), 끝° = 마지막 방향 − 라인 방향


def av_odo():
    # 바퀴축 위치를 라인 좌표로 더함 — 회전 중·멈추며 미끄러져 간 거리도 셈 (전에는 곧게 갈 때만 세어, 회전 직전
    # 관성으로 간 약 5cm씩을 놓쳐 장애물 뒤 라인에 약 10cm 늦게 돌아왔음 — 시뮬 확인). 지금 (우 − 좌) 모터 각도를 돌려줌
    aL = encL.angle()
    aR = encR.angle()
    sa = aL + aR
    ds = (sa - AV_ODO[0]) * MM_PER_DEG / 2
    AV_ODO[0] = sa
    ps = ((aR - aL) - AV_ODO[1]) * AV_ODO[2]
    AV_POS[0] += ds * cos(ps)
    AV_POS[1] += ds * sin(ps)
    return aR - aL


def av_turn(h_tgt, stop=None):
    # 제자리 회전: (우 − 좌) 모터 각도가 h_tgt가 될 때까지 (+ = 왼쪽). stop(남은 각도)이 참이면 거기서 멈춤
    t = StopWatch()
    while t.time() < 2500:
        e = h_tgt - av_odo()
        if -3 <= e <= 3 or (stop is not None and stop(e)):
            break
        p = AV_TURN_P if e > 0 else -AV_TURN_P
        if -60 < e < 60:
            p = p * 2 // 3                      # 목표 가까이에서 천천히 (지나치지 않게)
        for m in LM:
            m.dc(-p)
        for m in RM:
            m.dc(p)
    for m in LM + RM:
        m.brake()
    wait(80)                                    # 몸이 다 멈출 때까지
    return av_odo()


def av_go(h_tgt, rem, look=None):
    # h_tgt 방향을 지키며 앞으로, 남은 거리 rem(x, y)(mm)가 0이 될 때까지 (끝 AV_RAMP mm에서 천천히, 멈춤).
    # look이면 센서 하나라도 검정(정규화 50 밑)을 보는 순간 True (멈추지 않음). 1.2m 넘게 가면 그만
    s0 = AV_ODO[0]
    while (AV_ODO[0] - s0) * MM_PER_DEG < 2400:
        h = av_odo()
        left = rem(AV_POS[0], AV_POS[1])
        if left <= 0:
            break
        p = AV_POWER if left >= AV_RAMP else AV_SLOW + (AV_POWER - AV_SLOW) * left / AV_RAMP
        st = (h_tgt - h) * AV_HK
        st = -30 if st < -30 else (30 if st > 30 else st)
        for m in LM:
            m.dc(p - st)
        for m in RM:
            m.dc(p + st)
        if look is not None:
            l, r, f = look()
            if l < 50 or r < 50 or f < 50:
                return True
    for m in LM + RM:
        m.brake()
    return False


def avoid(look, dus, h0, y0):
    # dus = 초음파가 본 장애물 앞면까지 거리(mm), h0 = 라인 방향 ((우 − 좌) 모터 각도: 기록한 가장자리 점에 맞춘 직선),
    # y0 = 바퀴축이 라인 중심에서 왼쪽으로 떨어진 거리(mm, 모르면 None → 센서가 라인 위라고 봄)
    k = 1000 / YAW_K                            # 몸 1° = (우 − 좌) 모터 각도
    aL = encL.angle()
    aR = encR.angle()
    AV_ODO[0] = aL + aR
    AV_ODO[1] = h0
    AV_ODO[2] = YAW_K * 3.1416 / 180000         # (우 − 좌) 모터 각도 1 → 몸 rad
    th0 = ((aR - aL) - h0) * AV_ODO[2]          # 지금 몸이 라인과 이루는 각 (좌 +)
    AV_POS[0] = 0.0
    AV_POS[1] = -SENSOR_FWD * sin(th0) if y0 is None else y0
    rec = AVL[-1] if AVL else []                # 기록 (AV_LBL 순서)
    rec += [int(th0 * 57.3), int(AV_POS[1])]
    t_av = StopWatch()
    face = (US_FWD + dus) * cos(th0)            # 장애물 앞면까지 라인 방향 거리 (바퀴축에서)
    back = face + AV_DEPTH + AV_CLEAR           # 바퀴축이 여기를 지나면 돌아옴
    s = AV_SIDE
    sa = sin(AV_ANG * 3.1416 / 180)
    ha = h0 + int(s * AV_ANG * k)
    hb = h0 - int(s * 90 * k)
    av_turn(ha)
    av_go(ha, lambda x, y: (AV_OUT - s * y) / sa)
    rec += [int(AV_POS[0]), int(AV_POS[1])]
    hp = h0 + int(s * AV_TILT * k)
    av_turn(hp)
    av_go(hp, lambda x, y: back - x)
    rec += [int(AV_POS[0]), int(AV_POS[1])]
    av_turn(hb)
    # 돌아오다 센서가 라인(가까운 가장자리)을 봄 → 센서 앞 거리만큼 더 가서 바퀴축을 라인 가까운 쪽 반에 둠
    # (50mm 넘게 지나도 못 보면 그만). 조금 덜 가야 돌 때 센서가 오른쪽 가장자리를 꼭 지나감
    if not av_go(hb, lambda x, y: s * y + 50, look):
        print("장애물 뒤 라인을 못 찾음")
        rec += [int(AV_POS[0]), int(AV_POS[1]), 0, 0, 0, 0, t_av.time()]
        return
    rec += [int(AV_POS[0]), int(AV_POS[1])]
    y1 = s * AV_POS[1] - SENSOR_FWD
    av_go(hb, lambda x, y: s * y - y1)
    # 라인 방향으로 제자리 회전: 45° 안으로 들어온 뒤 가운데 센서가 라인 가장자리를 보면 멈춤
    h = av_turn(h0, lambda e: -45 * k < e < 45 * k and look()[2] < 60)
    rec += [int(AV_POS[0]), int(AV_POS[1]), int((h - h0) * YAW_K / 1000), 1, t_av.time()]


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
DBG = None              # 시뮬 진단용 (실기에서는 None)
PT_N = 64               # 라인 가장자리 점 기록 칸 (5mm마다 → 약 32cm)
PT = [(0.0, 0.0, -1e9, 0.0)] * PT_N     # [x, y (엔코더로 더한 좌표, mm), 그때 주행 거리, 그때 방향 rad]


def line_dir(d_from, d_to, span, nmin):
    # 주행 거리 d_from~d_to 사이에 기록한 라인 가장자리 점들에 맞춘 직선 → (방향 rad — 그때 달리던 쪽, 점들이 직선에서
    # 벗어난 평균 mm, 평균 x, 평균 y, 마지막 점의 주행 거리). 점이 nmin개 미만이거나 span(mm)도 안 퍼졌으면 None.
    # 몸 방향의 평균과 달리 몸이 좌우로 흔들려도(코너 직후) 가장자리를 따라간 센서 자취는 곧아서 라인 방향이 그대로 나옴
    n = 0
    sx = sy = sh = 0.0
    dl = -1e9
    for p in PT:
        if d_from <= p[2] <= d_to:
            n += 1
            sx += p[0]
            sy += p[1]
            sh += p[3]
            if p[2] > dl:
                dl = p[2]
    if n < nmin:
        return None
    mx = sx / n
    my = sy / n
    sxx = sxy = syy = 0.0
    for p in PT:
        if d_from <= p[2] <= d_to:
            dx = p[0] - mx
            dy = p[1] - my
            sxx += dx * dx
            sxy += dx * dy
            syy += dy * dy
    if sxx + syy < span * span * n / 12:        # 길이 L에 고르게 퍼지면 분산 L²/12
        return None
    h = (sxx - syy) / 2
    lam = (sxx + syy) / 2 - sqrt(h * h + sxy * sxy)     # 직선에 수직인 쪽 퍼짐
    a = 0.5 * atan2(2 * sxy, sxx - syy)
    a += 3.1416 * round((sh / n - a) / 3.1416)          # 직선의 두 방향 중 그때 달리던 쪽
    return a, sqrt((lam if lam > 0 else 0.0) / n), mx, my, dl


def line_ahead(d, ps):
    # 장애물 앞에서 라인 방향(rad)과 가장자리 직선 (평균 x, y) — 모르면 None:
    #  ① 최근 점들이 곧고 마지막 점이 지금 바로 앞(40mm 안)이면 그 직선 (길게 → 굽은 곳이 섞이면 짧게)
    #  ② 코너 바로 뒤라 점이 모자라면: 그 앞 마지막 곧은 구간의 방향 + 그 뒤 몸이 돈 각도를 90° 단위로 (연습장 코너는 직각)
    for w in (300, 200, 130, 80):
        r = line_dir(d - w, d, 40, 8)
        if r is not None and r[1] < FIT_RMS and d - r[4] < 40:
            return r
    e = d - 30
    while e > d - 300:
        r = line_dir(e - 150, e, 60, 5)
        if r is not None and r[1] < FIT_RMS:
            q = 1.5708 * round((ps - r[0]) / 1.5708)
            return r[0] + q, None, 0.0, 0.0
        e -= 30
    return None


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
    aR = encR.angle()
    aL = encL.angle()
    h_avg = aR - aL         # 라인을 따라갈 때의 평균 방향 (우 − 좌 모터 각도)
    h_slow = h_avg          # 더 긴 평균 방향 (라인을 따라 약 15cm) — 장애물을 비켜 갈 때 라인 방향
    d_prev = 0.0
    h_hold = h_avg          # 끊긴 선에서 지킬 방향
    h_line = h_avg          # 마지막 코너를 다 돈 뒤의 라인 방향
    p_nF = 0                # 지난번 가운데 정규화 값 (가장자리에서 흰색으로 벗어나는 순간을 봄)
    nFf = 50.0              # 거른 가운데 정규화 값 (NF_A)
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
    l_seen = r_seen = -10000.0   # 왼쪽·오른쪽 센서가 라인을 마지막으로 본 거리 (라인을 가로지른 방향)
    av_until = -1.0              # 이 거리까지는 장애물을 안 봄
    near = -1.0             # 장애물을 처음 본 거리 (그 뒤 천천히 다가가는 중), 아니면 −1
    n_us = 0                # 초음파가 연달아 장애물을 본 횟수
    kr = YAW_K * 3.1416 / 180000                # (우 − 좌) 모터 각도 1 → 몸 rad
    ox = oy = 0.0           # 바퀴축 위치 (엔코더로 더함, mm) — 라인 가장자리 점 기록용
    od = (aL + aR) * MM_PER_DEG / 2
    pt_i = 0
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

    def nrm3():
        # 장애물 뒤 선 찾기용: 좌·우·가운데 정규화 값 (0 = 검정 ~ 100 = 흰색)
        a, b, c = rd3()
        return ((min(max(a, bL), wL) - bL) * 100 // gL, (min(max(b, bR), wR) - bR) * 100 // gR,
                (min(max(c, bF), wF) - bF) * 100 // gF)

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
        d_prev = d if STAT[0] > 1 else (_YA[0] + _YA[1]) * MM_PER_DEG / 2
        d = (_YA[0] + _YA[1]) * MM_PER_DEG / 2      # 주행 거리(mm)
        nL = (min(max(rL, bL), wL) - bL) * 100 // gL   # 0 = 검정 ~ 100 = 흰색
        nR = (min(max(rR, bR), wR) - bR) * 100 // gR
        nF = (min(max(rF, bF), wF) - bF) * 100 // gF
        nFf += (nF - nFf) * NF_A                    # 조향에만 씀 (놓침·표시 판단은 거르지 않은 nF)
        if d - od >= PT_MM or od - d >= PT_MM:      # 5mm마다 바퀴축 위치를 더하고, 가운데가 가장자리면 그 가장자리 점을 기록
            ps = (_YA[1] - _YA[0]) * kr
            c = cos(ps)
            sn = sin(ps)
            ox += (d - od) * c
            oy += (d - od) * sn
            od = d
            if lost_d < 0 and 8 < nF < 92:
                eo = (nF - 50) * 0.1                # 가운데가 가장자리에서 오른쪽(흰색 쪽)으로 이만큼(mm, 센서 발자국 기울기)
                PT[pt_i] = (ox + SENSOR_FWD * c - eo * sn, oy + SENSOR_FWD * sn + eo * c, d, ps)
                pt_i = pt_i + 1 if pt_i + 1 < PT_N else 0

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
        elif nF > WHT and nL <= WHT and nR > WHT and d - mark_d > MARK_KEEP:
            mem = -1                                # 가운데는 흰색, 왼쪽 센서 쪽에 라인 → 라인은 왼쪽 (반대쪽 규칙과 짝,
                                                    #  오른쪽 표시 뒤에는 왼쪽 갈래라 무시)
        elif nF > WHT and p_nF <= WHT and nL > WHT and nR > WHT and d - side_d > CROSS_MM:
            if d - c_dark_d <= CROSS_MM:
                # 가운데가 라인을 가로질러 흰색으로 → 라인은 마지막으로 라인을 본 옆 센서 쪽 (오른쪽 가장자리에서 왼쪽으로
                # 넘어가면 오른쪽 센서가 나중에 봄 → 오른쪽. 코너를 질러 아래에서 비스듬히 건너오면 왼쪽 센서가 나중에 봄 → 왼쪽)
                mem = -1 if l_seen > r_seen else 1
            else:
                mem = -1                            # 가운데가 가장자리에서 흰색으로 벗어남(오른쪽으로 흘러감) → 라인은 왼쪽
        if nL <= WHT and d - mark_d > MARK_KEEP:
            l_seen = d                              # 옆 센서가 라인(옅은 것도)을 마지막으로 본 거리 (오른쪽 표시 뒤 왼쪽은 무시)
        if nR <= WHT:
            r_seen = d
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
            if zd >= 0 and MARK_MIN <= d - zd <= MARK_SPLIT and yema < MARK_YAW * 16:
                mark_d = d                          # 다음 갈림·합류는 오른쪽 (가장자리 따라가기가 저절로 오른쪽으로 감)
                                                    #  — 거의 곧게 갈 때만 (규정: 표시는 20cm 이상 곧은 선 뒤. 반원에서
                                                    #    오른쪽 센서가 굽은 선을 잠깐 보면 표시로 잘못 읽어 왼쪽 기억을 끄던 것)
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
                e = EDGE - nFf                      # 가운데를 가장자리에: 검정 쪽이면 오른쪽(+), 흰색 쪽이면 왼쪽(−)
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
            f = (d - d_prev) / 150
            h_slow += (_YA[1] - _YA[0] - h_slow) * (f if f < 1 else 1)   # 약 15cm 평균 (장애물 비켜 갈 때 라인 방향)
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
                        h_slow = h_line                 # 새 라인의 평균 방향도 여기서 다시 시작 (옛 라인 방향이 섞이지 않게:
                                                        #  코너 바로 뒤 장애물을 비켜 갈 때 기준이 됨)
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
        if near >= 0 and power > AV_APPROACH:
            power = AV_APPROACH                     # 장애물로 다가가는 중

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
        if now - t_us >= US_MS and d > av_until and (near >= 0 or (lost_d < 0 and yema < US_YAW * 16)):
            # 장애물: 라인을 보며 거의 곧게 갈 때만 봄 (코너에서 돌며 찾는 중에는 이미 지나온 장애물을 다시 볼 수 있음 — 시뮬 확인).
            #  3번 연달아 보면 천천히 라인을 따라 AV_NEAR까지 다가감 → 멈추고 기록한 가장자리 점으로 라인 방향을 맞춘 뒤 비켜 감
            t_us = now
            dus = ul.distance()
            if 30 < dus < US_MM:                    # 0(너무 가까움·오류)과 2550(아무것도 없음)은 무시
                n_us += 1
                if near < 0 and n_us >= 3:
                    near = d
                if near >= 0 and dus < AV_NEAR:
                    for m in LM + RM:
                        m.brake()
                    wait(60)
                    dsum = 0
                    seen = 0
                    for _ in range(3):
                        x = ul.distance()
                        if 30 < x < US_MM:
                            seen += 1
                            dsum += x
                        wait(12)
                    aL = encL.angle()
                    aR = encR.angle()
                    d = (aL + aR) * MM_PER_DEG / 2
                    ps = (aR - aL) * kr
                    ox += (d - od) * cos(ps)
                    oy += (d - od) * sin(ps)
                    od = d
                    h0 = h_slow                     # 라인 방향 (가장자리 점으로 모르면 약 15cm 평균 방향 — 코너 직후엔 틀림)
                    y0 = None
                    r = line_ahead(d, ps)
                    if r is not None:
                        a = r[0]
                        h0 = int(a / kr)
                        if r[1] is not None:        # 바퀴축이 라인 중심에서 왼쪽으로 (중심은 오른쪽 가장자리에서 7.5mm 왼쪽)
                            y0 = -(ox - r[2]) * sin(a) + (oy - r[3]) * cos(a) - 7.5
                    if seen:
                        AVL.append([now, int(d), dsum // seen, -1 if r is None else (-2 if r[1] is None else int(r[1] * 10))])
                        avoid(nrm3, dsum // seen, h0, y0)
                        av_until = (encL.angle() + encR.angle()) * MM_PER_DEG / 2 + US_AFTER   # 같은 장애물을 다시 보지 않게
                        prev_steer = 0
                        lost_d = -1.0
                        mem = -AV_SIDE              # 라인은 비켜 간 반대쪽 → 놓치면 그쪽으로
                        for i in range(PT_N):
                            PT[i] = (0.0, 0.0, -1e9, 0.0)
                    near = -1.0
                    n_us = 0
                    od = (encL.angle() + encR.angle()) * MM_PER_DEG / 2
                    t_step = t_us = sw.time()
                    continue
            else:
                n_us = 0
                if near >= 0 and d - near > 300:
                    near = -1.0                     # 다가가는 중에 사라짐 (잘못 봤음) → 보통 따라가기
        if DBG is not None:
            DBG.append((now, d, nL, nF, nR, steer, mem, lost_d, lmode, mark_d, yema))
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
        try:                    # 멈춘 자리까지 바퀴축이 간 거리 (코스 어디서 멈췄는지 보려고)
            mm = int((encL.angle() + encR.angle()) * MM_PER_DEG / 2)
        except OSError:
            mm = -1
        print("STAT,rule,steps,%d,ms,%d,mm,%d" % (STAT[0], t_run.time(), mm))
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
            for i in range(len(AVL)):               # 장애물 피하기 기록 (AV_LBL)
                print("AV%d" % (i + 1), " ".join(AV_LBL[j] + "=" + str(AVL[i][j]) for j in range(min(len(AVL[i]), len(AV_LBL)))))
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
line_trace(VALUE=[31, 4, 44, 6, 30, 4], YAW_ENC_K=220, POWER=45, KP=0.822, KG=82, ST_BANK=91, AUTO_STOP=True, BB_PRINT=True)
