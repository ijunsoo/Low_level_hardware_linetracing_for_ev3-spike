from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.iodevices import AnalogSensor
from pybricks.parameters import Port, Direction, Color, Button
from pybricks.tools import wait, StopWatch
try:
    from umath import sin, cos, atan2, sqrt
except ImportError:
    from math import sin, cos, atan2, sqrt

# =============================================================
#  Robotex Line Following Enhanced — EV3 · Maker Line 판 (2026-11-07) · Pybricks
#  elf_best_ml = elf_best(장치 연결·출발 보정·산·장애물 피하기·블랙박스)의 센서를 elf_ml_ref처럼 바꾼 판 — 맨 아래 한 줄만 고치면 됨
#  배선: S1 왼쪽 컬러(선 가운데에서 왼쪽 30mm) · S2 Maker Line AN · S3 오른쪽 컬러(오른쪽 30mm) · S4 초음파 / 모터 A·B 좌 · C·D 우
#  달라진 것
#   · 따라가기: 가운데 컬러 센서로 선 가장자리를 타던 것(값 1칸에 조향이 뒤집힘, 어느 쪽인지 모름) → Maker Line이 재는 선 위치(mm)로 선 가운데.
#     미분은 약 20ms 간격(AN이 200Hz로 바뀌어서 한 루프 차이는 튀기만 함), 엔코더 회전 감쇠, 바닥 끌림 문턱 보정
#   · 표시: 바깥 센서가 표시 한가운데(선 중심 30mm)를 지나므로 왼쪽·오른쪽 다 읽음 → 표시 쪽 갈림길(지름길)로
#     읽으면 그대로 따라가다(선을 놓쳐도 곧게), 그쪽 바깥 센서가 갈래를 보면 그쪽으로 돈다 (반대쪽 센서는 무시)
#   · 선을 놓침: 전압으로 나뉨 — 교차(모두 검정) · 왼쪽/오른쪽 끝 너머(보드에 따라) · 선 없음
#       바깥 센서가 방금 꺾인 선을 봄 → 코너 / 선이 끝 쪽으로 빠져나감 → 그쪽으로 돌아옴 / 가운데에서 갑자기 없어짐 → 끊긴 선
#   · 코너·끊긴 선: 엔코더로 잰 '있어야 할 선'을 센서 줄이 따라감 (앞서 간 점 제어). 센서 줄이 바퀴축 앞 187.6mm라 제자리 회전만 하면 줄이 선 밖으로 나감
#   · 장애물: 돌아올 때 센서 줄이 라인에 닿으면 그 자리에서 줄을 라인 위에 둔 채 몸을 폄 → 약 190mm 일찍 라인에 올라옴 (뒤에 곧 코너가 있어도 알아봄)
#   · 출발 스윕에서 실제 회전 비율(turn_k)도 재서 YAW_K에 씀 → 장애물 피할 때 회전이 더 정확
#   · 기록: 블랙박스(마지막 5초) + 판단이 바뀐 순간들(한 바퀴 전체, elf_ml_ref에서 가져옴) + 장애물 AV 줄
#  쓰는 법: 출발선 뒤 선 위에 놓고 실행 → 가운데 버튼을 눌렀다 떼면 좌우로 훑어 보정하고 출발 / 멈출 때 기록 출력 (python3 sim/bb_parse.py 로그.txt)
#  시뮬(ev3_elf_ml)은 2026-11-07 실기 블랙박스로 보정: 몸 회전이 바퀴보다 약 70ms 늦음, Maker Line 전압 계단(2040·2740·3440·4540mV)·왼쪽 끝 안 읽힘, Maker Line이 컬러 센서보다 약 12mm 뒤
#   그래서 따라가기를 바꿈: 지연 동안 바퀴가 돈 만큼 선 위치를 미리 계산(PRED_K), 코너 뒤 한쪽에 머무는 것을 적분으로 없앰(KI), 큰 문턱 보정 줄임(ST_DEAD 8)
#   실기 기록으로 고친 판단: 줄 위치·방향은 BODY_LAG_MS 전 방향으로 계산 / 놓친 쪽은 약 20ms 전 선 위치로 판단(놓치는 순간 전압이 중간값을 거침) / 왼쪽 전압 계단(−10으로 읽혀도 −20mm까지)을 코너·표시 판단에 반영
#   가짜 코너 취소 / 흔들려 같은 선을 본 것은 표시·갈래가 아님 / 갈래로 돈 직후 반대쪽 검은색은 지나온 선 / 점선 토막은 코너가 아님 / 보이지 않는 선을 따라갈 때 바깥 센서가 선을 보면 그쪽으로 옮김
#   최고 실기(60bbc71e, 점선까지 감) 기록으로 더 고침: 보이지 않는 선에서 뒤로 안 감 / 코너 뒤 가운데에 다시 보인 선은 지나온 선(취소 안 함) / 그 회전 힘 복구(VL_DEAD) / 점선에서 몸이 비스듬해도 바깥 센서로 고침
#   ★ 상자가 라인 방향으로 15cm보다 길면 AV_DEPTH를 그 길이로 바꿀 것 (25cm 상자를 라인 방향으로 놓으면 지금 값은 시뮬에서 9번 모두 부딪힘.
#     AV_DEPTH 250이면 안 부딪히지만, 연습장 아래 직선처럼 상자 뒤 코너가 가까우면 코너를 놓침 — 시뮬 0/9, 아직 못 풂)
# =============================================================

# ======= 고급 설정 (보통은 그대로. 바꿀 값은 맨 아래 한 줄) ======= #
START_BUTTON = True     # True면 가운데 버튼을 눌렀다 떼면 출발
SWEEP_CAL = True        # 출발 전 제자리에서 좌우로 SWEEP_DEG씩 돌며 바깥 센서의 흰·검과 회전 비율을 잼
SWEEP_DEG = 20          #  좌우로 도는 각도(°) — 바깥 센서가 선을 지나야 함 (선에서 ±9.1°)
SWEEP_POWER = 35        #  그때 바퀴 파워
SWEEP_MIN = 8           #  흰·검 차이가 이보다 작으면(선을 못 지남) 스윕 값을 안 씀
# ---- Maker Line 전압(mV): 읽은 값 (elf_ml_ref의 sweep_log 실측). 보드 보정(버튼 2초 → 선 위로 훑기 → 버튼) 뒤 ---- #
ML_L = 930              # 선이 왼쪽 끝 센서 밑
ML_R = 4540             # 선이 오른쪽 끝 센서 밑
ML_SPAN_MM = 40.0       # 그 사이 거리 (센서 5개 간격 10mm)
ML_END = 60             # ML_L − 이것 밑, ML_R + 이것 위 = 선을 놓침 (실측 선 없음 490~530 / 데이터시트: 마지막 위치를 0.05~0.1·Vcc, 0.9~0.95·Vcc로 알려 주는 보드가 있음)
ML_CROSS = 4780         # 이보다 높으면 센서 다섯이 모두 검정 = 교차 (데이터시트 > 0.95·Vcc). 교차로 위에서 재서 고칠 것
ML_0 = 2740             # 선이 가운데일 때 전압 (실기 분포의 봉우리)
ML_10 = 700             # 선이 ±10mm일 때 가운데와의 전압 차
ML_K1 = 10.0 / ML_10    # 그 안쪽 mV → mm
ML_K2 = 10.0 / 1100     # 그 바깥쪽 mV → mm
ML_C = (ML_L + ML_R) / 2
ML_K = ML_SPAN_MM / (ML_R - ML_L)   # mV → mm
SIDE_MM = 30.0          # 바깥 컬러 센서: 선 가운데에서 옆으로
SENSOR_FWD = 187.6      # 바깥 컬러 센서가 바퀴축 앞에 있는 거리 (mm)
ML_FWD = 175.6          # Maker Line이 바퀴축 앞에 있는 거리 (mm). 사진 추정: 컬러 센서보다 약 12mm 뒤 — 실측하면 고칠 것
US_FWD = 170            # 초음파 센서가 바퀴축 앞에 있는 거리 (mm)
# ---- 따라가기 ---- #
E_A = 0.25              # 선 위치 거르기 (루프마다 새 값 쪽으로 이만큼 — 약 6ms 평균)
E_MS = 4                # 미분: E_MS × E_N ms 전 값과 비교 (약 20ms)
E_N = 5
BODY_LAG_MS = 70        # 조향을 바꾸면 바퀴는 바로 도는데 몸은 이만큼(ms) 늦게 돔 (실기 코너 뒤 흔들림으로 맞춤)
HH_N = BODY_LAG_MS // E_MS
KP2 = 3.5               # 선이 ±10mm 바깥일 때 1mm마다 조향 (안쪽은 맨 아래 KP. 안쪽을 약하게 해야 전압 계단에서 안 흔들림)
KI = 5.0                 # 선 위치 적분 (1mm가 1초 이어질 때 조향)
EI_MAX = 25             #  적분 한도 (조향)
PRED_K = 1.0            # 그 지연 동안 바퀴가 돈 만큼 선 위치를 미리 계산하는 배율 (0 = 안 함)
D_MAX = 40              # 미분이 조향에 더할 수 있는 최대 크기
G_CLAMP = 60            # 회전 감쇠가 조향에 더할 수 있는 최대 크기
ST_DEAD = 8             # 바닥 끌림 문턱 보정: 조향에 보탬 (실측: 좌우 dc 차 약 20까지 몸이 안 돎) — 덜덜 떨면 ↓
DEAD_RAMP = 8           #  조향이 이보다 작으면 보정도 그 비율만큼
MAX_STEER_DELTA = 68    # 한 번에 바꿀 수 있는 조향 크기
# ---- 바깥 센서 (흰색 100 · 검은색 0) ---- #
BLACK = 47              # 이 밑이면 검은색 (코너 판단)
BLACK_MK = 47           # 표시·갈래만 따로: 이 밑이면 검은색 (0 검정 ~ 100 흰색). 회색도 검은색으로 보려면 ↑ (55 → 60 → 65, 70은 넘기지 말 것)
DARK = 71               # 이 밑이면 조금이라도 어둡다
# ---- 선을 놓쳤을 때 ---- #
GAP_SIDE_MM = 40        # 바깥 센서가 가로선을 본 뒤 이 거리(mm) 안에 놓치면 코너
SIDE_MS = 200           #  … 그리고 이 시간(ms) 안에
BAR_JUMP = 6.0          # 선 위치가 약 20ms 사이 이만큼(mm) 그쪽으로 튀면 가로선
SIDE_NEAR = 15.0        # 바깥 센서가 따라가던 선에서 이보다 가까우면 그 선을 본 것
SAME_MM = 100           # 코너 뒤 이 거리(mm) 안에서만 '따라가던 선이 그쪽으로 빠져나가는 중'을 가림 (그 뒤로는 방향값이 낡아 진짜 코너까지 막음)
SIDE_LOST = 11.0        # 선이 사라지는 순간 어두운 바깥 센서가 따라가던 선에서 이보다 멀면 코너 (실기 첫 ㄷ자: 몸 −35°에서 14mm)
E_PLATEAU = 7.0         # 왼쪽 전압 계단: 선 위치가 이보다 왼쪽이면 실제로는 −20mm까지일 수 있음
E_SIDE_L = 5.0          # 선이 왼쪽으로 이만큼(mm) 넘게 있다 사라지면, 곧게 가도 못 찾을 때 왼쪽으로 돈다 (실기: 왼쪽 끝 센서가 안 읽혀 약 −8mm에서 끊김)
NEW_SIN = 0.6           # 코너 뒤 몸이 이만큼(sin, 37°) 넘게 틀어졌는데 선이 반대쪽으로 빠져나가면 다음 코너의 선을 건넌 것
MARK_SKEW = 0.8         # 몸이 약 30° 넘게 틀어져 있으면(몸 − 15cm 평균 방향 rad) 표시를 안 읽음 (바깥 센서가 따라가던 선을 표시로 착각: 실기 ㄷ자 끝)
CN_BASE = 200           # 코너 뒤 이 거리(mm)까지는 코너에서 정한 방향을 믿음. 그 뒤로는 몸과 60° 넘게 다르면 몸 방향
SKEW_SIN = 0.34         # 몸이 선과 20°(sin) 넘게 틀어졌다고 보는 값 (장애물 뒤: 뒤처진 쪽 바깥 센서가 본 검은색은 코너 증거가 아님)
CN_SAME = 5.0           # 코너 쪽으로 이 mm 넘게 보이면 같은 선 (가운데면 지나온 선)
CN_RETRY = 80           # 지나온 선을 다시 보고 이 거리(mm) 안에 또 없어지면 같은 코너
CN_CANCEL_MM = 30       # 코너 뒤 이 거리(mm) 안에 선이 다시 보이고 …
CN_CANCEL = 0.26        #  … 몸이 이만큼(rad, 15°) 덜 돌았으면 코너가 아니었던 것
CN_MM = 400             # 코너 뒤 이 거리(mm) 안에서만 그렇게 봄 (몸이 펴지는 거리)
E_SIDE = 12.0           # 선이 가운데에서 이만큼(mm) 넘게 비켜 있다 놓치면 그쪽으로 빠져나간 것 → 돌아옴
# 보이지 않는 선 따라가기: 코너·끊긴 선에서는 엔코더로 잰 '있어야 할 선'을 센서 줄이 따라감 (센서 줄이 바퀴축 앞 187.6mm라 제자리 회전은 센서를
#  옆으로 밀어 주고, 앞으로 가는 만큼 안쪽으로 돌아옴 → 코너를 돌며 센서가 새 선 위에 머무름. 코너 뒤 끊긴 선도 이 선으로 건넘)
VL_SPEED = 280          # 센서 줄이 그 선을 따라가는 속도 (mm/s)
VL_K = 4.0              # 그 선에서 1mm 비켜 있을 때 되돌아오는 속도 (mm/s)
VL_KMAX = 250           #  되돌아오는 속도 한도 (mm/s)
VL_BACK = 12            # 코너: 새 선 가운데는 선을 놓친 자리보다 이만큼(mm) 뒤
VL_MM = 220             # 코너 뒤 이 거리(mm)까지 찾고 못 찾으면 제자리 회전 (멀리 가면 제자리 회전으로 선에 못 돌아옴)
VL_MS = 2500            # 이 시간(ms)이 지나도 못 찾으면 제자리 회전으로 (뒤로는 안 가니 거리만 보면 안 끝날 수 있음)
VL_DEAD = 20            # 좌우 파워 차에 더함: 제자리에 가까운 회전은 바닥 끌림이 큼 (실측: 좌 +25·우 −36이면 45°/s뿐, 좌 +31·우 −39면 80°/s)
VL_DC = 75              # 이때 모터 파워 한도
VL_END_E = 12.0         # 몸이 많이 틀어졌을 때(cos < VL_END_COS, 60° 넘게) 선이 이보다 끝 쪽에 보이면 아직 안 받음 (실기: 받자마자 끝으로 빠져나가 놓침)
VL_END_COS = 0.5
VL_HOLD = 0.34          # 장애물 뒤 몸이 아직 비스듬한 채 만난 코너: 몸과 새 선이 이루는 각의 cos가 이보다 작으면(70° 넘게 틀어짐) 선이 보여도 계속 따라감
VL_SEEN = 15            # 바깥 센서가 이 거리(mm) 이어서 검으면 선이 그 밑에 있다고 봄 (몸이 VL_SEEN_COS 안으로 펴졌을 때)
VL_SEEN_COS = 0.7
GAP_MM = 280            # 끊긴 선·가는 선: 이 거리(mm)까지 지난 선의 연장선을 따라감 (규정 끊김 ≤ 10cm, 연습장 5mm 선 약 21cm를 Maker Line이 못 볼 때도)
GAP_EDGE = 100          # 코너 뒤 선이 끝으로 빠져나가 놓침: 이 거리(mm)만 그 선을 따라가 보고 그쪽으로 제자리 회전
GAP_NEAR = 150          # 코너 뒤 CN_MM 안에서 가운데로 사라짐: 이 거리(mm)까지만 곧게 (연습장 코너 뒤 끊김 14cm)
SEARCH_DEG = 110        # 제자리 회전으로 찾을 때 이 각도(°)까지 돌면 반대쪽으로
DRIFT_ST = 40           # 선이 끝 쪽으로 빠져나가 놓침: 이 조향부터 …
DRIFT_K = 1.0           #  … 1mm 갈 때마다 이만큼 세게 …
DRIFT_MM = 100          #  … 이 거리(mm)까지. 그래도 못 찾으면 제자리 회전
PASS_MAX = 36           # 바깥 센서가 코너의 가로선을 지날 때 어두운 길이 (실기 21~27mm). 이보다 길면 따라가던 선에 걸친 것 → 코너 증거 아님 (실기 42~50mm)
SHORT_GAP = 60          #  … 끊긴 구간이 이 거리(mm) 이상이었고 (굽은 선에서 잠깐 놓친 것과 구별)
SHORT_Y = 30.0          #  … 다시 찾은 선이 연장선에서 이 거리(mm) 안일 때
SHORT_MM = 50           # 끊긴 선 뒤 찾은 선이 이 거리(mm) 안에 또 없어지면 점선: 코너로 보지 않고 같은 연장선을 이어 감
FOUND_MS = 8            # 놓친 뒤 선이 이 시간(ms) 이어져야 찾은 것 (가는 선이 깜빡여도 조향이 튀지 않게)
# ---- 갈림 표시 (규정 7.6: 15×30mm, 선 가장자리에서 15mm, 갈림점 100mm 이상 앞, 합류점에도, 가야 할 쪽에) ---- #
MARK_MIN = 16           # 바깥 센서 하나만 어두운 길이가 이 mm부터 …
MARK_MAX = 62           #  … 이 mm까지이고, 그 안에 BLACK이 있고,
MARK_E = 13.0           #  그동안 선이 가운데에서 이 mm 안이고,
MARK_YAW = 12           #  방향이 이 각도(°)보다 덜 바뀌고,
MARK_CLEAN = 5.0        #  검은 동안 한 번은 선이 그쪽으로 이 mm보다 덜 치우쳐야 함 (흔들려 따라가던 선을 본 것을 거름: 실기 왼쪽 계단)
MARK_WAIT = 30          #  끝난 뒤 이 거리(mm)를 더 가도 선이 가운데 근처면 표시 (코너 가로선은 여기서 걸러짐. Maker Line이 바깥 센서보다 약 12mm 뒤라 15로는 모자람: 실기)
MARK_SOON = 40          # 표시를 읽고 이 거리(mm) 안에 선이 없어지면 표시가 아니라 코너의 가로선
MARK_SAME = 7.0         # 표시 쪽 바깥 센서가 검어도 선이 그쪽으로 이 mm 넘게 치우쳐 있으면 같은 선 (갈래 아님: 실기 T 앞)
MARK_SAME_R = 15.0      #  오른쪽은 갈래가 들어오면 선 위치도 그쪽으로 치우침 (7로 하면 진짜 갈래를 놓침: 실기)
MARK_GO = 20            # 표시를 확인하고 이 거리(mm)부터 갈래를 기다림
MARK_MM = 300           # 늦어도 이 거리(mm)에서 표시 끝
MARK_DONE = 20          # 표시 쪽으로 이만큼(°) 돌아 선을 따라가면 갈래에 들어선 것 → 끝
MARK_BIAS = 0.0         # 그동안 표시 쪽으로 비켜 서는 양 (mm). 실기: 10이면 왼쪽 표시 전압이 닿지 못해(왼쪽은 약 −8mm에서 끊김) 선을 왼쪽 끝으로 밀어내 놓침
BRANCH_ST = 65          # 갈래로 돌 때 조향
BRANCH_DEG = 5          #  몸이 이 각도(°)까지 돌기 전에는 보이는 선을 무시 (곧은 갈래를 다시 잡지 않게)
BRANCH_E = 5.0          #  선이 표시 반대쪽으로 이 mm 넘게 보이면 지나온 곧은 선 → 계속 돎
BR_STRICT = 3.0         #  그때 선이 표시 쪽으로 이 mm 넘게 보여야 받음
BR_GUARD = 300          # 갈래로 돈 뒤 이 거리(mm) 안에서 … (실기 합류점: 오른쪽으로 10°만 돌고 왼쪽 선을 따라감)
BR_BACK = 8             #  … 몸이 돌기 시작한 방향보다 이 각도(°) 넘게 반대쪽으로 돌아가면 다른 갈래를 따라가는 것
BRANCH_AFTER = 150      #  갈래로 돈 뒤 이 거리(mm)까지는 반대쪽 바깥 센서의 검은색을 코너로 안 봄 (지나온 곧은 선)
BRANCH_MAX = 90         #  이 각도(°)까지 돌아도 없으면 그만
BRANCH_POWER = 45       #  그때 파워
# ---- 속도 제한 표시 (규정 7.7: 선 양옆 15×60mm) ---- #
ZONE_MM = 46            # 선을 가운데 근처로 따라가며 바깥 센서가 이 길이(mm) 넘게 이어서 검으면 표시
ZONE_POWER = 55         # 그 뒤 파워 (dc 66 ≈ 0.5 m/s, 55 ≈ 0.40 m/s)
# ---- 자동 정지 (연습용) ---- #
STOP_ON_LOST = True     # 연습(AUTO_STOP): 선을 잃고 제자리에서 양쪽을 다 돌아 봐도 없으면 헤매지 않고 멈춤 → 블랙박스에 잃은 순간이 남음
W_NORM = 81             # 흰색 문턱
OFF_STOP_MS = 4500      # 선 없음 + 바깥 둘 다 흰색이 이만큼(ms) 이어지면 멈춤 (곧게 찾기 1.5초 + 양쪽 찾기 3초를 끊지 않게)
DARK_STOP_MS = 400      # 모두 검정이 이만큼
GRAY_STOP_MS = 600      # 선 없음 + 바깥 둘 다 회색(매트 밖)이 이만큼
LOG_MS = 4              # 블랙박스 기록 간격 (ms)
LOG0_N = 2000           # 출발 뒤 처음 이만큼도 따로 기록 (2000 × 약 4.4ms = 약 9초: 첫 표시·갈림·두 번째 표시까지)
LOG_N = 1250            # 블랙박스 기록 수 (1250 × 4ms = 5초)
NOTE_N = 300            # 판단 기록 수
# ---- 평지 속도·산 ---- #
WHEEL_MM = 81.6         # 바퀴 지름 (mm)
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
# ---- 장애물 ---- #
US_MS = 25              # 초음파는 이 간격(ms)마다만 읽음
US_MM = 260             # 이보다 가까우면 장애물 → 천천히 라인을 따라 다가감
AV_NEAR = 110           # 초음파가 이보다 가까워지면 멈추고 비켜 감
AV_APPROACH = 30        # 다가갈 때 파워 (천천히 → 라인 방향을 정확히 잼)
US_YAW = 60             # 최근 회전 속도가 이 °/s보다 작을 때(거의 곧게)만 장애물을 봄
US_AFTER = 400          # 장애물을 비켜 간 뒤 이 거리(mm)는 다시 안 봄
PT_MM = 5               # 선 위치를 이 거리(mm)마다 기록 → 장애물 앞에서 이 점들에 맞춘 직선 = 라인 방향
FIT_RMS = 3.0           #  점들이 그 직선에서 평균 이만큼(mm) 넘게 벗어나면 굽은 곳이 섞인 것 → 더 짧게 다시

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
    show("CONNECT", port)                 # START 뒤 여기서 멈추면 이 장치가 범인
    for _ in range(50):
        try:
            return make(port, *a)
        except OSError:
            show("PORT WAIT")
            wait(100)
    return make(port, *a)                 # 그래도 안 되면 오류를 그대로 (화면 ERROR)


LM = (dev(Motor, Port.A, Direction.COUNTERCLOCKWISE), dev(Motor, Port.B))   # 좌 모터 2개
RM = (dev(Motor, Port.C), dev(Motor, Port.D, Direction.COUNTERCLOCKWISE))   # 우 모터 2개
# ↑ 출발하자마자 제자리에서 돌거나 뒤로 가면 그쪽 모터의 Direction을 반대로 바꿀 것
cL = dev(ColorSensor, Port.S1)        # 왼쪽 바깥
cR = dev(ColorSensor, Port.S3)        # 오른쪽 바깥
ml = dev(AnalogSensor, Port.S2, True)  # Maker Line AN (custom=True)
ul = dev(UltrasonicSensor, Port.S4)   # 초음파
MM_PER_DEG = 3.1416 * WHEEL_MM / 360  # 바퀴 1도에 가는 거리(mm)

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


# ---- 장애물 피하기 (elf_best와 같음): 엔코더로 방향·거리를 재며 옆으로 비켜 지나가 라인으로 돌아옴 ---- #
#  규정(Robotex 2026 LFE): 장애물은 최대 25×15×10cm, 닿아도 됨, 지나서 30cm 안에 다시 라인 위, 장애물 뒤 라인은 20cm 이상 곧음
#  ① 비켜 나감: AV_SIDE 쪽으로 AV_ANG° 제자리 회전 → 바퀴축이 라인에서 AV_OUT mm 옆에 올 때까지 곧게
#  ② 나란히: 라인 방향으로 돌아 장애물 뒤끝(앞면 + AV_DEPTH)을 AV_CLEAR 지날 때까지 곧게
#  ③ 돌아옴: 라인 쪽으로 90° 돌아 센서 줄이 라인을 볼 때까지 곧게 (라인을 본 자리로 옆 위치를 바로잡음)
#  ④ 폄: 센서 줄을 라인 위에 둔 채 라인 방향으로 밀고 가며 몸을 폄 (코너와 같은 식) → 몸이 AV_DONE° 안으로 들어오고 선이 가운데 근처면 따라가기에 넘김
#     바퀴축을 라인까지 가져가서 펴면 센서 줄이 약 190mm 늦게 내려앉아, 뒤에 곧 코너가 있으면 코너를 놓침
AV_SIDE = 1             # 비켜 갈 쪽 (1 = 왼쪽, −1 = 오른쪽)
AV_ANG = 75             # 나갈 때 라인과 이루는 각도 (°)
AV_OUT = 285            # 바퀴축을 라인에서 이만큼(mm) 옆으로 (장애물 반폭 최대 125 + 로봇 반폭 106 + 여유)
AV_DEPTH = 150          # 장애물 길이(라인 방향, mm) — 잴 수 없음. 규정 최대 25×15cm를 라인을 가로질러 놓았다고 봄
AV_CLEAR = 140          # 장애물 뒤끝을 바퀴축이 이만큼 지나서 돌아옴 (폄 때 몸 뒤 모서리가 약 117mm 휘둘러짐 + 여유)
AV_TILT = 5             # 나란히 갈 때 장애물 반대쪽으로 이만큼(°) 기울임
AV_POWER = 55           # 피하는 동안 곧게 갈 때 파워
AV_SLOW = 15            # 멈추기 직전 파워
AV_RAMP = 120           # 멈출 자리 이만큼(mm) 앞부터 AV_POWER → AV_SLOW로 줄임
AV_TURN_P = 38          # 제자리 회전 파워
AV_HK = 0.6             # 곧게 갈 때 방향 어긋남(우 − 좌 모터 각도 1도)마다 파워 차
AV_ROW = 8              # 센서가 라인을 처음 본 순간 센서 줄은 라인 가운데에서 이만큼(mm) 앞
AV_PAST = 50            # 센서 줄이 라인을 이만큼(mm) 지나도 못 보면 엔코더로 잰 라인 위치로 폄
AV_DONE = 45            # 폄: 몸이 라인과 이 각도(°) 안이고 선이 가운데 근처면 따라가기에 넘김
AV_END = 11             #  선이 안 보여도 이 각도(°) 안이면 넘김 (따라가기의 '끊긴 선'이 이어받음)
AV_HOLD_MM = 250        # 넘긴 뒤 이 거리(mm) 안에 코너가 오면 몸이 비스듬한 채 만난 것 (VL_HOLD)
AV_SIDE_NEAR = 10.0     #  그때는 바깥 센서가 따라가던 선에서 이만큼만 떨어져도 새 선으로 봄 (SIDE_NEAR보다 작게: 앞선 쪽 센서가 코너를 먼저 만남)
AV_POS = [0.0, 0.0]     # 피하는 동안 바퀴축 위치 (라인 좌표 mm: 라인 방향 x, 왼쪽 y — 장애물을 본 자리 = x 0)
AV_ODO = [0, 0, 0.0]    # [마지막 (좌 + 우) 모터 각도, 라인 방향 h0, (우 − 좌) 모터 각도 1 → 몸 rad]
AVL = []                # 피하기 기록 — 멈춘 뒤 'AV' 줄로 출력. 장애물마다:
AV_LBL = ("시각ms", "주행mm", "초음파mm", "맞춤", "몸°", "축y", "나감x", "y", "나란x", "y", "라인x", "y", "끝x", "y", "끝°",
          "찾음", "걸린ms")   # 맞춤 = 라인 방향을 맞춘 직선의 벗어남 mm×10 (−1 = 15cm 평균 방향, −2 = 코너 앞 직선 + 90°)


def av_odo():
    # 바퀴축 위치를 라인 좌표로 더함 — 회전 중·멈추며 미끄러져 간 거리도 셈. 지금 (우 − 좌) 모터 각도를 돌려줌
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
    # dus = 초음파가 본 장애물 앞면까지 거리(mm), h0 = 라인 방향 ((우 − 좌) 모터 각도), y0 = 바퀴축이 라인 중심에서 왼쪽으로 떨어진 거리(mm, 모르면 None)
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
    # 돌아오다 센서 줄이 라인을 봄 → 거기서 옆 위치를 바로잡음 (AV_PAST mm 넘게 지나도 못 보면 엔코더로 잰 위치를 그대로 믿음)
    found = av_go(hb, lambda x, y: s * y - SENSOR_FWD + AV_PAST, look)
    ph = (av_odo() - h0) * AV_ODO[2]
    if found:
        AV_POS[1] = s * AV_ROW - SENSOR_FWD * sin(ph)
    else:
        print("장애물 뒤 라인을 못 찾음")
    rec += [int(AV_POS[0]), int(AV_POS[1])]
    # 폄: 센서 줄이 라인 방향으로 VL_SPEED, 라인 쪽으로 VL_K × 벗어난 만큼 움직이게 (앞서 간 점 제어 — 보이지 않는 선 따라가기와 같은 식)
    t_sl = StopWatch()
    done = AV_DONE * 0.01745
    end = AV_END * 0.01745
    while t_sl.time() < 3000:
        ph = (av_odo() - h0) * AV_ODO[2]
        if -end < ph < end or (-done < ph < done and look()[2] < 60):
            break
        cp = cos(ph)
        sp = sin(ph)
        q = VL_K * (AV_POS[1] + ML_FWD * sp)
        q = -VL_KMAX if q < -VL_KMAX else (VL_KMAX if q > VL_KMAX else q)
        vdrive(VL_SPEED * cp - q * sp, (-VL_SPEED * sp - q * cp) / ML_FWD)
    rec += [int(AV_POS[0]), int(AV_POS[1]), int(ph * 57.3), 1 if found else 0, t_av.time()]


YAW_K = 213             # 맨 아래 YAW_ENC_K 값으로 바뀌고, 출발 스윕에서 다시 잼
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
RUN_VAL = [None]        # 실제로 쓴 빛값 (블랙박스 머리줄용)
LOG0 = bytearray(LOG0_N * 8)  # 처음 약 9초 (ㄷ자·표시·갈림을 보려고. 같은 형식)
LOG = bytearray(LOG_N * 8)   # 블랙박스 [왼쪽·오른쪽 원값, ML 전압/20, 조향+128, 파워, 상태, 회전속도/8+128, 앞 기록과의 간격 ms]
NOTES = []              # 판단이 바뀐 순간들 (시각 ms, 주행 mm, 내용)
DBG = None              # 시뮬 진단용 (실기에서는 None)
HS = [0.0]              # 약 15cm 평균 몸 방향 (rad)
LB_W = (200, 120)   # 라인 방향을 맞출 구간 길이 (mm)
PT_N = 64               # 선 위치 기록 칸 (5mm마다 → 약 32cm)
PT = [(0.0, 0.0, -1e9, 0.0)] * PT_N     # [x, y (엔코더로 더한 좌표, mm), 그때 주행 거리, 그때 방향 rad]
RUN_T = StopWatch()


def note(d, text):
    # 판단이 바뀐 순간을 적어 둔다. 달리는 동안은 출력하지 않는다 (루프가 느려지지 않게)
    if len(NOTES) < NOTE_N:
        NOTES.append((RUN_T.time(), int(d), text))


def line_dir(d_from, d_to, span, nmin):
    # 주행 거리 d_from~d_to 사이에 기록한 선 위치 점들에 맞춘 직선 → (방향 rad — 그때 달리던 쪽, 점들이 직선에서
    # 벗어난 평균 mm, 평균 x, 평균 y, 마지막 점의 주행 거리). 점이 nmin개 미만이거나 span(mm)도 안 퍼졌으면 None.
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
    # 장애물 앞에서 라인 방향(rad)과 선 중심 직선 (평균 x, y) — 모르면 None:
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


def line_base(d, fallback, ps, d_min):
    # 지금 라인 방향(rad): 지난 코너(d_min) 뒤의 선 위치 점들에 맞춘 직선 (코너의 가로선이 섞이지 않게 마지막 20mm는 뺌). 짧은 구간은 안 씀: Maker Line 전압이
    # 계단이라 70mm 맞춤은 방향이 20° 가까이 틀림. 없으면 코너 바로 뒤에는 코너에서 정한 방향, 그 뒤로는 약 15cm 평균 몸 방향
    for w in LB_W:
        r = line_dir(max(d - w - 20, d_min), d - 20, w / 2, 6)
        if r is not None and r[1] < FIT_RMS and d - 20 - r[4] < 30:
            return r[0]
    if d - d_min < CN_BASE:
        return fallback
    q = ps - fallback
    q -= 6.2832 * round(q / 6.2832)
    return fallback if -1.05 < q < 1.05 else HS[0]


def vdrive(v, w):
    # 바퀴축 속도 v(mm/s) · 회전 w(rad/s, 좌 +) → 모터 파워 (바닥 끌림 문턱 보탬). 돌려주는 값 = (좌 − 우) 파워 (기록용)
    dv = w * 57.3 * (1000 / YAW_K) * MM_PER_DEG / 2
    l = v - dv
    r = v + dv
    left = l / V_SLOPE + (DC0 if l > 0 else -DC0)
    right = r / V_SLOPE + (DC0 if r > 0 else -DC0)
    if w > 0:
        left -= VL_DEAD / 2
        right += VL_DEAD / 2
    elif w < 0:
        left += VL_DEAD / 2
        right -= VL_DEAD / 2
    left = -VL_DC if left < -VL_DC else (VL_DC if left > VL_DC else left)
    right = -VL_DC if right < -VL_DC else (VL_DC if right > VL_DC else right)
    for m in LM:
        m.dc(left)
    for m in RM:
        m.dc(right)
    return left - right


def side_gap(x, e, bq):
    # 바깥 센서(x: −1 왼쪽, 1 오른쪽)와 따라가던 선 사이 거리(mm). 왼쪽은 전압이 약 2040mV(e −10)에서 멈춘 채 선이 −20mm까지 감(실기) → 가장 가깝게 봄
    if x < 0 and e < -E_PLATEAU and bq > 0.9:
        e = -20.0
    return (SIDE_MM - x * e) * bq


def side_name(s):
    return "왼쪽" if s < 0 else "오른쪽"


def e_txt(e, ps):
    # 기록에 덧붙임: 선 위치(mm, + = 선이 오른쪽)와 몸 방향(°, 출발 방향 0, 왼쪽 +)
    return " e" + str(int(e)) + " 몸" + str(int(ps * 57.3))


def calibrate(VALUE):
    # 출발 준비: 바깥 센서가 값을 줄 때까지 기다리고, 제자리 스윕으로 흰·검과 회전 비율을 잼 → [wL, bL, wR, bR]
    global YAW_K
    wL, bL, wR, bR = VALUE
    show("SENSOR CHECK")
    t_rdy = StopWatch()
    t_msg = 0
    while True:
        try:
            a, b = int(cL.reflection()), int(cR.reflection())
        except OSError:                             # 센서 재시작 중 읽기 오류 → 0으로 보고 계속 기다림
            a = b = 0
        if a + b > 4:
            break
        if t_rdy.time() >= t_msg:
            print("센서 값 0 — 기다리는 중: 좌", a, "우", b, "(케이블·포트 S1 좌·S3 우 확인)")
            show("WAIT", a, b)
            t_msg += 1000
        wait(10)
    print("센서 준비됨: 좌", a, "우", b, "ML", ml.voltage(), "mV  배터리", ev3.battery.voltage(), "mV")
    show("READY", a, b)
    if START_BUTTON:
        show("PRESS CENTER")
        while Button.CENTER not in ev3.buttons.pressed():
            wait(10)
        while Button.CENTER in ev3.buttons.pressed():
            wait(10)                                # 손을 뗀 뒤 움직인다 (로봇을 건드리지 않게)
    if not SWEEP_CAL:
        return wL, bL, wR, bR
    show("SWEEP")
    bufs = ([], [])                                 # 바깥 센서 읽은 값 전부
    mlc = [0, 0, 0, 0, 0]                           # Maker Line이 스윕 중 읽은 전압 횟수 (왼쪽 끝 · 왼쪽 · 가운데 · 오른쪽 · 오른쪽 끝)
    pass2 = []                                      # 왼쪽으로 훑을 때 [(우 − 좌) 모터 각도, 왼쪽 값, 오른쪽 값]
    a0 = encR.angle() - encL.angle()
    lim = SWEEP_DEG * 1000 // YAW_K                 # 그 각도만큼의 (우 − 좌) 모터 각도
    for tgt, sgn, keep in ((-lim, 1, False), (lim, -1, True), (0, 1, False)):
        t_sw = StopWatch()
        while t_sw.time() < 1500:
            h = encR.angle() - encL.angle() - a0
            if (sgn > 0 and h <= tgt) or (sgn < 0 and h >= tgt):
                break
            for m in LM:
                m.dc(sgn * SWEEP_POWER)             # sgn +1 = 오른쪽으로 제자리 회전
            for m in RM:
                m.dc(-sgn * SWEEP_POWER)
            x, y = int(cL.reflection()), int(cR.reflection())
            bufs[0].append(x)
            bufs[1].append(y)
            z = int(ml.voltage())
            if 700 < z < 4700:
                mlc[(z - 700) // 800] += 1
            if keep:
                pass2.append((h, x, y))
    for m in LM + RM:
        m.brake()
    wait(200)
    print("ML 스윕 전압 횟수 (왼끝 왼 가운데 오른 오른끝)", mlc)
    if mlc[0] * 5 < mlc[4] or mlc[4] * 5 < mlc[0]:  # 선이 양쪽 끝을 다 지나는데 한쪽 끝이 거의 안 나옴
        print("★ Maker Line 한쪽 끝이 선을 못 봄 — 보드 보정을 다시 (센서 5개 모두 선을 지나게 훑기)")
        show("ML END?")
    cal = []
    for q in bufs:                                  # 흰색 = 밝은 쪽 절반의 가운데값, 검정 = 어두운 쪽 1/4의 가운데값 (잡음에 안 치우침)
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
    if len(cal) == 4:
        wL, bL, wR, bR = cal
        print("스윕 보정 VALUE", cal)
        # 회전 비율: 왼쪽으로 훑을 때 두 바깥 센서가 선을 지나는 (우 − 좌) 모터 각도 차 ↔ 실제 2 × atan(30 / 187.6)
        cs = []
        for i in (1, 2):
            thr = (cal[2 * i - 2] + cal[2 * i - 1]) // 2
            hs = [r[0] for r in pass2 if r[i] < thr]
            cs.append((hs[0] + hs[-1]) / 2 if hs else None)
        if cs[0] is not None and cs[1] is not None and cs[1] > cs[0]:
            yk = 2 * atan2(SIDE_MM, SENSOR_FWD) * 57.2958 * 1000 / (cs[1] - cs[0])
            print("회전 비율 YAW_K", int(yk), "(지금", YAW_K, ")")
            if 170 <= yk <= 260:
                YAW_K = int(yk)
    else:
        print("스윕 보정 안 함 (센서가 선을 못 지남) — 로봇을 선 위에 놓고 출발할 것")
    return wL, bL, wR, bR


def run(VALUE, POWER, KP, KD, KG, ST_BANK, AUTO_STOP):
    wL, bL, wR, bR = calibrate(VALUE)
    RUN_VAL[0] = [wL, bL, wR, bR]
    gL, gR = max(1, wL - bL), max(1, wR - bR)
    kr = YAW_K * 3.1416 / 180000                    # (우 − 좌) 모터 각도 1 → 몸 rad
    aR = encR.angle()
    aL = encL.angle()

    def look():
        # 장애물 뒤 선 찾기용: 왼쪽·오른쪽 정규화 값, 가운데 = 선이 가운데 근처면 40 · 보이면 70 · 없으면 100
        a = (min(max(int(cL.reflection()), bL), wL) - bL) * 100 // gL
        b = (min(max(int(cR.reflection()), bR), wR) - bR) * 100 // gR
        x = ml.voltage()
        if x < ML_L - ML_END or x > ML_R + ML_END:
            return a, b, (40 if x > ML_CROSS else 100)
        return a, b, (40 if -12 < (x - ML_C) * ML_K < 12 else 70)

    prev_steer = 0
    mem = -1                # 선을 놓쳤을 때 돌 쪽 (−1 왼쪽, +1 오른쪽)
    yema = 0                # 최근 회전 속도 크기 평균 (°/s × 16, 약 0.05초)
    h = aR - aL
    h_avg = h               # 선을 따라갈 때의 평균 방향 (우 − 좌 모터 각도)
    h_slow = h              # 더 긴 평균 방향 (선을 따라 약 15cm) — 장애물을 비켜 갈 때 라인 방향
    HS[0] = h * kr
    dir_rad = h * kr        # 지금 라인 방향 (rad) — 코너마다 ±90°
    vl_on = False           # 보이지 않는 선을 따라가는 중
    vl_x = vl_y = 0.0       #  그 선 위의 한 점 (엔코더 좌표, mm)
    vl_c = 1.0              #  그 선의 방향 (cos, sin)
    vl_s = 0.0
    vl_a = 0.0              #  그 선의 방향 (rad)
    vl_mm = 0               #  이 거리(mm)까지 찾음
    vl_hold = False         #  장애물 뒤 코너: 몸이 그 선 쪽으로 펴질 때까지 선이 보여도 계속 따라감
    vl_sh = -10000.0        #  바깥 센서로 그 선을 옮긴 거리
    vl_t = 0                #  시작 시각
    av_d = -10000.0         # 장애물을 비켜 간 거리
    srch_d = -1.0           # 제자리 회전으로 찾기 시작한 놓침
    srch_h = h              #  그때 방향
    srch_n = 0              #  그 뒤 방향을 바꾼 횟수
    srch_side = mem         #  찾는 방향 (센서가 검은색을 볼 때마다 바뀌는 mem에 덮이지 않게)
    d = d_prev = (aL + aR) * MM_PER_DEG / 2
    e = 0.0                 # 선 위치 (mm, + = 선이 오른쪽)
    ef = 0.0                # 거른 선 위치
    eh = [0.0] * E_N        # 미분용 기록
    hh = [h] * HH_N         # 몸이 아직 못 따라온 회전을 재는 방향 기록
    hh_i = 0
    hh_old = h
    ei = 0.0                # 선 위치 적분 (코너 뒤 몸이 비스듬한 동안 줄이 한쪽에 머무는 것을 없앰)
    t_ei = 0
    eh_i = 0
    t_eh = 0
    see = True              # Maker Line이 선을 본다
    see_t = 0               # 놓친 뒤 선이 보이기 시작한 시각
    lost_d = -1.0           # 선을 놓친 거리(mm), 아니면 −1
    lmode = 0               # 이번 놓침: 0 빠져나감(돌아옴) · 1 끊긴 선(연장선) · 2 코너(새 선) · 3 표시 쪽으로 회전
    side_d = -10000.0       # 바깥 센서 하나가 가로선(코너)을 마지막으로 본 거리
    side_t = -10000         #  그 시각 (제자리에서 돌면 거리가 안 늚)
    side_s = 0              #  그 쪽
    corner_side = 0         # 방금 코너로 쓴 쪽 (그 센서가 밝아질 때까지 같은 검은 구간으로 코너를 또 만들지 않음)
    cn_d = -10000.0         # 마지막 코너의 거리
    cn_old = None           # 코너 전 (방향, 거리, 몸 방향, 쪽) — 가짜 코너면 되돌림
    cn_retry = -10000.0     # 코너 뒤 지나온 선을 다시 본 거리
    cn_rs = 0               #  그 코너의 쪽
    cn_keep = None          #  그 코너 전 (방향, 거리, …): 선이 안 끝나고 이어지면 코너가 아니었던 것 → 되돌림
    found_d = -10000.0      # 끊긴 선 뒤 선을 다시 찾은 거리
    short_ok = False        #  그 놓침이 끊긴 선이었나 (점선: 곧 또 없어져도 코너가 아니고 같은 연장선)
    was_gap = False         # 마지막 보이지 않는 선이 끊긴 선이었나
    vl_ye = 0.0             # 센서 줄이 보이지 않는 선에서 왼쪽으로 떨어진 거리
    bs = 0                  # 바깥 센서 하나만 검은 쪽
    bar = False             # 그 검은색이 가로선인가
    pass_ok = False         # 그 검은색이 코너 뒤 비스듬해서 본 같은 선은 아닌가
    pass_d = -10000.0       #  그때 마지막 거리 (밝아진 뒤 선이 없어지면 코너: 같은 선이 빠져나갈 때는 바깥 센서가 아직 검음)
    pass_s = 0              #  그 쪽
    edge_d = -10000.0       # 선이 가운데 근처였던 마지막 거리
    # 갈림 표시
    mk_side = 0             # 표시를 본 쪽 (−1 왼쪽, 1 오른쪽). 표시 쪽 갈래에 들어서면 0
    mk_go = False           # 표시 쪽 갈래가 아직 안 왔다 (비켜 서서 기다리는 중)
    mk_d = -10000.0         # 표시를 확인한 거리
    mk_h = h                # 그때 방향
    run_side = 0            # 바깥 센서 하나만 어두운 쪽
    run_d = 0.0             #  시작한 거리
    run_h = h               #  시작한 방향
    run_ok = False          #  그동안 내내 표시를 읽어도 되는 때였나
    run_black = False       #  그동안 검은색이 한 번이라도 있었나
    run_c = False           #  검은 동안 선이 그쪽으로 치우치지 않은 때가 있었나
    run_len = 0.0           #  마지막으로 끝난 어두운 구간의 길이
    wait_side = 0           # 표시 후보의 쪽 (끝난 뒤 MARK_WAIT를 더 가며 확인)
    wait_d = 0.0
    br_on = False           # 표시 쪽 갈래로 도는 중
    br_h = h                #  돌기 시작한 방향
    br_d = -10000.0         #  다 돈 거리
    br_s = 0                #  돈 쪽
    br_wrong = False        #  다른 갈래를 따라가는 중으로 봄
    br_strict = False       #  그래서 다시 도는 중: 표시 쪽에 보이는 선만 받음
    zone = False            # 속도 제한 표시를 읽음
    zone_d = d
    # 장애물
    av_until = -1.0         # 이 거리까지는 장애물을 안 봄
    near = -1.0             # 장애물을 처음 본 거리 (그 뒤 천천히 다가가는 중), 아니면 −1
    n_us = 0                # 초음파가 연달아 장애물을 본 횟수
    t_us = 0
    ox = oy = 0.0           # 바퀴축 위치 (엔코더로 더함, mm) — 선 위치 기록용
    od = d
    pt_i = 0
    # 기록·자동 정지
    li = 0
    t_log = 0
    t_allw = t_alld = t_allg = -1
    shown = 0
    steer = 0
    RUN_T.reset()
    sw = StopWatch()

    while True:
        # ---- 센서 읽기 ---- #
        v = int(ml.voltage())
        rL = int(cL.reflection())
        rR = int(cR.reflection())
        now = sw.time()
        STAT[0] += 1
        yr = yaw_rate()                             # 회전 속도(좌 +) — 엔코더 각도도 여기서 한 번 읽음
        yema += ((yr if yr > 0 else -yr) * 16 - yema) // 32
        h = _YA[1] - _YA[0]
        d_prev = d
        d = (_YA[0] + _YA[1]) * MM_PER_DEG / 2      # 주행 거리(mm)
        nL = (min(max(rL, bL), wL) - bL) * 100 // gL   # 0 = 검정 ~ 100 = 흰색
        nR = (min(max(rR, bR), wR) - bR) * 100 // gR
        # ---- Maker Line: 교차 · 선 위치 · 선 없음 ---- #
        cross = v > ML_CROSS
        if cross:
            see = True
        elif v > ML_R + ML_END or v < ML_L - ML_END:
            see = False
        else:
            see = True
            e = v - ML_0                            # 실측 계단: 선이 ±10mm면 2040·3440mV, ±20mm면 930·4540mV
            if e > ML_10:
                e = 10.0 + (e - ML_10) * ML_K2
            elif e < -ML_10:
                e = -10.0 + (e + ML_10) * ML_K2
            else:
                e = e * ML_K1
        if see and vl_on and lost_d >= 0:
            x = cos(hh_old * kr - vl_a)
            if (vl_hold and x < VL_HOLD) or ((e < -VL_END_E or e > VL_END_E) and x < VL_END_COS):
                see = False                         # 몸이 그 선과 아직 너무 틀어짐: 지금 따라가기로 넘기면 앞으로 갈수록 센서 줄이 선에서 멀어짐
        if see and lost_d < 0 and not br_on and d - br_d < BR_GUARD and e * br_s < 0 and -(hh_old - br_h) * br_s * YAW_K // 1000 <= -BR_BACK:
            see = False                             # 표시 쪽으로 돌았는데 몸이 시작 방향보다 반대쪽으로 돌아감 + 선도 반대쪽: 다른 갈래를 따라가는 중
            br_wrong = True
            br_d = -10000.0
        if see and lost_d >= 0 and lmode == 3 and mk_side != 0 and e * mk_side < (BR_STRICT if br_strict else -BRANCH_E):
            see = False                             # 표시 쪽으로 도는 중 반대쪽에 보이는 선은 지나온 선
        if not see:
            see_t = now
        elif lost_d >= 0 and now - see_t < FOUND_MS:
            see = False                             # 놓친 뒤 잠깐 비친 선은 아직 안 찾은 것
        ef += (e - ef) * E_A
        if now - t_eh >= E_MS:
            t_eh = now
            eh_i = eh_i + 1 if eh_i + 1 < E_N else 0
            eh[eh_i] = ef
            hh_i = hh_i + 1 if hh_i + 1 < HH_N else 0
            hh_old = hh[hh_i]                       # BODY_LAG_MS 전 방향 (이 칸은 곧 덮어씀)
            hh[hh_i] = h
        de = ef - eh[eh_i + 1 if eh_i + 1 < E_N else 0]
        if d - od >= PT_MM or od - d >= PT_MM:      # 5mm마다 바퀴축 위치를 더하고, 선이 가까이 보이면 선 중심 점을 기록
            ps = hh_old * kr
            c = cos(ps)
            sn = sin(ps)
            ox += (d - od) * c
            oy += (d - od) * sn
            od = d
            if see and not cross and lost_d < 0 and -15 < e < 15:
                PT[pt_i] = (ox + ML_FWD * c + e * sn, oy + ML_FWD * sn - e * c, d, ps)
                pt_i = pt_i + 1 if pt_i + 1 < PT_N else 0

        # ---- 자동 정지 (연습용) ---- #
        if AUTO_STOP:
            if not see and nL > W_NORM and nR > W_NORM:
                if t_allw < 0:
                    t_allw = now
            else:
                t_allw = -1
            if cross and nL < 51 and nR < 51:
                if t_alld < 0:
                    t_alld = now
            else:
                t_alld = -1
            if not see and 30 < nL < W_NORM and 30 < nR < W_NORM:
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

        if cn_keep is not None and lost_d < 0 and d - cn_retry >= CN_RETRY:
            dir_rad = cn_keep[0]                    # 다시 본 선이 안 끝나고 이어짐: 코너가 아니었음 (가는 선에서 깜빡인 것) → 옛 방향으로
            cn_d = cn_keep[1]
            cn_keep = None
            cn_retry = -10000.0
            note(d, "코너 취소 (선이 이어짐)")
        # ---- 놓쳤을 때 돌 쪽 기억 ---- #
        x = -1 if (nL < BLACK and nR >= BLACK) else (1 if (nR < BLACK and nL >= BLACK) else 0)
        if x == 0 and nL < BLACK and nR < BLACK and d - av_d < AV_HOLD_MM:
            x = 1 if sin(hh_old * kr - dir_rad) > 0 else -1   # 장애물 뒤 몸이 비스듬한 채 둘 다 검정: 앞선 쪽 센서가 코너, 뒤처진 쪽은 지나온 선
        if x != 0 and x != bs:
            # 바깥 센서가 새로 검은색: 코너 뒤 몸이 아직 비스듬하면 따라가던 선을 그대로 볼 수 있음 → 그 선과 떨어진 거리로 가름 (가로선일 때만 코너 증거)
            bq = 1.0
            tr = False
            if d - cn_d < CN_MM:
                ps = hh_old * kr
                a = ps - line_base(d, dir_rad, ps, cn_d)
                bq = cos(a)
                bq = -bq if bq < 0 else bq
                # 장애물 뒤 몸이 틀어져 이 센서가 뒤처짐 → 지나온 선을 본 것 (보통 코너 뒤에는 뒤처진 센서가 방금 건넌 다음 코너의 선을 봄 — 실기 ㄷ자)
                # 또는 몸이 틀어져 따라가던 선이 이 센서 쪽으로 빠져나가는 중 → 같은 선을 본 것 (점선 구간의 가짜 코너)
                # (장애물 뒤에는 뒤의 경우를 안 봄: 몸이 비스듬한 채 다음 코너를 바로 만나므로 코너 증거까지 막음)
                if d - av_d < AV_HOLD_MM:
                    tr = sin(a) * x < -SKEW_SIN
                else:
                    tr = d - cn_d < SAME_MM and sin(a) * x > SKEW_SIN
            # 처음 검어진 순간으로 판단: 선에서 충분히 떨어져 있거나, 선 위치가 방금 그쪽으로 튀었으면(가로선을 함께 봄) 가로선
            pass_ok = lost_d < 0 and not tr
            bar = lost_d < 0 and not tr and (side_gap(x, e, bq) >= (AV_SIDE_NEAR if d - av_d < AV_HOLD_MM else SIDE_NEAR)
                                             or (bq > 0.9 and (e - eh[eh_i + 1 if eh_i + 1 < E_N else 0]) * x >= BAR_JUMP))
        bs = x
        if bs != 0:
            mem = bs
            if pass_ok:
                pass_d = d
                pass_s = bs
            if bar:
                side_s = bs
                side_d = d
                side_t = now
        elif see and not cross:
            if e < -E_SIDE:
                mem = -1                            # 선이 왼쪽 끝으로 가는 중
            elif e > E_SIDE:
                mem = 1
            elif -E_SIDE / 2 < e < E_SIDE / 2:
                edge_d = d
        if corner_side != 0 and (nL if corner_side < 0 else nR) >= DARK:
            corner_side = 0
        if mk_side != 0:
            mem = mk_side                           # 표시를 본 뒤 선을 놓치면 표시 쪽으로

        # ---- 갈림 표시 읽기: 바깥 센서 하나만 짧게 어둡고, 그동안·그 뒤에도 선이 가운데 근처 ---- #
        tgt = mk_side * MARK_BIAS if mk_go else 0.0   # 비켜 선 만큼 (+ = 오른쪽으로 비켜 섬 → 선은 왼쪽)
        onl = see and not cross and lost_d < 0 and not br_on
        nearc = onl and -MARK_E < e + tgt < MARK_E
        one = -1 if (nL < DARK and nR >= DARK) else (1 if (nR < DARK and nL >= DARK) else 0)
        if wait_side != 0:
            if not onl or e * wait_side >= MARK_E or ((nR if wait_side < 0 else nL) < BLACK and e * wait_side > -MARK_SAME):
                note(d, "표시 버림: " + side_name(wait_side) + ", 뒤에 " + ("선 없음" if not onl else ("맞은편 검정" if (nR if wait_side < 0 else nL) < BLACK else "선 치우침")) + " e" + str(int(e)))
                wait_side = 0
            elif d - wait_d >= MARK_WAIT:
                mk_side = wait_side
                mk_go = True
                mk_d = d
                mk_h = h
                wait_side = 0
                note(d, "표시 읽음: " + side_name(mk_side))
        if one != run_side:
            if run_side != 0:
                run_len = d - run_d
            if run_side != 0 and run_black and MARK_MIN <= d - run_d <= MARK_MAX:
                if run_ok and run_c:
                    wait_side = run_side
                    wait_d = d
                else:
                    note(d, "표시 버림: " + side_name(run_side) + " " + str(int(d - run_d)) + "mm")
            run_side = one
            run_d = d
            run_h = h
            run_ok = nearc and one * mk_side >= 0 and not (one == -br_s and d - br_d < BRANCH_AFTER)   # 표시를 본 뒤·갈래로 돈 뒤 반대쪽 검은색은 버린 갈래
            run_black = False
            run_c = False
            if run_ok and one != 0:
                x = (hh_old - h_slow) * kr          # 몸이 펴지는 중이면 몸과 약 15cm 평균 방향이 벌어짐 (선과 틀어진 각의 약 0.86배). 코너 방향 기억과 달리 코너 판정 없이 지나간 꺾임에서도 맞음
                if x > MARK_SKEW or x < -MARK_SKEW:
                    run_ok = False                  # 몸이 틀어져 바깥 센서가 따라가던 선을 볼 수 있음
        elif one != 0:
            if (nL if one < 0 else nR) < BLACK_MK:
                run_black = True
                if e * one < MARK_CLEAN:
                    run_c = True
            yd = (h - run_h) * YAW_K // 1000
            if not nearc or yd > MARK_YAW or yd < -MARK_YAW:
                run_ok = False
        # 표시 쪽 갈래에 들어섰거나 너무 오래 → 끝
        if mk_side != 0 and not br_on:
            yd = -(h - mk_h) * mk_side * YAW_K // 1000
            if d - mk_d >= MARK_MM or (lost_d < 0 and yd > MARK_DONE):
                note(d, "표시 끝")
                mk_side = 0
                mk_go = False
        # 표시 쪽 바깥 센서가 갈래를 봄 → 그쪽으로 돈다
        if mk_go and not br_on and d - mk_d > MARK_GO and (nL if mk_side < 0 else nR) < BLACK_MK and (not see or cross or e * mk_side < (MARK_SAME_R if mk_side > 0 else MARK_SAME)):
            note(d, "갈래가 왔다: " + side_name(mk_side) + "으로 돈다")
            br_on = True
            br_s = mk_side
            br_h = h
            mk_go = False
            vl_on = False
        # 속도 제한 표시
        if not nearc or (nL >= BLACK and nR >= BLACK):
            zone_d = d
        elif d - zone_d >= ZONE_MM and not zone:
            zone = True
            note(d, "속도 제한 읽음")

        # ---- 조향 ---- #
        st = 0                                      # 블랙박스 상태 비트
        if br_on:
            yd = -(h - br_h) * mk_side * YAW_K // 1000   # 표시 쪽으로 돈 각도 (엔코더: 조향을 멈춰도 몸은 약 70ms 더 도니까 일찍 끝냄)
            # 표시 쪽 바깥 센서가 아직 갈래 위면 계속 돎: 그 센서가 벗어나야 갈래가 Maker Line 안으로 들어온 것 (실기: 10°에서 끝내면 지나온 곧은 선을 다시 잡음)
            x = -(hh_old - br_h) * mk_side * YAW_K // 1000   # 몸이 실제로 돈 각도 (바퀴보다 약 70ms 늦음)
            if yd >= BRANCH_MAX or (x >= BRANCH_DEG and see and not cross and (nL if mk_side < 0 else nR) >= DARK and e * mk_side > -BRANCH_E):
                br_on = False                       # 갈래를 찾음 (또는 못 찾음)
                br_d = d
                lost_d = -1.0
                ef = e
                for i in range(E_N):
                    eh[i] = ef
                note(d, "갈래 " + str(yd) + "° 돌고 따라감")
        if br_on:
            steer = mk_side * BRANCH_ST
            st = 4 | 8
        elif see:
            if lost_d >= 0:                         # 다시 찾음: 미분이 튀지 않게
                ei = 0.0
                t_ei = now
                note(d, "선 찾음 (" + str(lmode) + ")" + e_txt(e, hh_old * kr))
                found_d = d
                br_strict = False
                short_ok = (lmode == 1 or (lmode == 3 and was_gap)) and d - lost_d >= SHORT_GAP and -SHORT_Y < vl_ye - e < SHORT_Y and cos(hh_old * kr - vl_a) > VL_SEEN_COS
                if lmode == 2 and cn_old is not None and d - lost_d < CN_CANCEL_MM:
                    x = hh_old * kr - cn_old[2]
                    if -CN_CANCEL < x < CN_CANCEL:
                        if e * cn_old[3] >= CN_SAME:
                            dir_rad = cn_old[0]     # 몸이 거의 안 돌았는데 코너 쪽에 선이 보임: 코너가 아니라 같은 선 → 옛 방향으로 (남겨 두면 다음 코너 방향이 90° 틀림)
                            cn_d = cn_old[1]
                            note(d, "코너 취소")
                        elif e * cn_old[3] > -CN_SAME:
                            cn_retry = d            # 가운데에 보임: 지나온 선을 다시 본 것 → 코너는 그대로, 곧 또 없어지면 같은 코너 (실기 ㄷ자 끝: 취소하면 곧게 가 버림)
                            cn_rs = cn_old[3]
                            cn_keep = cn_old
                            note(d, "지나온 선")
                cn_old = None
                vl_on = False
                ef = e
                for i in range(E_N):
                    eh[i] = ef
                de = 0.0
                lost_d = -1.0
                if shown != 1:
                    ev3.light.on(Color.GREEN)
                    shown = 1
            if cross:
                steer = 0                           # 교차: 곧게
                st = 1 | 64
            else:
                dd = KD * de
                dd = -D_MAX if dd < -D_MAX else (D_MAX if dd > D_MAX else dd)
                g = (KG * yr) // 1000               # 회전 감쇠 (왼쪽으로 돌고 있으면 + = 오른쪽)
                g = -G_CLAMP if g < -G_CLAMP else (G_CLAMP if g > G_CLAMP else g)
                pred = (h - hh_old) * kr * ML_FWD * PRED_K  # 바퀴는 이미 돌았는데 몸이 아직 안 돈 만큼 곧 움직일 선 위치
                ei += KI * (ef + tgt) * (now - t_ei) / 1000.0
                ei = -EI_MAX if ei < -EI_MAX else (EI_MAX if ei > EI_MAX else ei)
                t_ei = now
                x = ef + tgt + pred
                if x > 10.0:
                    x = KP * 10.0 + KP2 * (x - 10.0)
                elif x < -10.0:
                    x = -KP * 10.0 + KP2 * (x + 10.0)
                else:
                    x = KP * x
                steer = x + dd + g + ei
                if steer > DEAD_RAMP:               # 바닥 끌림 문턱 보정
                    steer += ST_DEAD
                elif steer < -DEAD_RAMP:
                    steer -= ST_DEAD
                else:
                    steer = steer * (DEAD_RAMP + ST_DEAD) / DEAD_RAMP
                steer = int(steer)
                h_avg += (h - h_avg) // 24          # 선을 따라가는 동안의 평균 방향
                f = (d - d_prev) / 150
                h_slow += (h - h_slow) * (f if f < 1 else 1)   # 약 15cm 평균 (장애물 비켜 갈 때 라인 방향)
                HS[0] = h_slow * kr
                st = 1
        else:
            # 선 없음
            if lost_d < 0:
                lost_d = d
                vl_on = False
                ef = eh[eh_i + 1 if eh_i + 1 < E_N else 0]   # 놓치는 순간 전압이 중간값을 약 5ms 거침(4540 → 1780 → 520): 약 20ms 전 값을 씀 (실기: 오른쪽으로 빠져도 e가 음수로 나옴)
                ps = hh_old * kr
                c = cos(ps)
                sn = sin(ps)
                rx = ox + (d - od) * c + ML_FWD * c
                ry = oy + (d - od) * sn + ML_FWD * sn
                a = line_base(d, dir_rad, ps, cn_d)  # 지금 따라가던 선의 방향
                bq = cos(ps - a)
                bq = -bq if bq < 0 else bq
                out = ef < -E_SIDE or ef > E_SIDE   # 선이 끝 쪽으로 빠져나감
                x = d - cn_retry < CN_RETRY
                cn_retry = -10000.0
                cn_keep = None
                if x:
                    side_s = cn_rs                  # 지나온 선이 또 끝남 → 아래에서 같은 코너로 (방향은 이미 돌렸으니 또 돌리지 않음)
                    side_d = d
                    side_t = now
                    a = dir_rad + cn_rs * 1.5708
                if d - br_d < BRANCH_AFTER:
                    if one == -br_s:
                        one = 0                     # 갈래로 돈 직후 반대쪽 검은색은 지나온 곧은 선
                    if side_s == -br_s:
                        side_d = -10000.0
                    if pass_s == -br_s:
                        pass_d = -10000.0
                if mk_go and d - mk_d < MARK_SOON:
                    side_s = mk_side                # 표시를 읽자마자 선이 없어짐 → 코너 (아래에서 코너로 처리)
                    side_d = d
                    side_t = now
                    mk_side = 0
                    mk_go = False
                if mk_side != 0 and not mk_go and ef * mk_side < -E_SIDE_L:
                    mk_side = 0                     # 갈래로 돌다 지나쳐 선이 반대쪽으로 빠져나감: 표시 쪽으로 돌면 멀어짐 → 표시는 끝, 보통 놓침으로
                    note(d, "표시 끝 (지나침)")
                if br_wrong:
                    br_wrong = False
                    br_strict = True
                    mk_side = br_s                  # 표시 쪽으로 다시 돈다 (반대쪽에 보이는 선은 안 받음)
                    mk_go = False
                    mk_d = d
                    mem = br_s
                    lmode = 3
                    note(d, "갈래 잘못 듦: " + side_name(br_s) + "으로 돈다" + e_txt(ef, ps))
                elif short_ok and d - found_d < SHORT_MM and mk_side == 0:
                    lmode = 1                       # 점선 한 토막: 코너가 아님 → 같은 연장선을 이어 감
                    vl_x = rx + ef * sn
                    vl_y = ry - ef * c
                    vl_on = True
                    vl_hold = False
                    vl_mm = GAP_MM
                    side_d = -10000.0
                    pass_d = -10000.0
                    note(d, "점선" + e_txt(ef, ps))
                elif mk_go:
                    lmode = 1                       # 표시를 읽고 갈래를 기다리는 중: 제자리에서 돌지 않고 곧게 가며 표시 쪽 바깥 센서로 갈래를 찾음 (규정: 갈림점은 표시 100mm 이상 뒤)
                    vl_x = rx + ef * sn
                    vl_y = ry - ef * c
                    dir_rad = a
                    vl_a = a
                    vl_on = True
                    vl_mm = GAP_MM
                    vl_hold = False
                    note(d, "표시 뒤 선을 놓침: 곧게" + e_txt(ef, ps))
                elif mk_side != 0:
                    lmode = 3                       # 갈래에 들어선 뒤 → 표시 쪽으로 돈다
                    note(d, "표시 쪽으로 돈다: " + side_name(mem))
                elif (d - side_d <= GAP_SIDE_MM and now - side_t <= SIDE_MS and (bs != 0 or run_len <= PASS_MAX)) or (one == 0 and d - pass_d <= GAP_SIDE_MM and pass_s != corner_side and ef * pass_s > -E_SIDE and run_len <= PASS_MAX) or (one != 0 and one != corner_side and side_gap(one, ef, bq) >= SIDE_LOST and sin(ps - a) * one <= SKEW_SIN):
                    # 바깥 센서가 방금 꺾인 선을 봤거나, 선이 사라지는 순간 바깥 센서 하나가 어두움 → 코너: 새 선(지금 라인 방향 ± 90°)을 따라감
                    # (몸이 틀어져 따라가던 선이 그쪽으로 빠져나가는 중이면 그 센서는 같은 선을 보는 것이라 코너가 아님: sin × 쪽 > SKEW_SIN)
                    lmode = 2
                    mem = side_s if (d - side_d <= GAP_SIDE_MM and now - side_t <= SIDE_MS and (bs != 0 or run_len <= PASS_MAX)) else (one if one != 0 else pass_s)
                    vl_x = rx - cos(a) * VL_BACK
                    vl_y = ry - sin(a) * VL_BACK
                    was_gap = False
                    cn_old = (dir_rad, cn_d, ps, mem)
                    dir_rad = a - mem * 1.5708
                    cn_d = d
                    side_d = -10000.0               # 이 코너의 증거는 썼음 (제자리에서 돌면 거리가 안 늘어 다음 놓침까지 남음)
                    pass_d = -10000.0
                    corner_side = mem
                    bar = False
                    vl_a = dir_rad
                    vl_on = True
                    vl_mm = VL_MM
                    vl_hold = d - av_d < AV_HOLD_MM
                    av_d = -10000.0                 # 비켜 간 뒤 첫 코너만
                    note(d, "코너: " + side_name(mem) + e_txt(ef, ps))
                elif out and d - cn_d >= CN_MM:
                    lmode = 0                       # 선이 끝 쪽으로 빠져나감 → 그쪽으로 돌아옴
                    mem = -1 if ef < 0 else 1
                    note(d, "빠져나감: " + side_name(mem) + e_txt(ef, ps))
                else:
                    vl_x = rx + ef * sn
                    vl_y = ry - ef * c
                    vl_on = True
                    vl_hold = False
                    if out or ef < -E_SIDE_L:
                        mem = -1 if ef < 0 else 1   # 곧게 가도 못 찾으면 돌 쪽 (왼쪽 끝은 실기에서 약 −8mm에서 끊김)
                    x = sin(ps - a)                 # + = 몸이 그 선보다 왼쪽을 봄 → 그 선은 오른쪽(e > 0)에 있어야 함
                    if out and x * mem < -NEW_SIN:
                        # 코너 뒤 몸이 많이 비스듬한데 선이 '반대쪽' 끝으로 빠져나감: 지금 선을 따라가면 나올 수 없는 쪽 → 짧은 구간 뒤 다음 코너의 선을 건넌 것 (ㄷ자)
                        lmode = 2
                        dir_rad = a - mem * 1.5708
                        cn_d = d
                        side_d = -10000.0
                        corner_side = mem
                        bar = False
                        vl_a = dir_rad
                        vl_mm = VL_MM
                        note(d, "다음 코너: " + side_name(mem) + e_txt(ef, ps))
                    else:
                        lmode = 1                   # 가운데에서 갑자기 없어짐 → 끊긴 선: 지난 선의 연장선을 따라감
                        was_gap = True
                        dir_rad = a
                        vl_a = a
                        if out or ef < -E_SIDE_L:
                            vl_mm = GAP_EDGE        # 끝으로 빠져나갔으면 선은 바로 옆 → 조금만 가 보고 그쪽으로 돈다
                        elif d - cn_d < CN_MM:
                            vl_mm = GAP_NEAR        # 코너 바로 뒤에는 방향을 아직 믿기 어려움 → 눈감고 오래 가지 않음
                        else:
                            vl_mm = GAP_MM
                        note(d, "끊긴 선" + e_txt(ef, ps))
                if vl_on:
                    vl_c = cos(vl_a)
                    vl_s = sin(vl_a)
                    vl_t = now
            if vl_on:
                ps = hh_old * kr
                c = cos(ps)
                sn = sin(ps)
                rx = ox + (d - od) * c + ML_FWD * c - vl_x
                ry = oy + (d - od) * sn + ML_FWD * sn - vl_y
                if run_side != 0 and d - run_d >= VL_SEEN and d - vl_sh >= VL_SEEN and (nL if run_side < 0 else nR) < BLACK and cos(ps - vl_a) > VL_SEEN_COS:
                    # 바깥 센서가 VL_SEEN mm 넘게 검은색 = 선이 그 밑 (Maker Line 범위 밖: 왼쪽은 약 −17mm부터 안 보임) → 보이지 않는 선을 그 자리로 옮김
                    vl_x += rx + (SENSOR_FWD - ML_FWD) * c + run_side * SIDE_MM * sn
                    vl_y += ry + (SENSOR_FWD - ML_FWD) * sn - run_side * SIDE_MM * c
                    rx = -(SENSOR_FWD - ML_FWD) * c - run_side * SIDE_MM * sn
                    ry = -(SENSOR_FWD - ML_FWD) * sn + run_side * SIDE_MM * c
                    vl_sh = d
                    if vl_mm < d - lost_d + GAP_NEAR:
                        vl_mm = d - lost_d + GAP_NEAR   # 선을 봤으니 여기서 다시 찾음 (실기 점선: 첫 토막을 바깥 센서로 보고도 150mm에서 끝나 제자리 회전)
                    note(d, "바깥 센서로 선 위치 고침: " + side_name(run_side))
                y = ry * vl_c - rx * vl_s           # 센서 줄이 그 선에서 왼쪽으로 떨어진 거리
                vl_ye = y
                q = VL_K * y
                q = -VL_KMAX if q < -VL_KMAX else (VL_KMAX if q > VL_KMAX else q)
                if d - lost_d >= vl_mm or now - vl_t >= VL_MS:
                    vl_on = False
                    lmode = 3
                    note(d, "보이지 않는 선 끝: " + side_name(mem) + "으로 돈다" + e_txt(ef, ps))
            if vl_on:
                # 센서 줄이 그 선 방향으로 VL_SPEED, 선 쪽으로 q로 움직이게 하는 바퀴축 속도·회전 (앞서 간 점 제어)
                ph = ps - vl_a
                cp = cos(ph)
                sp = sin(ph)
                st = 4 | 128
                x = VL_SPEED * cp - q * sp
                steer = int(vdrive(x if x > 0 else 0, (-VL_SPEED * sp - q * cp) / ML_FWD))   # 뒤로는 안 감: 지나온 선을 다시 잡아 앞뒤로 왔다 갔다 함 (실기 ㄷ자 끝·S자). 돌기만 해도 센서 줄은 뒤로 옴
                steer = -100 if steer < -100 else (100 if steer > 100 else steer)
            elif lmode == 0 and d - lost_d < DRIFT_MM:
                steer = DRIFT_ST + int(DRIFT_K * (d - lost_d))
                if steer > ST_BANK:
                    steer = ST_BANK
                steer *= mem
                st = 4
            else:
                if srch_d != lost_d:
                    srch_d = lost_d                 # 제자리 회전으로 찾기 시작
                    srch_h = h
                    srch_n = 0
                    srch_side = mem
                mem = srch_side
                yd = -(h - srch_h) * srch_side * YAW_K // 1000
                if yd > SEARCH_DEG:
                    srch_side = -srch_side
                    mem = srch_side                 # 이만큼 돌아도 없음 → 반대쪽으로 (왔던 선으로 되돌아가지 않게)
                    mk_side = 0                     # 표시는 버림 (남겨 두면 다음 루프에 표시 쪽으로 되돌아가 바로 또 바꿈)
                    mk_go = False
                    srch_n += 1
                    note(d, "찾기: " + side_name(mem) + "으로")
                    if AUTO_STOP and STOP_ON_LOST and srch_n >= 2:
                        for m in LM + RM:           # 양쪽을 다 돌아 봐도 없음
                            m.brake()
                        print("선을 잃어 멈춤", now)
                        raise SystemExit
                steer = mem * ST_BANK
                st = 4 | 8
                if shown != 2:
                    ev3.light.on(Color.YELLOW)
                    shown = 2
        if mem > 0:
            st |= 16 | 32
        if mk_side != 0:
            st |= 2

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
        if br_on and power > BRANCH_POWER:
            power = BRANCH_POWER

        if now - t_log >= LOG_MS:                   # 블랙박스 기록
            gap = now - t_log
            t_log = now
            j = li % LOG_N * 8
            LOG[j] = rL if rL < 255 else 255
            LOG[j + 1] = rR if rR < 255 else 255
            x = v // 20
            LOG[j + 2] = x if x < 255 else 255
            x = steer + 128
            LOG[j + 3] = 0 if x < 0 else (255 if x > 255 else x)
            LOG[j + 4] = power if 0 <= power <= 255 else 0
            LOG[j + 5] = st
            x = yr // 8 + 128
            LOG[j + 6] = 0 if x < 0 else (255 if x > 255 else x)
            LOG[j + 7] = gap if gap < 255 else 255
            if li < LOG0_N:
                for q in range(8):                  # 처음 약 9초는 따로 남김
                    LOG0[li * 8 + q] = LOG[j + q]
            li += 1
            STAT[1] = li
        if now - t_us >= US_MS and d > av_until and (near >= 0 or (lost_d < 0 and yema < US_YAW * 16)):
            # 장애물: 선을 보며 거의 곧게 갈 때만 봄. 3번 연달아 보면 천천히 다가감 → 멈추고 기록한 선 위치로 라인 방향을 맞춘 뒤 비켜 감
            t_us = now
            dus = ul.distance()
            if 30 < dus < US_MM:                    # 0(너무 가까움·오류)과 2550(아무것도 없음)은 무시
                n_us += 1
                if near < 0 and n_us >= 3:
                    near = d
                    note(d, "장애물: 다가감 " + str(dus) + "mm")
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
                    h0 = h_slow                     # 라인 방향 (선 위치 점으로 모르면 약 15cm 평균 방향)
                    y0 = None
                    r = line_ahead(d, ps)
                    if r is not None:
                        a = r[0]
                        h0 = int(a / kr)
                        if r[1] is not None:        # 바퀴축이 라인 중심에서 왼쪽으로
                            y0 = -(ox - r[2]) * sin(a) + (oy - r[3]) * cos(a)
                    if seen:
                        note(d, "장애물 피함")
                        AVL.append([now, int(d), dsum // seen, -1 if r is None else (-2 if r[1] is None else int(r[1] * 10))])
                        avoid(look, dsum // seen, h0, y0)
                        cn_d = av_d = (encL.angle() + encR.angle()) * MM_PER_DEG / 2     # 몸이 아직 비스듬함 — 코너 뒤와 같음
                        hh_old = encR.angle() - encL.angle()
                        for i in range(HH_N):
                            hh[i] = hh_old
                        av_until = cn_d + US_AFTER  # 같은 장애물을 다시 보지 않게
                        prev_steer = 0
                        lost_d = -1.0
                        mem = -AV_SIDE              # 라인은 비켜 간 반대쪽 → 놓치면 그쪽으로
                        vl_on = False
                        dir_rad = h0 * kr
                        h_slow = h_avg = h0
                        e = ef = 0.0
                        for i in range(E_N):
                            eh[i] = 0.0
                        bs = 0
                        bar = False
                        side_d = -10000.0
                        side_s = 0
                        corner_side = 0
                        mk_side = 0
                        mk_go = False
                        br_on = False
                        wait_side = 0
                        run_side = 0
                        for i in range(PT_N):
                            PT[i] = (0.0, 0.0, -1e9, 0.0)
                    near = -1.0
                    n_us = 0
                    d = od = (encL.angle() + encR.angle()) * MM_PER_DEG / 2
                    zone_d = d
                    t_us = sw.time()
                    continue
            else:
                n_us = 0
                if near >= 0 and d - near > 300:
                    near = -1.0                     # 다가가는 중에 사라짐 (잘못 봤음) → 보통 따라가기
        if DBG is not None:
            DBG.append((now, d, e, nL, nR, steer, mem, lost_d, lmode, mk_side, yema, see, cross, br_on))
        if not (vl_on and lost_d >= 0):
            steering_dc(steer, power)


# =============================== 메인 =============================== #
def line_trace(VALUE, YAW_ENC_K, POWER, KP, KD, KG, ST_BANK, AUTO_STOP, BB_PRINT):
    # 주행 → 멈추면(정지 버튼·AUTO_STOP·오류) 모터 세우고 기록 출력
    global YAW_K
    YAW_K = YAW_ENC_K
    wait(200)                   # 켜진 직후 센서 값이 자리 잡을 때까지
    t_run = StopWatch()
    err = False
    try:
        run(VALUE, POWER, KP, KD, KG, ST_BANK, AUTO_STOP)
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
        print("STAT,rule,steps,%d,ms,%d,mm,%d,yawk,%d" % (STAT[0], t_run.time(), mm, YAW_K))
        if BB_PRINT:
            if not err:
                show("LOG...")                      # 화면 LOG... = 기록 출력 중 = 아직 실행 중
            print("--- 기록: 시간(초) 거리(mm) 판단")
            for i in range(len(NOTES)):
                print("%6.2f %6d  %s" % (NOTES[i][0] / 1000, NOTES[i][1], NOTES[i][2]))
                if i % 20 == 19:
                    wait(10)                        # 출력이 밀려 잘리지 않게
            n = STAT[1]                             # 블랙박스: 정지 직전 5초 (sim/bb_parse.py로 해석)
            m = n if n < LOG_N else LOG_N
            val = RUN_VAL[0] or VALUE
            print("BB,%d,%d,8,%d,%d,%d,%d,255,0,new,edge,ml" % (LOG_MS, m, val[0], val[1], val[2], val[3]))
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
            if n > LOG_N:                           # 처음 약 9초 (과거 → 최신, 'BD0' 줄)
                print("BB0,%d,%d" % (LOG_MS, min(n, LOG0_N)))
                s = ""
                for k in range(min(n, LOG0_N)):
                    for q in range(8):
                        b = LOG0[k * 8 + q]
                        s += hx[b >> 4] + hx[b & 15]
                    if len(s) >= 192:
                        print("BD0," + s)
                        s = ""
                        wait(30)
                if s:
                    print("BD0," + s)
            for i in range(len(AVL)):               # 장애물 피하기 기록 (AV_LBL)
                print("AV%d" % (i + 1), " ".join(AV_LBL[j] + "=" + str(AVL[i][j]) for j in range(min(len(AVL[i]), len(AV_LBL)))))
            wait(200)
            if not err:
                show("DONE")


# ===================== ★ 맨 아래 한 줄만 바꾸세요 ★ ===================== #
#  VALUE        바깥 센서 빛값 [왼쪽 흰, 왼쪽 검, 오른쪽 흰, 오른쪽 검] — 출발 스윕이 다시 재므로 보통 그대로
#  YAW_ENC_K    모터 각도 → 몸 회전 환산 = 1000 × 바퀴 지름 ÷ (2 × 윤거 × turn_k). 이 로봇(81.6mm, 176mm, 실측 turn_k 1.09) = 213. 출발 스윕이 다시 잼
#  POWER        속도 (0~100)
#  KP           선이 가운데에서 1mm 비켜 있을 때 조향. 코너 뒤 가운데로 늦게 오면 ↑, 1초에 2~3번 크게 흔들리면 ↓
#  KD           선 위치가 20ms에 1mm 변할 때 조향. Maker Line 전압이 계단이라 크면 조향이 튐
#  KG           회전 감쇠: 돌고 있는 반대쪽으로 조금 조향 (출렁이면 ↑, 코너에서 덜 돌면 ↓)
#  ST_BANK      코너·놓침에서 제자리 회전 세기 (100 = 안쪽 바퀴 거꾸로)
#  AUTO_STOP    연습 = True (선을 오래 잃으면 스스로 멈춤) / 대회 = False
#  BB_PRINT     멈출 때 기록 출력. False면 멈추자마자 바로 끝남
line_trace(VALUE=[27, 4, 27, 3], YAW_ENC_K=213, POWER=50, KP=2.5, KD=1.0, KG=0, ST_BANK=85, AUTO_STOP=True, BB_PRINT=True)
