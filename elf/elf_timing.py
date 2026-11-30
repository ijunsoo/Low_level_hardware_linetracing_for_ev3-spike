from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Direction, Button
from pybricks.tools import wait, StopWatch

# =============================================================
#  elf_timing: Line Following Enhanced 로봇(elf_base.py와 같은 배선)의 실측 — 시뮬 보정용
#   [1] 호출 한 번에 걸리는 시간 (µs): 컬러센서 reflection · 모터 angle · speed · dc · 초음파 distance
#   [2] 빠른 판 루프 한 바퀴와 같은 읽기·쓰기를 반복할 때 초당 횟수
#   [3] 출발 반응: 가만히 있다가 dc 60으로 0.6초 → 바퀴 속도 기록 (가속 시정수 · 평지 속도)
#   [4] 회전 반응: 제자리에서 좌 +40 · 우 −40으로 0.5초 → 좌우 바퀴 속도 기록
#  사용: 흰 바닥, 앞으로 50cm 빈 곳에 놓고 실행 → 가운데 버튼을 누를 때마다 다음 단계
#        끝나면 출력 전체를 복사해서 보내기 (TIM·STEP·TURN 줄)
# =============================================================

ev3 = EV3Brick()
lmu = Motor(Port.A, Direction.COUNTERCLOCKWISE)
lmd = Motor(Port.B)
rmu = Motor(Port.C)
rmd = Motor(Port.D, Direction.COUNTERCLOCKWISE)
lc = ColorSensor(Port.S1)
cc = ColorSensor(Port.S2)
rc = ColorSensor(Port.S3)
ul = UltrasonicSensor(Port.S4)
N = 1000                # [1] 호출 반복 횟수


def button():
    print("# 가운데 버튼을 누르면 다음 단계")
    while Button.CENTER not in ev3.buttons.pressed():
        wait(10)
    while Button.CENTER in ev3.buttons.pressed():
        wait(10)
    wait(500)


def drive(l, r):
    lmu.dc(l)
    lmd.dc(l)
    rmu.dc(r)
    rmd.dc(r)


def cost(name, f, n=N):
    sw = StopWatch()
    for _ in range(n):
        f()
    us = sw.time() * 1000 // n
    print("TIM,%s,%d" % (name, us))


# [1] 호출 비용
button()
sw = StopWatch()
for _ in range(N):
    pass
print("TIM,empty_loop,%d" % (sw.time() * 1000 // N))
cost("reflection", lc.reflection)
cost("angle", lmu.angle)
cost("speed", lmu.speed)
cost("dc", lambda: lmu.dc(0))
cost("distance", ul.distance, 200)
cost("stopwatch", sw.time)

# [2] 빠른 판 루프와 같은 입출력 (센서 3 · 각도 2 · 속도 2 · dc 4)
sw = StopWatch()
n = 0
while sw.time() < 2000:
    a = (lc.reflection(), cc.reflection(), rc.reflection())
    b = (lmu.angle(), rmu.angle(), lmu.speed(), rmu.speed())
    drive(0, 0)
    n += 1
print("TIM,io_loops_per_s,%d" % (n * 1000 // sw.time()))

# [3] 출발 반응
button()
rows = []
sw = StopWatch()
drive(60, 60)
while sw.time() < 600:
    rows.append((sw.time(), lmu.speed(), rmu.speed()))
    wait(5)
drive(0, 0)
wait(300)
for t, l, r in rows:
    print("STEP,60,%d,%d,%d" % (t, l, r))

# [4] 회전 반응
button()
rows = []
sw = StopWatch()
drive(40, -40)
while sw.time() < 500:
    rows.append((sw.time(), lmu.speed(), rmu.speed()))
    wait(5)
drive(0, 0)
for t, l, r in rows:
    print("TURN,40,%d,%d,%d" % (t, l, r))
print("# 끝 — 출력 전체를 복사해서 보내기")
