from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.iodevices import AnalogSensor
from pybricks.parameters import Port, Direction
from pybricks.tools import wait

# =============================================================
#  ev3_port_check: 프로그램이 화면에 START만 띄우고 멈출 때 어느 장치에서 멈추는지 찾음
#  바퀴는 안 돎. 그대로 실행하면 됨 (배선은 elf_best_ml과 같음)
#  화면과 콘솔에 'TRY 이름'을 찍고 연결함 → 멈추면 마지막 TRY가 범인
#  다 연결되면 배터리와 센서 값을 1초마다 5번 찍고 끝남
#  출력 전체를 그대로 붙여 주면 PC에서 봄
# =============================================================

ev3 = EV3Brick()


def say(*a):
    print(*a)
    try:
        ev3.screen.print(*a)
    except Exception:
        pass


say("BAT", ev3.battery.voltage(), "mV")
ITEMS = (
    ("A", Motor, Port.A, (Direction.COUNTERCLOCKWISE,)),
    ("B", Motor, Port.B, ()),
    ("C", Motor, Port.C, ()),
    ("D", Motor, Port.D, (Direction.COUNTERCLOCKWISE,)),
    ("S1", ColorSensor, Port.S1, ()),
    ("S3", ColorSensor, Port.S3, ()),
    ("S2", AnalogSensor, Port.S2, (True,)),
    ("S4", UltrasonicSensor, Port.S4, ()),
)
dev = {}
bad = []
for name, make, port, args in ITEMS:
    say("TRY", name)
    try:
        dev[name] = make(port, *args)
        print(name, "OK")
    except OSError as e:
        bad.append(name)
        say(name, "FAIL", e)
if bad:
    say("FAIL", " ".join(bad))
else:
    say("ALL OK")


def read(name, fn):
    if name not in dev:
        return "-"
    try:
        return fn(dev[name])
    except OSError as e:
        return "ERR" + str(e)


for _ in range(5):
    wait(1000)
    say("BAT", ev3.battery.voltage(),
        "L", read("S1", lambda d: d.reflection()),
        "R", read("S3", lambda d: d.reflection()))
    print("ML", read("S2", lambda d: d.voltage()), "mV  US", read("S4", lambda d: d.distance()), "mm",
          " 엔코더 A", read("A", lambda d: d.angle()), "C", read("C", lambda d: d.angle()))
say("DONE")
wait(3000)
