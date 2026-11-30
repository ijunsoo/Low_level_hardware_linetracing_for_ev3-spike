# 엔코더 고장을 넣고 EV3 파일을 시뮬에서 한 번 돌려 출력(ENC·※ 줄)을 봄:  python3 sim/tools/ev3_enc_fault.py <파일> <포트 A~D|-> <dead|inv|-> [트랙] [멈출 시각 ms]
#   dead = 그 모터 각도가 안 변함, inv = 거꾸로 셈. 2.5초 뒤 프로그램을 스스로 멈추게 해서 끝의 ENC·※·BAT 줄까지 봄
import sys, os, io, contextlib
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT + "/sim")
import core
import run_sim

path, port, mode = sys.argv[1], sys.argv[2], sys.argv[3]
track = sys.argv[4] if len(sys.argv) > 4 else "main"
_orig = core.Sim.motor_angle_phys


def patched(self, p):
    v = _orig(self, p)
    CNT[0] += 1
    if p == port:
        if mode == "dead":
            return 0.0
        if mode == "inv":
            return -v
    return v


core.Sim.motor_angle_phys = patched
STOP = sys.argv[5] if len(sys.argv) > 5 else "2500"
sys.argv = ["run_sim.py", path, "--profile", "ev3_3s_geo", "--track", track, "--no-plot", "--limit", "30",
            "--sub", "        if AUTO_STOP:\n=>        if now > " + STOP + ":\n            raise SystemExit\n        if AUTO_STOP:\n"]
CNT = [0]
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    try:
        run_sim.main()
    except SystemExit:
        pass
out = [ln for ln in buf.getvalue().splitlines() if not ln.startswith("BBD,")]
print("--- %s  port %s %s  track %s  (angle calls %d)" % (os.path.basename(path), port, mode, track, CNT[0]))
for ln in out[-12:]:
    print("   ", ln[:170])
