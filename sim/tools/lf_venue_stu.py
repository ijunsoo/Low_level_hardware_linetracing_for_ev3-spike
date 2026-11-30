# 학생용 기본 코드(main.py 값 4개)를 경기장 트랙에서: KP · DAMP · RECOVER 격자
import sys, os, json, itertools, multiprocessing as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import venue as V
ROOT = V.ROOT
LINES = {"SPEED": "SPEED = 60 ", "KP": "KP = 2.0 ", "DAMP": "DAMP = 0.15 ", "RECOVER": "RECOVER = 70 "}
DEF = dict(SPEED=60, KP=2.0, DAMP=0.15, RECOVER=70)
SPD, EVD = ROOT + "/student/spike", ROOT + "/student/ev3"


def subs(p):
    return [[LINES[k], "%s = %s " % (k, p[k])] for k in LINES if k in p and p[k] != DEF[k]]


def mk(name, robot, p):
    c = {"name": name, "kind": "stu", "path": "student/main.py", "robot": robot, "subs": subs(p)}
    if robot == "ev3x2":
        c["over"] = {"sensor_ports": ["S1", "S3", "S2"]}
    return c


def one(job):
    c = job[0]
    want = EVD if c["robot"] == "ev3x2" else SPD
    for d in (SPD, EVD):
        while d in sys.path:
            sys.path.remove(d)
    sys.path.insert(0, want)
    return V.one(job)


def run(cases, ks, tracks=("venue",), pool=None):
    jobs = [(c, tr, k, 30.0) for c in cases for tr in tracks for k in ks]
    own = pool is None
    pool = pool or mp.Pool(max(1, os.cpu_count() - 1))
    res = pool.map(one, jobs, chunksize=1)
    if own:
        pool.close()
    return {c["name"]: V.summarize([r for r in res if r["name"] == c["name"]]) for c in cases}


if __name__ == "__main__":
    robot = sys.argv[1]
    mode = sys.argv[2]
    n = int(sys.argv[3]); k0 = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    if mode == "grid":
        cases = [mk("KP%s D%s R%s" % (kp, d, rc), robot, dict(SPEED=100, KP=kp, DAMP=d, RECOVER=rc))
                 for kp, d, rc in itertools.product([0.8, 1.2, 1.6, 2.0, 2.6], [0.10, 0.15, 0.22], [70, 85, 100])]
    else:
        cases = [mk(nm, robot, p) for nm, p in eval(open(mode, encoding="utf-8").read())]
    tracks = tuple(sys.argv[5].split(",")) if len(sys.argv) > 5 else ("venue",)
    for tr in tracks:
        out = run(cases, list(range(k0, k0 + n)), tracks=(tr,))
        rows = sorted(cases, key=lambda c: out[c["name"]]["score"])
        print("트랙", tr, "로봇", robot, "| 판", k0, "~", k0 + n - 1)
        for c in rows[:14]:
            s = out[c["name"]]
            print("  %-22s 완주 %2d/%2d  중앙 %6.2f초  최소 %5.2f  점수 %6.2f  %s" % (c["name"], s["fin"], s["n"], s["med"], s["best"], s["score"], s["why"]), flush=True)
        json.dump({c["name"]: out[c["name"]] for c in cases}, open("stu_%s_%s.json" % (robot, tr), "w"), ensure_ascii=False)
