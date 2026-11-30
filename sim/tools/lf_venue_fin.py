# 완성판(SPIKE v6s / EV3 v6s)의 상수를 바꿔 가며 경기장 트랙에서 평가
import sys, os, re, json, multiprocessing as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import venue as V
ROOT = V.ROOT
LINE = ("KP", "KP2", "KG", "ST_BANK", "ST_BANK_STR", "RA_YAW", "BRK_MS")
GEAR = ("KG2", "G_CLAMP", "CURVE_YAW", "STR_YAW", "MAX_STEER_DELTA")
ADV = ("CURVE_TAU_MS", "ALPHA", "W_NORM", "BLACK_MID", "KFF", "W_OFF", "SIDE_ERR", "GAP_MS", "AHEAD_HOLD_MS", "CF_GAIN", "SIDE_SEE", "DFLOOR", "RA_KQ", "BR_ST", "BR_DARK", "BRK_OUT", "BRK_STR_MS")


def parse(path, kind):
    s = open(os.path.join(ROOT, path), encoding="utf-8").read()
    d = {}
    last = s.strip().splitlines()[-1]
    for k in LINE:
        d[k] = float(re.search(r"\b%s=([-\d.]+)" % k, last).group(1))
    if kind == "spike":
        m = re.search(r"\n            2: \(([^)]*)\)\}", s)
        for k, v in zip(GEAR, m.group(1).split(",")):
            d[k] = float(v)
        for k in ADV:
            d[k] = float(re.search(r"\n%s = const\((-?[\d.]+)\)" % k, s).group(1))
    else:
        for k in GEAR + ADV:
            d[k] = float(re.search(r"\n%s = (-?[\d.]+) " % k, s).group(1))
    return s, d


def fmt(v):
    return ("%g" % v) if abs(v - round(v)) > 1e-9 else str(int(round(v)))


def subs(kind, base, p):
    q = dict(base, **p)
    out = []
    f = lambda q: "KP=%s, KP2=%s, KG=%s, ST_BANK=%s, ST_BANK_STR=%s, RA_YAW=%s, BRK_MS=%s" % tuple(fmt(q[k]) for k in LINE)
    if f(q) != f(base):
        out.append([f(base), f(q)])
    if kind == "spike":
        g = lambda q: "            2: (%s)}" % ", ".join(fmt(q[k]) for k in GEAR)
        if g(q) != g(base):
            out.append([g(base), g(q)])
        for k in ADV:
            if q[k] != base[k]:
                out.append(["\n%s = const(%s)" % (k, fmt(base[k])), "\n%s = const(%s)" % (k, fmt(q[k]))])
    else:
        for k in GEAR + ADV:
            if q[k] != base[k]:
                out.append(["\n%s = %s " % (k, fmt(base[k])), "\n%s = %s " % (k, fmt(q[k]))])
    return out


SP_PATH, EV_PATH = "dist/spike_final_2x_v6s_abc.py", "dist/ev3_final_v6s.py"
_, SP = parse(SP_PATH, "spike")
_, E3 = parse(EV_PATH, "ev3")


def case(kind, name, p, extra=None, path=None):
    if kind == "spike":
        return {"name": name, "kind": "fin", "path": path or SP_PATH, "robot": "sp2", "subs": V.VS + subs("spike", SP, p) + (extra or [])}
    return {"name": name, "kind": "fin", "path": path or EV_PATH, "robot": "ev3x2", "subs": V.VE + subs("ev3", E3, p) + (extra or [])}


if __name__ == "__main__":
    kind = sys.argv[1]
    spec = eval(open(sys.argv[2], encoding="utf-8").read())
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    k0 = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    tracks = tuple(sys.argv[5].split(",")) if len(sys.argv) > 5 else ("venue",)
    cases = [case(kind, nm, p) for nm, p in spec]
    for tr in tracks:
        print("트랙", tr, "| 판", k0, "~", k0 + n - 1)
        V.show(V.run(cases, list(range(k0, k0 + n)), tracks=(tr,)), cases)
