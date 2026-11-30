import sys
from lf_bbdec import parse, norm


def mode(s):
    if s & 8:
        return "ROT"          # 강제 회전
    if s & 1:
        return "VIS"          # 라인 보임 분기
    return "GAP"              # 놓친 직후(직전 조향 유지)


def segs(r):
    wL, bL, wR, bR, wF, bF = r["hdr"]
    recs = r["recs"]
    tot = sum(x[7] for x in recs)
    t = -tot
    out, cur = [], None
    for x in recs:
        t += x[7]
        m = mode(x[5])
        if m == "VIS":
            m += ("a" if x[5] & 2 else "-") + ("w" if x[5] & 4 else "-")
        if cur is None or cur["m"] != m:
            cur = {"m": m, "t0": t - x[7], "rows": []}
            out.append(cur)
        cur["rows"].append((t, x))
        cur["t1"] = t
    return out


def show(r, k, minms=0):
    wL, bL, wR, bR, wF, bF = r["hdr"]
    print("=" * 110)
    print("RUN", k, "VALUE>>2", r["hdr"])
    print("   t0     dur  n  mode  | steer avg(min..max) | yaw avg  dHead | L(min..max) R(min..max) C(min..max) | nL nR nF avg | side bank armed")
    for s in segs(r):
        rows = [x for _, x in s["rows"]]
        dur = s["t1"] - s["t0"]
        if dur < minms:
            continue
        st = [x[3] - 128 for x in rows]
        yw = [(x[6] - 128) * 8 for x in rows]
        dh = sum(y * x[7] / 1000 for y, x in zip(yw, rows))
        L = [x[0] for x in rows]; R = [x[1] for x in rows]; C = [x[2] for x in rows]
        nL = sum(norm(v, wL, bL) for v in L) / len(L)
        nR = sum(norm(v, wR, bR) for v in R) / len(R)
        nF = sum(norm(v, wF, bF) for v in C) / len(C)
        f = rows[-1][5]
        print("%7d %5d %3d %-5s | %4d (%4d..%4d) | %5d %6.0f | %2d..%2d  %2d..%2d  %2d..%2d | %3.0f %3.0f %3.0f | %s %s %s" % (
            s["t0"], dur, len(rows), s["m"], sum(st) / len(st), min(st), max(st), sum(yw) / len(yw), dh,
            min(L), max(L), min(R), max(R), min(C), max(C), nL, nR, nF,
            "R" if f & 16 else "L", "r" if f & 32 else "l", "!" if f & 64 else "-"))


if __name__ == "__main__":
    runs = parse(sys.argv[1])
    minms = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    only = [int(a) for a in sys.argv[3:]]
    for k, r in enumerate(runs, 1):
        if r["hdr"] and r["recs"] and (not only or k in only):
            bad = [i for i, x in enumerate(r["recs"]) if x[4] not in (0, 100) or not 2 <= x[7] <= 30]
            print("RUN", k, "기록", len(r["recs"]), "이상한 기록(옮겨 적기 확인용)", len(bad), bad[:10])
            show(r, k, minms)
