import sys

W_NORM, BLACK_MID = 81, 51


def parse(path):
    runs, cur = [], None
    for ln in open(path, encoding="utf-8"):
        ln = ln.strip()
        if ln.startswith("출발 준비"):          # 판마다 한 번 찍히는 줄 (SPIKE·EV3 공통)
            cur = {"msgs": [], "recs": [], "hdr": None, "w": 8}
            runs.append(cur)
        if cur is None:
            continue
        if ln.startswith("BB,"):
            p = ln.split(",")
            cur["hdr"] = [int(x) for x in p[4:10]]
            cur["w"] = int(p[3])                 # 기록 한 줄의 바이트 수 (8, 모터 각도가 있는 파일은 12)
        elif ln.startswith("BBD,"):
            h = ln[4:]
            n = 2 * cur.get("w", 8)
            for i in range(0, len(h) - n + 1, n):
                cur["recs"].append(bytes.fromhex(h[i:i + n]))
        elif ln and not ln.startswith(("요축", "[", "]")):
            cur["msgs"].append(ln)
    for r in runs:
        r["recs"].reverse()          # 과거 → 최신
    return runs


def norm(x, w, b):
    return (min(max(x, b), w) - b) * 100 // (w - b)


def show(r, k, step):
    wL, bL, wR, bR, wF, bF = r["hdr"]
    print("=" * 100)
    print("RUN", k, "| VALUE>>2", r["hdr"], "| recs", len(r["recs"]))
    for m in r["msgs"]:
        if m.startswith(("센서", "자동", "AUTO", "STAT", "OSError")):
            print("   ", m)
    recs = r["recs"]
    tot = sum(x[7] for x in recs)
    t = -tot
    print("  t(ms)   L   R   C | nL  nR  nF | st  pw yaw  state  flags")
    prev = None
    for i, x in enumerate(recs):
        t += x[7]
        L, R, C, st, pw, s, yw = x[0], x[1], x[2], x[3] - 128, x[4], x[5], (x[6] - 128) * 8
        nL, nR, nF = norm(L, wL, bL), norm(R, wR, bR), norm(C, wF, bF)
        fl = ("V" if s & 1 else "-") + ("A" if s & 2 else "-") + ("W" if s & 4 else "-") + ("O" if s & 8 else "-") \
            + ("R" if s & 16 else "L") + ("r" if s & 32 else "l") + ("!" if s & 64 else "-")
        key = (s, st // 12)
        if i % step == 0 or key != prev or i == len(recs) - 1:
            print("%7d %3d %3d %3d |%3d %3d %3d |%4d %3d %4d  0x%02x  %s" % (t, L, R, C, nL, nR, nF, st, pw, yw, s, fl))
        prev = key
    for nm, j in (("L", 0), ("R", 1), ("C", 2)):
        v = [x[j] for x in recs]
        print("   %s byte min %d max %d" % (nm, min(v), max(v)))


if __name__ == "__main__":
    runs = parse(sys.argv[1])
    step = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    only = [int(a) for a in sys.argv[3:]]
    for k, r in enumerate(runs, 1):
        if r["hdr"] and r["recs"] and (not only or k in only):
            show(r, k, step)
