# 강제 회전 구간마다: 시작 뒤 경과 시간별 회전 속도(°/s)
import sys
from lf_bbdec import parse
for path in sys.argv[1:]:
    runs = parse(path)
    for k, r in enumerate(runs, 1):
        if not r["hdr"] or not r["recs"]:
            continue
        recs = r["recs"]
        i = 0
        while i < len(recs):
            if recs[i][5] & 8:
                j = i
                t = 0
                row = []
                while j < len(recs) and recs[j][5] & 8:
                    t += recs[j][7]
                    row.append((t, (recs[j][6] - 128) * 8, recs[j][3] - 128))
                    j += 1
                if t >= 100:
                    pre = (recs[i - 1][6] - 128) * 8 if i else 0
                    st = sorted(x[2] for x in row)[len(row) // 2]
                    pick = []
                    for ms in (40, 80, 120, 160, 200, 250, 300, 400):
                        c = [y for tt, y, _ in row if abs(tt - ms) <= 10]
                        pick.append("%4d" % (sum(c) / len(c)) if c else "   .")
                    print("%-34s run%d len %4d ms steer %4d | yaw before %4d | at 40/80/120/160/200/250/300/400 ms: %s | max |yaw| %d" % (
                        path.split("/")[-1][:34], k, t, st, pre, " ".join(pick), max(abs(y) for _, y, _ in row)))
                i = j
            else:
                i += 1
