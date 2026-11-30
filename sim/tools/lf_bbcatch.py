# 강제 회전 뒤 라인을 '잡았는지': 회전이 끝난 뒤 라인을 본 시간이 짧고(<100ms) 곧바로 반대쪽 강제 회전이면 '지나침'
#   python3 sim/tools/lf_bbcatch.py 로그.txt [...]
import sys
from lf_bbdec import parse
for path in sys.argv[1:]:
    for k, r in enumerate(parse(path), 1):
        if not r["hdr"] or len(r["recs"]) < 100:
            continue
        recs = r["recs"]
        segs = []          # (종류, 시간 ms, 방향, 끝날 때 회전속도)
        for x in recs:
            rot = bool(x[5] & 8)
            d = (1 if x[5] & 32 else -1) if rot else 0
            if segs and segs[-1][0] == rot and segs[-1][2] == d:
                segs[-1][1] += x[7]
                segs[-1][3] = (x[6] - 128) * 8
            else:
                segs.append([rot, x[7], d, (x[6] - 128) * 8])
        n_rot = sum(1 for s in segs if s[0])
        over = caught = 0
        yaw_end = []
        for i, s in enumerate(segs):
            if not s[0] or s[1] < 30:
                continue
            yaw_end.append(abs(s[3]))
            if i + 2 < len(segs) and segs[i + 2][0] and segs[i + 1][1] < 100 and segs[i + 2][2] == -s[2]:
                over += 1
            elif i + 1 < len(segs) and segs[i + 1][1] >= 100:
                caught += 1
        tot = sum(x[7] for x in recs)
        rot_ms = sum(s[1] for s in segs if s[0])
        ye = sorted(yaw_end)
        print("%-40s run%d  기록 %4d ms  강제회전 %2d번 (전체의 %2d%%)  잡음 %2d  지나쳐서 반대로 %2d  회전 끝 속도 중앙 %s °/s" % (
            path.split("/")[-1][:40], k, tot, n_rot, 100 * rot_ms // max(1, tot), caught, over, ye[len(ye) // 2] if ye else "-"))
