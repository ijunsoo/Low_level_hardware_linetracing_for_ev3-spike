# Line Following Enhanced 기본 코드 블랙박스(elf/elf_base_bb.py) 해석
#   python3 sim/tools/elf_bb.py 로그.txt            (요약 + 모드가 바뀌는 순간)
#   python3 sim/tools/elf_bb.py 로그.txt --all      (기록 전부)
#   기록 한 줄: [좌·가운데·우 원값, 조향+128, 파워, 모드, 회전속도/8+128, 앞 기록과의 간격 ms]
#   모드 바이트: 아래 3비트 = line·gap·off·back·search, 8 = 오르막 보태는 중, 16 = 내리막 줄이는 중(빨간 불),
#               32 = 바깥 센서가 마지막으로 검정을 본 쪽이 오른쪽, 64 = 좌우 바깥이 함께 어두움
#               (v5부터: 64 = 갈림길 표시를 봐서 왼쪽 가장자리를 따라가는 중, 128 = 오른쪽 — EBB 줄에 v5 표시)
import argparse
import sys

MODES = ["line", "gap", "off", "back", "search", "?", "?", "?"]


def parse(text):
    hdr, data, stat = None, "", None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("STAT,base"):
            p = line.split(",")
            stat = (int(p[3]), int(p[5]))
        elif line.startswith("EBB,"):
            p = line.split(",")
            hdr = dict(ms=int(p[1]), n=int(p[2]), refl=[int(x) for x in p[3:9]], turn_k=int(p[9]) / 100,
                       newest_first=p[-1] == "new", ver=p[10] if len(p) > 11 and p[10].startswith("v") else "v1")
            data = ""
        elif line.startswith("EBD,") and hdr:
            data += line[4:]
        elif hdr and line and set(line.lower()) <= set("0123456789abcdef"):
            data += line.lower()
    if not hdr:
        raise SystemExit("EBB 줄이 없음 — 멈춘 뒤 나온 출력 전체를 붙여넣을 것")
    raw = bytes.fromhex(data)
    rows = [raw[i:i + 8] for i in range(0, len(raw) - 7, 8)]
    if len(rows) < hdr["n"]:
        print("※ 기록 %d개 중 %d개만 받음 (출력이 잘림) — 멈추기 직전 쪽만 있음" % (hdr["n"], len(rows)))
    if hdr["newest_first"]:
        rows = rows[::-1]
    return hdr, rows, stat


def decode(hdr, rows):
    w = hdr["refl"]
    t = [0] * len(rows)
    for k in range(len(rows) - 1, 0, -1):          # 마지막 기록 = 0ms, 앞으로 갈수록 음수
        t[k - 1] = t[k] - rows[k][7]
    out = []
    for tt, r in zip(t, rows):
        norm = []
        for i, j in ((0, 0), (1, 2), (2, 4)):       # 좌·가운데·우 = reflect_list의 (흰, 검) 0·1 / 2·3 / 4·5
            span = max(1, w[j] - w[j + 1])
            norm.append(max(0, min(100, (r[i] - w[j + 1]) * 100 // span)))
        m = r[5]
        v5 = hdr["ver"] >= "v5"
        out.append(dict(t=tt, raw=(r[0], r[1], r[2]), n=norm, steer=r[3] - 128, power=r[4], mode=MODES[m & 7],
                        up=bool(m & 8), down=bool(m & 16), side="R" if m & 32 else "L", both=bool(m & 64) and not v5,
                        prefer=("L" if m & 64 else ("R" if m & 128 else "")) if v5 else "",
                        yaw=(r[6] - 128) * 8))
    return out


def fmt(d):
    return "%6d  원값 %3d %3d %3d | 정규화 %3d %3d %3d | 조향 %+4d 파워 %3d | %-6s %s%s 기억%s%s | 엔코더 회전 %+5d" % (
        d["t"], *d["raw"], *d["n"], d["steer"], d["power"], d["mode"], "오르막 " if d["up"] else "",
        "내리막 " if d["down"] else "", d["side"], (" 표시" + d["prefer"]) if d["prefer"] else "", d["yaw"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--all", action="store_true")
    args = ap.parse_args()
    hdr, rows, stat = parse(open(args.log, encoding="utf-8").read())
    d = decode(hdr, rows)
    span = d[-1]["t"] - d[0]["t"] if d else 0
    print("블랙박스 %d개 · %.1f초 · reflect_list %s · turn_k %.2f" % (len(d), span / 1000, hdr["refl"], hdr["turn_k"]))
    if stat:
        if len(d) < 2500 and span > 0:
            # 기록이 한 바퀴 안 돌았으면 처음 제어부터 기록이 다 있다 → 달린 시간 = 기록 구간
            # (v3까지의 STAT ms는 프로그램 시작부터라 버튼 대기·보정 시간까지 들어 있다)
            print("제어 %d번 / 달린 %.1f초 = 초당 %d번" % (stat[0], span / 1000, stat[0] * 1000 // span))
        else:
            print("제어 %d번 / %.1f초 = 초당 %d번 (v3까지는 버튼 대기·보정 시간까지 든 값)" % (
                stat[0], stat[1] / 1000, stat[0] * 1000 // max(1, stat[1])))
    gaps = [b["t"] - a["t"] for a, b in zip(d, d[1:])]
    if gaps:
        print("기록 간격 평균 %.1fms · 최대 %dms" % (sum(gaps) / len(gaps), max(gaps)))
    for m in MODES[:5]:
        k = sum(1 for x in d if x["mode"] == m)
        if k:
            print("  %-6s %4.0f%%" % (m, 100 * k / len(d)))
    print("\n     t  (ms, 멈춘 순간 = 0)")
    prev = None
    for x in d:
        if args.all or x["mode"] != prev:
            print(fmt(x))
        prev = x["mode"]


if __name__ == "__main__":
    sys.exit(main())
