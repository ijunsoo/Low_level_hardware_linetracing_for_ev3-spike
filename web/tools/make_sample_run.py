# =====================================================================
#  Sample run for the 3D view test page (web/view3d_test.html), made with the browser's own runner
#  (web/runner.py + sim/core.py) in CPython, so the data is exactly what web/worker.js posts to web/app.js.
#
#    python web/tools/make_sample_run.py                                   # examples/spike_simple_follower.py, spike_3s_geo2, main
#    python web/tools/make_sample_run.py --id spike_final --out web/assets3d/sample_run_rightangle.json
#        (--id: a program of the web page's menu, web/build.py PROGRAMS, with its simulator text edits, robot and arena)
#
#  Output JSON: {"robot": <the worker's "robot" message>, "cols", "frames": base64 float32 rows
#  (t, x, y, lat, dutyL, dutyR, heading, raw...), "result", "lights", "track": <runner.track_image() with
#  "data" run-length coded as "rle": alternating 0/1 run lengths, row 0 = lowest y>, "inputs"}
# =====================================================================
import argparse
import base64
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, os.path.join(ROOT, "web"))

import numpy as np          # noqa: E402
import runner               # noqa: E402


def rle(data):
    a = np.frombuffer(data, np.uint8) > 0
    if not len(a):
        return []
    edges = np.flatnonzero(a[1:] != a[:-1]) + 1
    runs = np.diff(np.concatenate([[0], edges, [len(a)]]))
    out = runs.tolist()
    if a[0]:                                  # runs always start with a 0-run
        out = [0] + out
    return out


def main():
    ap = argparse.ArgumentParser(description="Sample run for web/view3d_test.html")
    ap.add_argument("--id", default=None, help="program id from web/build.py PROGRAMS (sets program, robot, arena)")
    ap.add_argument("--program", default="examples/spike_simple_follower.py")
    ap.add_argument("--robot", default=None, help="built-in profile name (default spike_3s_geo2)")
    ap.add_argument("--arena", default=None, help="built-in track name (default main)")
    ap.add_argument("--limit", type=float, default=40.0)
    ap.add_argument("--out", default=os.path.join(ROOT, "web", "assets3d", "sample_run.json"))
    args = ap.parse_args()

    msgs = []
    runner._post = msgs.append                # the worker's postMessage
    with open(os.path.join(ROOT, args.program), encoding="utf-8") as f:
        code = f.read()
    if args.id:
        import build                          # web/build.py: the menu's programs as the page runs them
        pid, path, profile, track, _en, _ko, edits = next(p for p in build.PROGRAMS if p[0] == args.id)
        args.program = path
        with open(os.path.join(ROOT, path), encoding="utf-8") as f:
            code = f.read()
        for old, new in edits:
            code = code.replace(old, new)
        args.robot = args.robot or profile
        args.arena = args.arena or track
    args.robot = args.robot or "spike_3s_geo2"
    args.arena = args.arena or "main"
    robot, arena = json.dumps(args.robot), json.dumps(args.arena)
    t0 = time.time()
    runner.run_program(code, robot, arena, offset=0.0, seed=0, lost=450.0, limit=args.limit)
    took = time.time() - t0
    geom = next(m for m in msgs if m["type"] == "robot")
    frames = b"".join(m["data"] for m in msgs if m["type"] == "frames")
    res = next(m for m in msgs if m["type"] == "result")
    track = runner.track_image(arena, robot)
    track["rle"] = rle(track.pop("data"))
    out = {"format": "lfsim-sample-run", "version": 1,
           "inputs": {"program": args.program, "robot": args.robot, "arena": args.arena, "offset": 0, "seed": 0,
                      "lost": 450, "limit": args.limit},
           "robot": {k: v for k, v in geom.items() if k != "type"}, "cols": geom["cols"],
           "frames": base64.b64encode(frames).decode("ascii"), "rows": len(frames) // 4 // geom["cols"],
           "result": res["result"], "lights": res.get("lights") or [], "error": res.get("error"), "track": track}
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(out, f, separators=(",", ":"))
    print("%s: %s on %s with %s -> %s, %d rows, %.1f s simulated in %.1f s, %d KB" % (
        args.out, args.program, args.arena, args.robot, res["result"].get("reason"), out["rows"],
        res["result"].get("time_s", 0), took, os.path.getsize(args.out) // 1024))


if __name__ == "__main__":
    main()
