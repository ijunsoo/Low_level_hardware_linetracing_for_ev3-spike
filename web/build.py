# =====================================================================
#  Build the browser simulator into a folder of static files (GitHub Pages uses the same build).
#
#    python web/build.py                 # → web/dist/
#    python web/build.py --out _site
#    python -m http.server 8000 --directory web/dist     # then open http://localhost:8000
#
#  sim_bundle.json  the simulator (sim/core.py, the pybricks mock, profiles, photo track) + web/runner.py
#  programs.json    the programs in the program menu, adjusted for the simulator where needed
#  version.json     the commit the page was built from (written into exported results)
# =====================================================================
import argparse
import glob
import json
import os
import shutil
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# Brightness of the simulated sensors on the 3-sensor profiles: [white, black] × (left, right, middle)
SIM_VALUE = "[34, 6, 22, 3, 21, 3]"

# id, file, profile, track, English title, Korean title, text replacements for the simulator
PROGRAMS = [
    ("ev3_final", "ev3/ev3_final.py", "ev3_3s_geo", "rightangle",
     "EV3 · competition program", "EV3 · 대회용 완성판",
     [("VALUE=[28, 3, 31, 3, 28, 4]", "VALUE=" + SIM_VALUE),
      ("AUTO_STOP=True, BB_PRINT=True)", "AUTO_STOP=False, BB_PRINT=False)")]),
    ("spike_final", "spike/spike_final.py", "spike_3s_geo2_15x", "rightangle",
     "SPIKE · competition program (1.5× gears)", "SPIKE · 대회용 완성판 (기어 1.5배)",
     [("RAW_MODE = True ", "RAW_MODE = False "), ("VALUE=[68, 12, 72, 12, 116, 12]", "VALUE=" + SIM_VALUE),
      ("AUTO_STOP=True, BB_PRINT=True)", "AUTO_STOP=False, BB_PRINT=False)")]),
    ("spike_rl", "spike/spike_lf3_rl.py", "spike_3s_geo2", "main",
     "SPIKE · neural-network policy (RL)", "SPIKE · 강화학습 신경망 정책", []),
    ("spike_simple", "examples/spike_simple_follower.py", "spike_3s_geo2", "main",
     "SPIKE · simple follower (example)", "SPIKE · 간단한 라인 따라가기 (예제)", []),
    ("spike_drivebase", "examples/spike_drivebase_follower.py", "spike_3s_geo2", "main",
     "SPIKE · DriveBase follower (Pybricks docs style)", "SPIKE · DriveBase 라인 따라가기 (공식 문서 방식)", []),
    ("ev3_simple", "examples/ev3_simple_follower.py", "ev3_3s_geo", "main",
     "EV3 · simple follower (example)", "EV3 · 간단한 라인 따라가기 (예제)", []),
    ("elf_best", "elf/elf_best.py", "ev3_elf", "elf",
     "EV3 · Line Following Enhanced (obstacle, splits, gaps)", "EV3 · 라인 트레이싱 강화 (장애물·갈림길·끊긴 선)",
     [("AUTO_STOP=True, BB_PRINT=True)", "AUTO_STOP=False, BB_PRINT=False)")]),
    # The 2× robot (profile spike_2x: sensors wired A · B · C from the left, and a 3D model fitted to real logs).
    # The same file as spike_final with its own 2× line and the sensor ports of this robot.
    ("spike_2x_final", "spike/spike_final.py", "spike_2x", "rightangle",
     "SPIKE · competition program (2× gears) · precise mode (3D physics)", "SPIKE · 대회용 완성판 (기어 2배) · 정밀 모드 (3D 물리)",
     [("RAW_MODE = True ", "RAW_MODE = False "), ("VALUE=[68, 12, 72, 12, 116, 12]", "VALUE=" + SIM_VALUE),
      ("GEAR=1.5, POWER=100, KP=0.057, KP2=0.269, KG=217, ST_BANK=60, ST_BANK_STR=100, RA_YAW=294, BRK_MS=50, AUTO_STOP=True, BB_PRINT=True)",
       "GEAR=2, POWER=100, KP=0.088, KP2=0.433, KG=209, ST_BANK=75, ST_BANK_STR=100, RA_YAW=300, BRK_MS=50, AUTO_STOP=False, BB_PRINT=False)"),
      ("cL = dev(PUPDevice, Port.C)", "cL = dev(PUPDevice, Port.A)"), ("cR = dev(PUPDevice, Port.B)", "cR = dev(PUPDevice, Port.C)"),
      ("cF = dev(PUPDevice, Port.A)", "cF = dev(PUPDevice, Port.B)")]),
]
PRECISE = {"spike_2x_final"}        # menu programs the page starts in precise mode (the robot's 3D model, sim/sim3d)

PAGE_FILES = ("index.html", "i18n.js", "app.js", "editors.js", "worker.js", "online.js", "board.html", "view3d.js")

SIM_FILES = (["core.py", "eval_lf3.py", "sweep_lf3.py", "micropython.py", "umath.py", "urandom.py",
              "robot_params.json", "viz/track_pts.json", "viz/elf2026_practice.json", "rl/__init__.py", "rl/tracks.py",
              # precise mode: the 3D robot model, its spec and the values fitted to real logs
              "sim3d/__init__.py", "sim3d/engine.py", "sim3d/ranges.py", "sim3d/robot.py", "sim3d/sim.py",
              "sim3d/data/spike_2x.json", "sim3d/data/spike_2x_fit.json"]
             + sorted(os.path.relpath(p, os.path.join(ROOT, "sim")) for p in glob.glob(os.path.join(ROOT, "sim", "profiles", "*.json")))
             + sorted(os.path.relpath(p, os.path.join(ROOT, "sim")) for p in glob.glob(os.path.join(ROOT, "sim", "pybricks", "**", "*.py"), recursive=True)))


def read(path):
    with open(os.path.join(ROOT, path), encoding="utf-8") as f:
        return f.read()


def commit():
    # GitHub Actions sets GITHUB_SHA; a local build adds "+changes" when the checkout has uncommitted edits
    if os.environ.get("GITHUB_SHA"):
        return os.environ["GITHUB_SHA"]
    try:
        sha = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True).stdout
        dirty = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout
        return sha.strip() + ("+changes" if dirty.strip() else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main():
    ap = argparse.ArgumentParser(description="Build the browser simulator")
    ap.add_argument("--out", default=os.path.join(HERE, "dist"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    bundle = {f.replace(os.sep, "/"): read(os.path.join("sim", f)) for f in SIM_FILES}
    bundle["runner.py"] = read("web/runner.py")
    with open(os.path.join(args.out, "sim_bundle.json"), "w", encoding="utf-8") as f:
        json.dump(bundle, f, ensure_ascii=False)

    progs = []
    for pid, path, profile, track, en, ko, edits in PROGRAMS:
        code = read(path)
        for old, new in edits:
            if code.count(old) != 1:
                raise SystemExit("%s: expected one %r to replace for the simulator" % (path, old))
            code = code.replace(old, new)
        progs.append({"id": pid, "file": path, "profile": profile, "track": track, "title": {"en": en, "ko": ko},
                      "code": code, "precise": pid in PRECISE})
    with open(os.path.join(args.out, "programs.json"), "w", encoding="utf-8") as f:
        json.dump(progs, f, ensure_ascii=False)
    with open(os.path.join(args.out, "version.json"), "w", encoding="utf-8") as f:
        json.dump({"commit": commit()}, f)

    for name in PAGE_FILES:
        shutil.copy(os.path.join(HERE, name), os.path.join(args.out, name))
    # robot meshes for the 3D view (web/tools/make_robot_mesh.py); test runs and screenshots stay out
    shutil.copytree(os.path.join(HERE, "assets3d"), os.path.join(args.out, "assets3d"), dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("screens", "sample_run*.json"))
    print("built %s: %d sim files, %d programs" % (args.out, len(bundle), len(progs)))


if __name__ == "__main__":
    main()
