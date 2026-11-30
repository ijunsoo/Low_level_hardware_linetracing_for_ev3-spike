"""Recorded branch state and corner/search state regressions, without EV3 hardware.

Execute the actual controller's AST blocks, without importing its hardware setup.
Run: python3 sim/tools/check_elf_ml_codex.py
"""
import ast
import math
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[2] / "elf" / "elf_best_ml_codex.py"


def check():
    tree = ast.parse(SOURCE.read_text())
    run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "run")
    constants = {}
    for node in tree.body:
        if isinstance(node, ast.Assign):
            try:
                value = ast.literal_eval(node.value)
            except (ValueError, TypeError):
                continue
            for target in node.targets:
                if isinstance(target, ast.Name):
                    constants[target.id] = value

    def execute(nodes, state):
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), state)

    notes = []
    common = dict(constants, sin=math.sin, cos=math.cos,
                  note=lambda *args: notes.append(args),
                  side_name=lambda side: "L" if side < 0 else "R",
                  e_txt=lambda *args: "")

    # ce99c45f: the old controller released the branch with right sensor still black.
    branch = next(n for n in ast.walk(run) if isinstance(n, ast.If)
                  and ast.unparse(n.test) == "br_on" and any(
                      isinstance(x, ast.Assign) and any(
                          isinstance(t, ast.Name) and t.id == "yd" for t in x.targets)
                      for x in n.body))
    for right, retained in ((4, True), (47, False)):
        state = dict(common, br_on=True, h=-50, br_h=0, mk_side=1, YAW_K=211,
                     nL=100, nR=right, see=True, cross=False, d=1038,
                     e=-1.5, ef=0, lost_d=-1, eh=[0] * constants["E_N"])
        execute([branch], state)
        assert state["br_on"] is retained, (right, state["br_on"])

    # Consuming a corner must invalidate the continuously refreshed side evidence.
    corner = next(n for n in ast.walk(run) if isinstance(n, ast.If)
                  and "SIDE_LOST" in ast.unparse(n.test))
    state = dict(common, d=120, now=100, side_d=110, side_t=99, side_s=-1,
                 mem=0, one=-1, ef=-3, a=0, ps=0, bq=1, rx=0, ry=0, av_d=-10000,
                 bar=True, corner_side=0)
    execute(corner.body, state)
    assert state["bar"] is False and state["side_d"] < 0
    assert state["corner_side"] == -1
    reset = next(n for n in ast.walk(run) if isinstance(n, ast.If)
                 and "corner_side != 0" in ast.unparse(n.test))
    state.update(nL=0, nR=100)
    execute([reset], state)
    assert state["corner_side"] == -1, "Continuous black must remain consumed"
    condition = compile(ast.Expression(corner.test), str(SOURCE), "eval")
    assert not eval(condition, state), "The consumed corner must not immediately repeat"
    state["nL"] = 100
    execute([reset], state)
    assert state["corner_side"] == 0, "A new dark episode must be allowed after clearing"
    state["nL"] = 0
    assert eval(condition, state), "A subsequent dark episode can supply a new corner"

    # Sensor memory may change every loop; a search leg must retain its direction.
    search = next(n.orelse for n in ast.walk(run) if isinstance(n, ast.If)
                  and any(isinstance(x, ast.If) and ast.unparse(x.test) == "srch_d != lost_d"
                          for x in n.orelse))
    state = dict(common, srch_d=-1, lost_d=10, h=0, mem=1, srch_h=0,
                 srch_side=1, srch_n=0, YAW_K=211, mk_side=1, mk_go=True,
                 AUTO_STOP=False, ST_BANK=85, shown=2, d=100, now=0)
    execute(search, state)
    assert state["steer"] > 0
    state.update(mem=-1, h=-50)
    execute(search, state)
    assert state["steer"] > 0 and state["srch_n"] == 0
    state.update(mem=1, h=-600)
    execute(search, state)
    assert state["steer"] < 0 and state["srch_n"] == 1
    for heading in (-605, -610, -615):
        state.update(mem=1, h=heading)
        execute(search, state)
        assert state["steer"] < 0 and state["srch_n"] == 1
    print("PASS: branch hold/release, corner evidence consumption/rearming, search direction latch")


if __name__ == "__main__":
    check()
