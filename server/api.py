"""Online features of the browser simulator: challenge rooms, a live ranking and share links.

The simulation itself runs in each visitor's browser (Pyodide). This server only stores and ranks the results
the browser reports and keeps shared setups, so it never runs anyone's robot code.

Run (behind Nginx, which forwards /api/ to it):
    uvicorn api:app --host 127.0.0.1 --port 8000
Storage: one SQLite file, LFSIM_DB (default: lfsim.db next to this file).
"""
import json
import os
import secrets
import sqlite3
import time
from collections import defaultdict, deque
from contextlib import closing
from typing import Literal, Optional

from fastapi import FastAPI, HTTPException, Request
from pydantic import BaseModel, Field

DB_PATH = os.environ.get("LFSIM_DB", os.path.join(os.path.dirname(os.path.abspath(__file__)), "lfsim.db"))
ROOM_CHARS = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"      # no 0/O, 1/I: easy to read aloud and type
REASONS = {"finish", "lost", "timeout", "stall", "error", "none"}
MAX_JSON = 20_000          # a robot or arena definition
MAX_CODE = 64_000          # a Pybricks program

app = FastAPI(title="Line-following simulator API", docs_url="/api/docs", openapi_url="/api/openapi.json")


def db():
    con = sqlite3.connect(DB_PATH, timeout=10)
    con.row_factory = sqlite3.Row
    return con


def init_db():
    with closing(db()) as con, con:
        con.executescript("""
        CREATE TABLE IF NOT EXISTS rooms (
            code TEXT PRIMARY KEY, title TEXT NOT NULL, arena TEXT NOT NULL, robot TEXT NOT NULL, created REAL NOT NULL,
            program TEXT NOT NULL DEFAULT '', start_code TEXT NOT NULL DEFAULT '');
        CREATE TABLE IF NOT EXISTS runs (
            id INTEGER PRIMARY KEY AUTOINCREMENT, room TEXT NOT NULL, nickname TEXT NOT NULL, kind TEXT NOT NULL,
            reason TEXT NOT NULL, time_s REAL, progress_pct REAL, mean_lat_mm REAL,
            worlds_finished INTEGER, worlds_total INTEGER, worlds_mean_s REAL,
            program TEXT, code TEXT, created REAL NOT NULL);
        CREATE INDEX IF NOT EXISTS runs_room ON runs(room);
        CREATE TABLE IF NOT EXISTS shares (id TEXT PRIMARY KEY, payload TEXT NOT NULL, created REAL NOT NULL);
        """)
        cols = {r[1] for r in con.execute("PRAGMA table_info(rooms)")}   # databases made before rooms had a program
        if "program" not in cols:
            con.execute("ALTER TABLE rooms ADD COLUMN program TEXT NOT NULL DEFAULT ''")
        if "start_code" not in cols:
            con.execute("ALTER TABLE rooms ADD COLUMN start_code TEXT NOT NULL DEFAULT ''")


init_db()

# ---------------------------------------------------------------- small helpers
_hits = defaultdict(deque)


def rate_limit(key, n, per_s):
    """At most n requests per per_s seconds for this key (client IP and action); in memory, enough for one server."""
    now = time.monotonic()
    q = _hits[key]
    while q and now - q[0] > per_s:
        q.popleft()
    if len(q) >= n:
        raise HTTPException(429, "too many requests, try again in a moment")
    q.append(now)


def client(request: Request):
    return request.headers.get("x-real-ip") or (request.client.host if request.client else "?")


def norm_json(text, what):
    """Robot and arena come as the JSON strings the page uses; compare them in one canonical form."""
    try:
        return json.dumps(json.loads(text), sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    except (TypeError, ValueError):
        raise HTTPException(400, "%s is not valid JSON" % what)


def clean_name(s, what, n):
    s = " ".join((s or "").split())
    if not 1 <= len(s) <= n:
        raise HTTPException(400, "%s must be 1-%d characters" % (what, n))
    return s


def room_or_404(con, code):
    row = con.execute("SELECT * FROM rooms WHERE code = ?", (code.upper(),)).fetchone()
    if not row:
        raise HTTPException(404, "no such room")
    return row


# ---------------------------------------------------------------- models
class RoomIn(BaseModel):
    title: str = Field(max_length=60)
    arena: str = Field(max_length=MAX_JSON)
    robot: str = Field(max_length=MAX_JSON)
    program: str = Field(default="", max_length=40)       # the program everyone in the room starts from
    code: str = Field(default="", max_length=MAX_CODE)


class ResultIn(BaseModel):
    reason: str
    time_s: float = Field(ge=0, le=3600)
    progress_mm: Optional[float] = Field(default=None, ge=0, le=1e7)
    track_mm: Optional[float] = Field(default=None, ge=0, le=1e7)
    mean_lat_mm: Optional[float] = Field(default=None, ge=0, le=1e5)


class WorldsIn(BaseModel):
    finished: int = Field(ge=0, le=64)
    total: int = Field(ge=1, le=64)
    mean_time_s: Optional[float] = Field(default=None, ge=0, le=3600)


class RunIn(BaseModel):
    nickname: str = Field(max_length=40)
    kind: Literal["run", "eval"]
    arena: str = Field(max_length=MAX_JSON)
    robot: str = Field(max_length=MAX_JSON)
    program: str = Field(default="", max_length=40)
    code: str = Field(default="", max_length=MAX_CODE)
    result: Optional[ResultIn] = None
    worlds: Optional[WorldsIn] = None


class ShareIn(BaseModel):
    title: str = Field(default="", max_length=60)
    program: str = Field(default="", max_length=40)
    code: str = Field(max_length=MAX_CODE)
    arena: str = Field(max_length=MAX_JSON)
    robot: str = Field(max_length=MAX_JSON)


# ---------------------------------------------------------------- routes
@app.get("/api/health")
def health():
    with closing(db()) as con:
        n = {t: con.execute("SELECT COUNT(*) FROM %s" % t).fetchone()[0] for t in ("rooms", "runs", "shares")}
    return {"ok": True, "time": time.time(), "counts": n}


@app.post("/api/rooms")
def create_room(body: RoomIn, request: Request):
    rate_limit((client(request), "room"), 30, 600)
    title = clean_name(body.title, "title", 60)
    arena, robot = norm_json(body.arena, "arena"), norm_json(body.robot, "robot")
    with closing(db()) as con, con:
        for _ in range(50):
            code = "".join(secrets.choice(ROOM_CHARS) for _ in range(4))
            if not con.execute("SELECT 1 FROM rooms WHERE code = ?", (code,)).fetchone():
                break
        else:
            raise HTTPException(503, "no free room code")
        con.execute("INSERT INTO rooms (code, title, arena, robot, created, program, start_code) VALUES (?, ?, ?, ?, ?, ?, ?)",
                    (code, title, arena, robot, time.time(), body.program, body.code))
    return {"code": code, "title": title, "arena": arena, "robot": robot, "program": body.program, "code_text": body.code}


@app.get("/api/rooms/{code}")
def get_room(code: str):
    with closing(db()) as con:
        r = room_or_404(con, code)
        n = con.execute("SELECT COUNT(*), COUNT(DISTINCT nickname) FROM runs WHERE room = ?", (r["code"],)).fetchone()
    return {"code": r["code"], "title": r["title"], "arena": r["arena"], "robot": r["robot"], "created": r["created"],
            "program": r["program"], "code_text": r["start_code"], "runs": n[0], "players": n[1]}


@app.post("/api/rooms/{code}/runs")
def submit_run(code: str, body: RunIn, request: Request):
    who = clean_name(body.nickname, "nickname", 16)
    rate_limit((client(request), "run"), 600, 60)    # one classroom = one NAT address
    rate_limit((code.upper(), who), 1, 3)
    with closing(db()) as con, con:
        r = room_or_404(con, code)
        # Only runs made under the room's conditions are comparable
        if norm_json(body.arena, "arena") != r["arena"] or norm_json(body.robot, "robot") != r["robot"]:
            raise HTTPException(409, "this room uses a different arena or robot")
        if body.kind == "run":
            if not body.result or body.result.reason not in REASONS:
                raise HTTPException(400, "a run needs its result")
            res = body.result
            pct = 100.0 * res.progress_mm / res.track_mm if res.progress_mm is not None and res.track_mm else None
            vals = (res.reason, res.time_s, pct, res.mean_lat_mm, None, None, None)
        else:
            if not body.worlds or body.worlds.finished > body.worlds.total:
                raise HTTPException(400, "a world test needs its counts")
            w = body.worlds
            vals = ("finish" if w.finished == w.total else "lost", None, None, None, w.finished, w.total, w.mean_time_s)
        cur = con.execute(
            "INSERT INTO runs (room, nickname, kind, reason, time_s, progress_pct, mean_lat_mm, worlds_finished, worlds_total,"
            " worlds_mean_s, program, code, created) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            (r["code"], who, body.kind) + vals + (body.program, body.code, time.time()))
        run_id = cur.lastrowid
    return {"id": run_id, "ranking": ranking(code)["rows"][:10]}


@app.get("/api/rooms/{code}/ranking")
def ranking(code: str):
    with closing(db()) as con:
        r = room_or_404(con, code)
        runs = con.execute("SELECT id, nickname, kind, reason, time_s, progress_pct, worlds_finished, worlds_total,"
                           " worlds_mean_s, created FROM runs WHERE room = ? ORDER BY id", (r["code"],)).fetchall()
    best = {}
    for x in runs:
        b = best.setdefault(x["nickname"], {"nickname": x["nickname"], "time_s": None, "run_id": None, "progress_pct": None,
                                            "worlds": None, "worlds_total": None, "worlds_mean_s": None, "tries": 0, "last": 0})
        b["tries"] += 1
        b["last"] = max(b["last"], x["created"])
        if x["kind"] == "run":
            if x["reason"] == "finish" and (b["time_s"] is None or x["time_s"] < b["time_s"]):
                b["time_s"], b["run_id"] = x["time_s"], x["id"]
            if b["time_s"] is None and x["progress_pct"] is not None:
                b["progress_pct"] = max(b["progress_pct"] or 0, x["progress_pct"])
        elif b["worlds"] is None or x["worlds_finished"] > b["worlds"]:
            b["worlds"], b["worlds_total"], b["worlds_mean_s"] = x["worlds_finished"], x["worlds_total"], x["worlds_mean_s"]
    rows = sorted(best.values(), key=lambda b: (b["time_s"] is None, b["time_s"] if b["time_s"] is not None else 0,
                                                -(b["worlds"] or 0), -(b["progress_pct"] or 0), b["last"]))
    for i, b in enumerate(rows):
        b["rank"] = i + 1 if b["time_s"] is not None else None
    return {"code": r["code"], "title": r["title"], "rows": rows[:50], "players": len(rows), "runs": len(runs)}


@app.get("/api/runs/{run_id}")
def get_run(run_id: int):
    """A ranked run's program, so others can load it and learn from it."""
    with closing(db()) as con:
        x = con.execute("SELECT runs.id, nickname, time_s, program, runs.code AS code, rooms.arena, rooms.robot FROM runs"
                        " JOIN rooms ON rooms.code = runs.room WHERE runs.id = ? AND kind = 'run'", (run_id,)).fetchone()
    if not x:
        raise HTTPException(404, "no such run")
    return dict(x)


@app.post("/api/shares")
def create_share(body: ShareIn, request: Request):
    rate_limit((client(request), "share"), 200, 600)
    payload = {"title": " ".join(body.title.split()), "program": body.program, "code": body.code,
               "arena": norm_json(body.arena, "arena"), "robot": norm_json(body.robot, "robot")}
    with closing(db()) as con, con:
        for _ in range(20):
            sid = secrets.token_urlsafe(6)[:8]
            if not con.execute("SELECT 1 FROM shares WHERE id = ?", (sid,)).fetchone():
                break
        con.execute("INSERT INTO shares (id, payload, created) VALUES (?, ?, ?)",
                    (sid, json.dumps(payload, ensure_ascii=False), time.time()))
    return {"id": sid}


@app.get("/api/shares/{sid}")
def get_share(sid: str):
    with closing(db()) as con:
        x = con.execute("SELECT payload, created FROM shares WHERE id = ?", (sid,)).fetchone()
    if not x:
        raise HTTPException(404, "no such share")
    return dict(json.loads(x["payload"]), created=x["created"])
