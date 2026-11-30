# =====================================================================
#  Robot assembly model (LDraw / BrickLink Studio) -> compact mesh for the browser 3D view (web/view3d.js)
#
#    python web/tools/make_robot_mesh.py      # docs/assembly/Spike_linebot_24T_12T_track136.ldr -> web/assets3d/robot_track136.*
#    python web/tools/make_robot_mesh.py MODEL.ldr|MODEL.io --out web/assets3d/robot_NAME.json [--label TEXT] [--default]
#  Each run also lists the mesh in web/assets3d/robots.json, which web/view3d.js chooses from.
#
#  Reads the model (.ldr / .mpd, or a Studio .io = zip whose model.ldr has LDraw colours), resolves every part
#  from the LDraw library that ships with Studio ($HOME/Applications/Studio 2.0/ldraw: parts, p, parts/s, p/48,
#  UnOfficial/..., LEGO), falling back to the shapes Studio inlined in the .io's model2.ldr, and flattens it into
#  triangles (type 1 sub-files with their 3x4 transforms, BFC winding incl. det < 0 and INVERTNEXT, type 3 and 4;
#  edge lines 2/5 are dropped). Colours come from LDConfig.ldr.
#
#  Output: NAME.json (manifest) + NAME.bin.gz (delta-coded byte planes, see "layout"), positions in millimetres in the
#  simulator's robot frame:
#    x forward (towards the colour sensors), y left, z up, origin = midpoint of the drive axle on the floor
#    (the pose the simulator reports: sim/core.py trace x, y = axle middle, heading h).
#  Static geometry is merged per colour. The drive wheels (tyre + every part on the tyre's axis on its side +
#  parts inside the wheel), the motor gears that mesh with a gear on a wheel axle, and any other wheel parallel to
#  the drive axle (e.g. a fixed front support wheel) are written as "spinners": geometry relative to the spinner
#  centre, rotation axis = +y (left), angle = scale * distance (mm) rolled by the left wheel ("L"), the right
#  wheel ("R") or the axle middle ("C"). Normals are not stored (the viewer computes creased normals).
# =====================================================================
import argparse
import gzip
import io
import json
import math
import os
import re
import sys
import zipfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
LDU_MM = 0.4                        # 1 LDraw unit = 0.4 mm
QUANT_MM = 0.05                     # stored position step (int16 -> +-1.6 m)
DEFAULT_MODEL = os.path.join(ROOT, "docs", "assembly", "Spike_linebot_24T_12T_track136.ldr")
DEFAULT_LDRAW = os.path.join(os.path.expanduser("~"), "Applications", "Studio 2.0", "ldraw")
DROP_DEFAULT = r"Rechargeable Battery"   # hidden inside the hub: not worth its triangles
BIG = 1 << 30


# ---------------------------------------------------------------- library
class Library:
    """Finds LDraw files by reference name (case-insensitive, '\\' or '/' separators)."""

    def __init__(self, root, lod=None, inline=None):
        self.root = root
        self.lod = lod
        self.inline = inline or {}          # name -> lines (MPD sub-models or Studio's model2.ldr shapes)
        self.index = {}
        for sub in ("parts", "p", "UnOfficial", "LEGO"):
            base = os.path.join(root, sub)
            for dp, _dn, fn in os.walk(base):
                for f in fn:
                    if f.lower().endswith(".dat"):
                        full = os.path.join(dp, f)
                        self.index[os.path.relpath(full, root).replace(os.sep, "/").lower()] = full
        self.missing = set()
        self.used_inline = set()

    def candidates(self, n):
        c = []
        if self.lod and "/" not in n:
            c.append("p/%s/%s" % (self.lod, n))      # low-resolution primitive (Studio's LOD set)
        c += ["parts/" + n, "p/" + n, "unofficial/parts/" + n, "unofficial/p/" + n, "lego/" + n, "lego/parts/" + n]
        return c

    def find(self, name):
        n = name.replace("\\", "/").strip().lower()
        for rel in self.candidates(n):
            if rel in self.index:
                return ("file", self.index[rel])
        if n in self.inline:
            self.used_inline.add(n)
            return ("inline", n)
        self.missing.add(n)
        return None

    def lines(self, name):
        hit = self.find(name)
        if hit is None:
            return None
        if hit[0] == "inline":
            return self.inline[hit[1]]
        with open(hit[1], encoding="utf-8-sig", errors="replace") as f:
            return f.read().splitlines()


def read_colours(ldraw):
    cols = {}
    path = os.path.join(ldraw, "LDConfig.ldr")
    with open(path, encoding="utf-8-sig", errors="replace") as f:
        for ln in f:
            if not ln.startswith("0 !COLOUR"):
                continue
            t = ln.split()
            try:
                code = int(t[t.index("CODE") + 1])
                rgb = t[t.index("VALUE") + 1]
                alpha = int(t[t.index("ALPHA") + 1]) if "ALPHA" in t else 255
            except (ValueError, IndexError):
                continue
            mat = "rubber" if "RUBBER" in t else ("metal" if ("METAL" in t or "CHROME" in t) else "")
            cols[code] = {"name": t[2], "rgb": rgb.upper(), "alpha": alpha, "material": mat}
    return cols


def split_mpd(lines):
    """MPD text -> ordered {name: lines}. A plain .ldr becomes one entry named ''."""
    files, cur = {}, None
    for ln in lines:
        s = ln.strip()
        if s.startswith("0 FILE "):
            cur = s[7:].strip().lower()
            files[cur] = []
        elif s.startswith("0 NOFILE"):
            cur = None
        elif cur is not None:
            files[cur].append(s)
    if not files:
        files[""] = [ln.strip() for ln in lines]
    return files


# ---------------------------------------------------------------- flattening
class Flattener:
    """Flattens LDraw files into triangles (N, 3, 3) in the file's own coordinates, CCW winding, colour codes
    (16 = inherit). Cached per file name."""

    def __init__(self, lib):
        self.lib = lib
        self.cache = {}
        self.desc = {}

    def description(self, name):
        n = name.replace("\\", "/").strip().lower()
        if n not in self.desc:
            lines = self.lib.lines(n) or []
            d = ""
            for ln in lines[:4]:
                s = ln.strip()
                if s.startswith("0 ") and not s.startswith(("0 FILE", "0 Name", "0 Author", "0 !", "0 BFC")):
                    d = s[2:].strip()
                    break
            self.desc[n] = d
        return self.desc[n]

    def flat(self, name, depth=0):
        n = name.replace("\\", "/").strip().lower()
        if n in self.cache:
            return self.cache[n]
        lines = self.lib.lines(n)
        empty = (np.zeros((0, 3, 3)), np.zeros(0, np.int64))
        if lines is None or depth > 40:
            self.cache[n] = empty
            return empty
        tris, cols = [], []
        certified = False
        cw = False                    # local winding of the following polygons
        invert_next = False
        for ln in lines:
            t = ln.split()
            if not t:
                continue
            kind = t[0]
            if kind == "0":
                if len(t) >= 2 and t[1] == "BFC":
                    w = t[2:]
                    if "CERTIFY" in w and "NOCERTIFY" not in w:
                        certified = True
                    if "CW" in w:
                        cw = True
                    if "CCW" in w:
                        cw = False
                    if "INVERTNEXT" in w:
                        invert_next = True
                continue
            try:
                if kind == "1" and len(t) >= 15:
                    c = int(t[1], 0)
                    v = [float(x) for x in t[2:14]]
                    pos = np.array(v[0:3])
                    A = np.array(v[3:12]).reshape(3, 3)
                    sub_t, sub_c = self.flat(" ".join(t[14:]), depth + 1)
                    if len(sub_t):
                        P = sub_t @ A.T + pos
                        if (np.linalg.det(A) < 0) != invert_next:
                            P = P[:, [0, 2, 1], :]
                        cc = sub_c.copy()
                        if c != 16:
                            cc[cc == 16] = c
                        tris.append(P)
                        cols.append(cc)
                    invert_next = False
                elif kind == "3" and len(t) >= 11:
                    c = int(t[1], 0)
                    p = np.array([float(x) for x in t[2:11]]).reshape(1, 3, 3)
                    if cw:
                        p = p[:, [0, 2, 1], :]
                    tris.append(p)
                    cols.append(np.array([c]))
                elif kind == "4" and len(t) >= 14:
                    c = int(t[1], 0)
                    q = np.array([float(x) for x in t[2:14]]).reshape(4, 3)
                    p = np.stack([q[[0, 1, 2]], q[[0, 2, 3]]])
                    if cw:
                        p = p[:, [0, 2, 1], :]
                    tris.append(p)
                    cols.append(np.array([c, c]))
            except ValueError:
                continue
        _ = certified                 # uncertified files keep their written order (the viewer draws both sides)
        if tris:
            out = (np.concatenate(tris), np.concatenate(cols).astype(np.int64))
        else:
            out = empty
        out[1][out[1] == 24] = 16     # edge colour on a polygon: treat as the inherited colour
        self.cache[n] = out
        return out


def collect_parts(model_files, root_name, flat, M=np.eye(4), colour=16, out=None, depth=0):
    """Top-level part instances of the model: [(name, colour, 4x4 world matrix)], sub-models expanded."""
    if out is None:
        out = []
    for ln in model_files[root_name]:
        t = ln.split()
        if len(t) < 15 or t[0] != "1":
            continue
        c = int(t[1], 0)
        if c == 16:
            c = colour
        v = [float(x) for x in t[2:14]]
        L = np.eye(4)
        L[:3, :3] = np.array(v[3:12]).reshape(3, 3)
        L[:3, 3] = v[0:3]
        name = " ".join(t[14:]).replace("\\", "/").strip().lower()
        W = M @ L
        if name in model_files and depth < 20:
            collect_parts(model_files, name, flat, W, c, out, depth + 1)
        else:
            out.append((name, c, W))
    return out


# ---------------------------------------------------------------- model analysis
def unit(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    return v / n if n > 0 else v


PIN_RE = re.compile(r"^Technic (Axle )?Pin\b(?!.*(Connector|Joiner|Block|Hub|Hole))", re.I)


def pin_proxy(lt, segments=8, radius=6.0):
    """A Technic pin is hidden in beam holes except its ends: an 8-sided closed prism (radius 6 LDU = the pin
    shaft) along the part's longest local axis replaces its 1000-2000 triangles."""
    p = lt.reshape(-1, 3)
    lo, hi = p.min(axis=0), p.max(axis=0)
    k = int(np.argmax(hi - lo))
    o = [i for i in range(3) if i != k]
    c = (lo + hi) / 2.0
    ring = []
    for j in range(segments):
        a = 2 * math.pi * (j + 0.5) / segments
        v = c.copy()
        v[o[0]] += radius * math.cos(a)
        v[o[1]] += radius * math.sin(a)
        ring.append(v)
    tris = []
    bot = [np.array(v) for v in ring]
    top = [np.array(v) for v in ring]
    for v in bot:
        v[k] = lo[k]
    for v in top:
        v[k] = hi[k]
    cb, ct = c.copy(), c.copy()
    cb[k], ct[k] = lo[k], hi[k]
    for j in range(segments):
        n = (j + 1) % segments
        tris += [[bot[j], bot[n], top[n]], [bot[j], top[n], top[j]], [cb, bot[n], bot[j]], [ct, top[j], top[n]]]
    return np.array(tris, dtype=float)


class Inst:
    def __init__(self, name, colour, W, flat, simplify_pins=True):
        self.name, self.colour, self.W = name, colour, W
        self.desc = flat.description(name)
        lt, lc = flat.flat(name)
        self.proxy = False
        if simplify_pins and len(lt) and PIN_RE.search(self.desc):
            lt = pin_proxy(lt)
            lc = np.full(len(lt), 16, np.int64)
            self.proxy = True
        self.local = lt
        A, t = W[:3, :3], W[:3, 3]
        self.tris = lt @ A.T + t                      # world LDU
        if np.linalg.det(A) < 0:
            self.tris = self.tris[:, [0, 2, 1], :]
        self.cols = lc.copy()
        self.cols[self.cols == 16] = colour
        self.origin = t.copy()
        pts = self.tris.reshape(-1, 3)
        self.lo = pts.min(axis=0) if len(pts) else t.copy()
        self.hi = pts.max(axis=0) if len(pts) else t.copy()
        self.centre = (self.lo + self.hi) / 2.0
        if len(lt):
            llo, lhi = lt.reshape(-1, 3).min(axis=0), lt.reshape(-1, 3).max(axis=0)
            self.lext = lhi - llo
            self.lcen = A @ ((llo + lhi) / 2.0) + t
        else:
            self.lext, self.lcen = np.zeros(3), t.copy()


def tooth_count(desc):
    m = re.search(r"(\d+)\s*Tooth", desc, re.I)
    return int(m.group(1)) if m else None


def analyse(insts, forward_hint=None):
    up = np.array([0.0, -1.0, 0.0])                   # LDraw: -Y is up
    tyres = [p for p in insts if re.search(r"\b(tyre|tire)\b", p.desc, re.I)]
    if len(tyres) < 2:
        tyres = [p for p in insts if re.search(r"\bwheel\b", p.desc, re.I)]
    wheels = []
    for p in tyres:
        k = int(np.argmin(p.lext))                     # thinnest local dimension = axle axis
        axis = unit(p.W[:3, k])
        r = float(np.max(np.delete(p.lext, k))) / 2.0
        wheels.append({"inst": p, "centre": p.lcen, "axis": axis, "radius": r, "half_width": float(p.lext[k]) / 2.0})
    if len(wheels) < 2:
        raise SystemExit("could not find two tyres/wheels in the model")
    # drive wheels: the largest pair with parallel axes
    wheels.sort(key=lambda w: -w["radius"])
    pair = None
    for i in range(len(wheels)):
        for j in range(i + 1, len(wheels)):
            a, b = wheels[i], wheels[j]
            if abs(abs(np.dot(a["axis"], b["axis"])) - 1) < 1e-3 and abs(a["radius"] - b["radius"]) < 2:
                pair = (a, b)
                break
        if pair:
            break
    if pair is None:
        raise SystemExit("no pair of equal wheels with parallel axes")
    mid = (pair[0]["centre"] + pair[1]["centre"]) / 2.0
    lat = unit(pair[1]["centre"] - pair[0]["centre"])
    lat = unit(lat - np.dot(lat, up) * up)
    sensors = [p for p in insts if re.search(r"sensor", p.desc, re.I) and re.search(r"colou?r|light|reflect", p.desc, re.I)]
    if forward_hint is not None:
        fwd = unit(np.asarray(forward_hint, dtype=float))
    elif sensors:
        d = np.mean([s.centre for s in sensors], axis=0) - mid
        fwd = unit(d - np.dot(d, up) * up - np.dot(d, lat) * lat)
    else:
        raise SystemExit("no colour sensor in the model: pass --forward")
    left = np.cross(up, fwd)                           # right-handed: x fwd, y left, z up
    floor_y = max(float(w["inst"].hi[1]) for w in pair)  # bottom of the drive tyres (LDraw y grows downwards)
    origin = mid.copy()
    origin[1] = floor_y
    R = np.stack([fwd, left, up])                      # world LDU -> robot frame (rows)
    return {"pair": pair, "wheels": wheels, "mid": mid, "origin": origin, "R": R, "fwd": fwd, "left": left,
            "up": up, "sensors": sensors, "floor_y": floor_y}


def to_robot(P, info):
    return (np.asarray(P) - info["origin"]) @ info["R"].T * LDU_MM


def spinners_for(insts, info):
    """Assign part instances to rotating groups. Returns {inst index: spinner index} and the spinner list."""
    left = info["left"]
    member, spinners = {}, []
    pair = info["pair"]
    mid = info["mid"]
    for w in pair:
        c, a, R = w["centre"], w["axis"], w["radius"]
        side = "L" if np.dot(c - mid, left) > 0 else "R"
        to_mid = unit(mid - c)
        span = float(np.linalg.norm(mid - c))
        idx = len(spinners)
        spinners.append({"name": "wheel_" + side, "source": side, "centre": c, "radius": R, "parts": []})
        for i, p in enumerate(insts):
            if i in member:
                continue
            if p is w["inst"]:
                member[i] = idx
                continue
            pts = p.tris.reshape(-1, 3)
            if not len(pts):
                continue
            d = pts - c
            ax = d @ a
            rad = np.linalg.norm(d - np.outer(ax, a), axis=1)
            o = p.origin - c
            o_ax = float(o @ a)
            o_rad = float(np.linalg.norm(o - o_ax * a))
            s_in = float(o @ to_mid)
            on_axis = o_rad < 4.0 and rad.max() <= R + 1.0 and -w["half_width"] - 60.0 <= s_in <= 0.8 * span
            inside = rad.max() <= R + 1.0 and np.abs(ax).max() <= w["half_width"] + 25.0
            if on_axis or inside:
                member[i] = idx
    # gears on a wheel axle and the gears that mesh with them (same axis direction)
    a0 = info["pair"][0]["axis"]
    for wi, w in enumerate(list(spinners)):
        wheel_gears = [insts[i] for i, s in member.items() if s == wi and tooth_count(insts[i].desc)]
        for g_w in wheel_gears:
            tw = tooth_count(g_w.desc)
            for i, p in enumerate(insts):
                if i in member or not tooth_count(p.desc):
                    continue
                tm = tooth_count(p.desc)
                d = p.centre - g_w.centre
                perp = np.linalg.norm(d - (d @ a0) * a0) * LDU_MM
                if abs(perp - (tw + tm) / 2.0) > 1.5 or abs(d @ a0) * LDU_MM > 12:
                    continue
                idx = len(spinners)
                gr = float(max(p.lext)) / 2.0
                spinners.append({"name": "gear_" + w["source"], "source": w["source"], "centre": p.centre,
                                 "ratio": -tw / tm, "radius": w["radius"], "parts": []})
                member[i] = idx
                gc = p.centre
                for j, q in enumerate(insts):       # parts on the same shaft (axle, bush), not the motor body
                    if j in member:
                        continue
                    pts = q.tris.reshape(-1, 3)
                    if not len(pts):
                        continue
                    dd = pts - gc
                    ax = dd @ a0
                    rad = np.linalg.norm(dd - np.outer(ax, a0), axis=1)
                    o = q.origin - gc
                    if np.linalg.norm(o - (o @ a0) * a0) < 4.0 and rad.max() <= gr + 1.0 and np.abs(ax).max() <= 90:
                        member[j] = idx
    # other wheels with the same axis direction that touch the floor (a fixed front support wheel): roll with
    # the axle middle
    for i, p in enumerate(insts):
        if i in member or not re.search(r"\b(wheel|tyre|tire)\b", p.desc, re.I) or re.search(r"belt|pulley|rim", p.desc, re.I):
            continue
        if not len(p.local) or abs(float(p.hi[1]) - info["floor_y"]) > 3.0:
            continue
        k = int(np.argmin(p.lext))
        w = {"inst": p, "centre": p.lcen, "axis": unit(p.W[:3, k]), "radius": float(np.max(np.delete(p.lext, k))) / 2.0,
             "half_width": float(p.lext[k]) / 2.0}
        if abs(abs(np.dot(w["axis"], a0)) - 1) > 1e-3:
            continue
        idx = len(spinners)
        spinners.append({"name": "support", "source": "C", "centre": w["centre"], "radius": w["radius"], "parts": []})
        member[i] = idx
        for j, q in enumerate(insts):               # its hub/bushes sit inside the wheel
            if j in member:
                continue
            pts = q.tris.reshape(-1, 3)
            if not len(pts):
                continue
            d = pts - w["centre"]
            ax = d @ a0
            rad = np.linalg.norm(d - np.outer(ax, a0), axis=1)
            o = q.origin - w["centre"]
            if np.linalg.norm(o - (o @ a0) * a0) < 4.0 and rad.max() <= w["radius"] + 1.0 and np.abs(ax).max() <= w["half_width"] + 4:
                member[j] = idx
    for i, s in member.items():
        spinners[s]["parts"].append(insts[i].name)
    return member, spinners


# ---------------------------------------------------------------- output
def byte_planes(streams):
    """k uint32 streams of equal length n -> bytes: for each stream its 4 byte planes (low byte first), n bytes
    each. Small numbers leave the upper planes almost all zero, which gzip squeezes to nothing."""
    a = np.ascontiguousarray(np.stack(streams).astype("<u4"))
    return np.ascontiguousarray(a.view(np.uint8).reshape(len(streams), -1, 4).transpose(0, 2, 1)).tobytes()


def encode_group(pos, idx):
    """pos (n,3) int (sorted by x as np.unique leaves it), idx (m,3) -> bytes for positions and indices.
    Positions: per axis the zigzag delta to the previous vertex. Indices: each triangle rotated so its smallest
    index comes first (same winding), triangles sorted, then [delta of the first index, second - first,
    third - first] (all >= 0)."""
    P = pos.T.astype(np.int64)
    d = np.diff(P, axis=1, prepend=0)
    zz = (d << 1) ^ (d >> 63)
    pb = byte_planes(list(zz))
    r = np.argmin(idx, axis=1)
    rows = np.arange(len(idx))
    t = np.stack([idx[rows, (r + k) % 3] for k in range(3)], axis=1).astype(np.int64)
    t = t[np.lexsort((t[:, 2], t[:, 1], t[:, 0]))]
    ib = byte_planes([np.diff(t[:, 0], prepend=0), t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]])
    return pb, ib


class BinWriter:
    """Byte blocks appended to one buffer; the manifest keeps [byte offset, element count]."""

    def __init__(self):
        self.buf = io.BytesIO()

    def add(self, data, count):
        off = self.buf.tell()
        self.buf.write(data)
        return [off, int(count)]


def pack_group(tris_mm, step=QUANT_MM):
    """(N,3,3) mm -> welded int16 positions (units of step mm) + uint16/uint32 indices. A step above the
    LDraw detail size works as vertex clustering: triangles that collapse are dropped."""
    q = np.round(tris_mm.reshape(-1, 3) / step).astype(np.int64)
    if np.abs(q).max(initial=0) > 32767:
        raise SystemExit("model too large for int16 positions")
    uniq, inv = np.unique(q, axis=0, return_inverse=True)
    idx = inv.reshape(-1, 3)
    ok = (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
    idx = idx[ok]
    used = np.unique(idx)
    remap = np.full(len(uniq), -1, np.int64)
    remap[used] = np.arange(len(used))
    pos = uniq[used].astype("<i2")
    idx = remap[idx]
    itype = "u16" if len(pos) < 65536 else "u32"
    return pos, idx.astype("<u2" if itype == "u16" else "<u4"), itype


def colour_of(code, colours):
    if code >= 0x2000000:                           # direct colour 0x2RRGGBB
        return "#%06X" % (code & 0xFFFFFF), 255, ""
    c = colours.get(code) or colours.get(71) or {"rgb": "#A0A5A9", "alpha": 255, "material": ""}
    return c["rgb"], c["alpha"], c["material"]


def build(model_path, ldraw, out_path, lod=None, drop=DROP_DEFAULT, forward=None, quiet=False, step=QUANT_MM,
          simplify_pins=True, name=None, label=None):
    inline = {}
    if model_path.lower().endswith(".io"):
        with zipfile.ZipFile(model_path) as z:
            model_text = z.read("model.ldr").decode("utf-8-sig", errors="replace")
            if "model2.ldr" in z.namelist():
                inline = split_mpd(z.read("model2.ldr").decode("utf-8-sig", errors="replace").splitlines())
    else:
        with open(model_path, encoding="utf-8-sig", errors="replace") as f:
            model_text = f.read()
        sib = os.path.splitext(model_path)[0] + ".io"
        if os.path.exists(sib):                      # Studio's own part shapes as a last resort
            with zipfile.ZipFile(sib) as z:
                if "model2.ldr" in z.namelist():
                    inline = split_mpd(z.read("model2.ldr").decode("utf-8-sig", errors="replace").splitlines())
    # model2.ldr uses Studio's colour numbers (-1 = inherit, -2 = edge): only shapes are taken from it
    for k, lines in inline.items():
        inline[k] = [re.sub(r"^([1-5]) -1 ", r"\1 16 ", re.sub(r"^([1-5]) -2 ", r"\1 24 ", ln)) for ln in lines]
    model_files = split_mpd(model_text.splitlines())
    root = next(iter(model_files))
    lib = Library(ldraw, lod=lod, inline={k: v for k, v in inline.items() if k not in model_files})
    flat = Flattener(lib)
    colours = read_colours(ldraw)
    parts = collect_parts(model_files, root, flat)
    insts = [Inst(n, c, W, flat, simplify_pins) for n, c, W in parts]
    dropped = [p for p in insts if drop and re.search(drop, p.desc, re.I)]
    insts = [p for p in insts if p not in dropped]
    info = analyse(insts, forward)
    member, spinners = spinners_for(insts, info)

    # robot-frame geometry
    groups = {}
    for i, p in enumerate(insts):
        if not len(p.tris):
            continue
        s = member.get(i, -1)
        P = to_robot(p.tris.reshape(-1, 3), info).reshape(-1, 3, 3)
        if s >= 0:
            P = P - to_robot(spinners[s]["centre"], info)
        for code in np.unique(p.cols):
            groups.setdefault((s, int(code)), []).append(P[p.cols == code])
    out_groups, ntri = [], 0
    binw = BinWriter()
    for (s, code), lst in sorted(groups.items()):
        T = np.concatenate(lst)
        pos, idx, _itype = pack_group(T, step)
        rgb, alpha, mat = colour_of(code, colours)
        ntri += len(idx)
        pb, ib = encode_group(pos.astype(np.int64), idx.astype(np.int64))
        out_groups.append({"spinner": s, "colour": code, "rgb": rgb, "alpha": round(alpha / 255.0, 3),
                           "material": mat, "vertices": int(len(pos)), "triangles": int(len(idx)),
                           "pos": binw.add(pb, len(pos)), "idx": binw.add(ib, len(idx))})
    out_spin = []
    for s in spinners:
        c_mm = to_robot(s["centre"], info)
        r_mm = s["radius"] * LDU_MM
        scale = s.get("ratio", 1.0) / r_mm
        out_spin.append({"name": s["name"], "source": s["source"], "centre": [round(float(v), 3) for v in c_mm],
                         "axis": [0, 1, 0], "scale": round(float(scale), 6), "radius_mm": round(float(r_mm), 3),
                         "ratio": s.get("ratio", 1.0), "parts": sorted(set(s["parts"]))})

    # dimensions for the viewer (and the report)
    allP = to_robot(np.concatenate([p.tris.reshape(-1, 3) for p in insts if len(p.tris)]), info)
    lo, hi = allP.min(axis=0), allP.max(axis=0)
    wc = [to_robot(w["centre"], info) for w in info["pair"]]
    sens = []
    for s in info["sensors"]:
        sp = to_robot(s.tris.reshape(-1, 3), info)
        sens.append([round(float((sp[:, 0].min() + sp[:, 0].max()) / 2), 1), round(float((sp[:, 1].min() + sp[:, 1].max()) / 2), 1),
                     round(float(sp[:, 2].min()), 1)])
    sens.sort(key=lambda v: -v[1])
    below = []
    for p in insts:
        if not len(p.tris):
            continue
        zmin = float(to_robot(p.tris.reshape(-1, 3), info)[:, 2].min())
        below.append((zmin, p.name, p.desc))
    below.sort()
    dims = {"wheel_track_mm": round(float(abs(wc[0][1] - wc[1][1])), 2),
            "wheel_diameter_mm": round(float(2 * info["pair"][0]["radius"] * LDU_MM), 2),
            "wheel_width_mm": round(float(2 * info["pair"][0]["half_width"] * LDU_MM), 2),
            "sensors_mm": sens,
            "body_mm": [round(float(hi[0]), 1), round(float(-lo[0]), 1), round(float(max(hi[1], -lo[1])), 1)],
            "height_mm": round(float(hi[2]), 1),
            "bbox_mm": [[round(float(v), 1) for v in lo], [round(float(v), 1) for v in hi]],
            "lowest_parts_mm": [[round(z, 2), n, d] for z, n, d in below[:4]]}
    bin_path = os.path.splitext(out_path)[0] + ".bin.gz"
    name = name or re.sub(r"^robot_", "", os.path.splitext(os.path.basename(out_path))[0])
    meta = {
        "format": "lfsim-robot-mesh", "version": 1, "name": name, "label": label or name, "bin": os.path.basename(bin_path),
        "layout": "bin = gzip of byte blocks. groups[].pos = [byte offset, vertex count n]: 3 streams (x, y, z), "
                  "each 4 byte planes of n bytes (uint32 little-endian split by byte), value = zigzag(delta to the "
                  "previous vertex) in units of quant_mm. groups[].idx = [byte offset, triangle count m]: 3 streams "
                  "a, b, c the same way; triangle k = (i, i + b[k], i + c[k]) with i = a[0] + ... + a[k]",
        "source": os.path.relpath(model_path, ROOT) if os.path.abspath(model_path).startswith(ROOT) else os.path.basename(model_path),
        "generator": "web/tools/make_robot_mesh.py", "ldraw_lod": lod or "standard",
        "frame": "mm; x forward (sensors), y left, z up; origin = drive-axle midpoint on the floor",
        "quant_mm": step, "dims": dims, "pins": "8-sided proxies" if simplify_pins else "full", "parts": len(insts), "dropped": sorted({p.name for p in dropped}),
        "triangles": int(ntri), "spinners": out_spin, "groups": out_groups,
        "ldraw_to_robot": {"origin_ldu": [round(float(v), 4) for v in info["origin"]],
                           "rows": [[round(float(v), 6) for v in r] for r in info["R"]], "scale": LDU_MM},
    }
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(bin_path, "wb") as f:
        f.write(gzip.compress(binw.buf.getvalue(), compresslevel=9, mtime=0))
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=1)
    if not quiet:
        print("%s -> %s (+ .bin): %d parts, %d triangles, %d groups, %.0f KB + %.0f KB" % (
            meta["source"], out_path, len(insts), ntri, len(out_groups), os.path.getsize(out_path) / 1024,
            os.path.getsize(bin_path) / 1024))
        print("  wheel track %.1f mm, wheel %.1f mm, sensors %s, body %s, height %.1f mm" % (
            dims["wheel_track_mm"], dims["wheel_diameter_mm"], dims["sensors_mm"], dims["body_mm"], dims["height_mm"]))
        for s in out_spin:
            print("  spinner %-8s source %s centre %s scale %.5f parts %s" % (s["name"], s["source"], s["centre"], s["scale"], s["parts"]))
        print("  lowest parts (mm above floor): %s" % dims["lowest_parts_mm"])
        if lib.missing:
            print("  MISSING (skipped): %s" % sorted(lib.missing))
        if lib.used_inline:
            print("  from Studio's model2.ldr: %s" % sorted(lib.used_inline))
    return meta


def update_index(meta, out_path, default=False):
    """robots.json next to the meshes: what web/view3d.js chooses from (by wheel track, wheel and sensor distance)."""
    path = os.path.join(os.path.dirname(os.path.abspath(out_path)), "robots.json")
    try:
        with open(path, encoding="utf-8") as f:
            lst = json.load(f)
    except (OSError, ValueError):
        lst = []
    d = meta["dims"]
    entry = {"name": meta["name"], "label": meta["label"], "file": os.path.basename(out_path), "source": meta["source"],
             "wheel_track_mm": d["wheel_track_mm"], "wheel_diameter_mm": d["wheel_diameter_mm"],
             "sensor_x_mm": max(s[0] for s in d["sensors_mm"]) if d["sensors_mm"] else None,
             "triangles": meta["triangles"]}
    lst = [e for e in lst if e.get("name") != entry["name"]]
    if default:
        for e in lst:
            e.pop("default", None)
        entry["default"] = True
    elif not any(e.get("default") for e in lst):
        entry["default"] = True
    lst.append(entry)
    lst.sort(key=lambda e: e["name"])
    with open(path, "w", encoding="utf-8") as f:
        json.dump(lst, f, indent=1)
    return path


def main():
    ap = argparse.ArgumentParser(description="LDraw / Studio robot model -> web/assets3d mesh for web/view3d.js")
    ap.add_argument("model", nargs="?", default=DEFAULT_MODEL, help=".ldr, .mpd or Studio .io")
    ap.add_argument("--out", default=os.path.join(ROOT, "web", "assets3d", "robot_track136.json"))
    ap.add_argument("--ldraw", default=os.environ.get("LDRAW_DIR", DEFAULT_LDRAW), help="LDraw library folder")
    ap.add_argument("--lod", default="8", choices=["8", "4", "std"], help="primitive resolution: Studio's p/8 (default), p/4, or the standard 16-segment set")
    ap.add_argument("--drop", default=DROP_DEFAULT, help="regex on part descriptions to leave out ('' keeps all)")
    ap.add_argument("--forward", default=None, help="forward direction in LDraw axes, e.g. 0,0,-1 (default: towards the colour sensors)")
    ap.add_argument("--step", type=float, default=0.25, help="position grid in mm; above about 0.1 it also merges tiny details")
    ap.add_argument("--full-pins", action="store_true", help="keep the full pin shapes (default: 8-sided proxies)")
    ap.add_argument("--name", default=None, help="name in robots.json (default: the output file name without robot_)")
    ap.add_argument("--label", default=None, help="human-readable label")
    ap.add_argument("--default", action="store_true", help="the mesh the viewer shows before it knows the robot")
    ap.add_argument("--no-index", action="store_true", help="do not add the mesh to robots.json")
    args = ap.parse_args()
    fwd = [float(v) for v in args.forward.split(",")] if args.forward else None
    meta = build(args.model, args.ldraw, args.out, lod=None if args.lod == "std" else args.lod, drop=args.drop,
                 forward=fwd, step=args.step, simplify_pins=not args.full_pins, name=args.name, label=args.label)
    if not args.no_index:
        print("  listed in %s" % update_index(meta, args.out, args.default))


if __name__ == "__main__":
    main()
