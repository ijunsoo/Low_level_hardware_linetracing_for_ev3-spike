# 라인(LF) 완성판(dist/spike_final_2x.py) 상수 바꾸기용 치환 목록 (lf_big_opt.py · lf_big_val.py가 씀)
import re
CALL = "GEAR=2, POWER=100, KP=0.088, KP2=0.433, KG=209, ST_BANK=75, ST_BANK_STR=100, RA_YAW=300, BRK_MS=50"
GS = "2: (216, 71, 153, 40, 79)}"
def subs(KP=0.088, KP2=0.433, KG=209, ST_BANK=75, ST_BANK_STR=100, RA_YAW=300, BRK_MS=50, KG2=216, G_CLAMP=71, CURVE_YAW=153, STR_YAW=40, MSD=79, consts=None):
    new = "GEAR=2, POWER=100, KP=%s, KP2=%s, KG=%s, ST_BANK=%s, ST_BANK_STR=%s, RA_YAW=%s, BRK_MS=%s" % (KP, KP2, KG, ST_BANK, ST_BANK_STR, RA_YAW, BRK_MS)
    out = []
    if new != CALL: out.append([CALL, new])
    g = "2: (%s, %s, %s, %s, %s)}" % (KG2, G_CLAMP, CURVE_YAW, STR_YAW, MSD)
    if g != GS: out.append([GS, g])
    for k, (old, v) in (consts or {}).items():
        out.append(["%s = const(%s)" % (k, old), "%s = const(%s)" % (k, v)])
    return out
def case(name, over=None, cmdlag=None, path="dist/spike_final_2x.py", **kw):
    c = {"name": name, "path": path, "robot": "2x", "subs": subs(**kw), "kp": kw.get("KP", 0.088), "curve_yaw": kw.get("CURVE_YAW", 153)}
    if over: c["over"] = over
    if cmdlag: c["cmdlag"] = cmdlag
    return c
