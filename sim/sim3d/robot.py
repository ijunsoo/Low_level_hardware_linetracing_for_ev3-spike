#!/usr/bin/env python3
"""정밀 모드(3D): 로봇 사양을 MuJoCo 모형(MJCF 글)으로 바꾼다. 실기 기록에 맞춘 값 묶음(월드)도 여기서 읽는다.

  ~/.venvs/lfsim3d/bin/python sim/sim3d/robot.py                      사양 요약 + 기본 점검
  ~/.venvs/lfsim3d/bin/python sim/sim3d/robot.py --from-io 조립도.io   조립도에서 부품 표를 다시 읽어 사양 파일을 갱신 (Studio 2.0 필요)

사양 파일 sim/sim3d/data/spike_2x.json 에는 조립도에서 읽은 부품별 무게·위치, 모터 공개값, 출처,
그리고 사양으로 알 수 없는 값의 범위(unknown)가 들어 있다. 이 파일에는 실기 기록에 맞춘 값이 없다.
"월드" = 모르는 값을 범위 안에서 하나씩 정한 것. 여러 월드를 돌려 결과를 범위로 낸다.
실기 블랙박스로 좁힌 값(sim/tools/sim3d_fit.py 의 결과)은 data/spike_2x_fit.json 에 따로 있고, load_robot() 이 함께 읽는다.
이 파일은 numpy 만 쓴다 (MuJoCo 는 check() 에서만) → 브라우저(Pyodide)에서도 그대로 쓴다.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
SPEC = os.path.join(DATA, "spike_2x.json")
G = 9.81


def load_spec(path=SPEC):
    return json.load(open(path, encoding="utf-8"))


def lhs(rng, n, d):
    """범위를 n칸으로 나눠 칸마다 한 번씩 (0~1 좌표)."""
    return np.stack([(rng.permutation(n) + rng.uniform(size=n)) / n for _ in range(d)], 1)


def make_worlds(spec, rk, robot, seed=1, ranges=None):
    """로봇 고유 값 n개 × 그날 조건(범위에서 고르게) → 월드 n개. ranges = 조건별 (최소, 최대); 없으면 맞출 때 찾던 범위 전체."""
    ck = list(spec["fit"]["condition"])
    Uc = lhs(np.random.default_rng(seed), len(robot), len(ck))
    out = []
    for x, u in zip(robot, Uc):
        w = dict(zip(rk, map(float, x)))
        for k, uu in zip(ck, u):
            a, b = (ranges or spec["fit"]["range"])[k][:2]
            w[k] = float(a + uu * (b - a))
        out.append(w)
    return out


class Robot:
    """사양 + 실기 기록에 맞춘 값. 달릴 때 쓰는 월드를 내준다.
      default_world()  가장 잘 맞은 로봇 값 + 맞춘 판들의 그날 조건(타이어·앞바퀴 마찰, 배터리)의 가운데 값
      worlds()         받아들인 로봇 값 묶음마다 하나 × 그날 조건은 day_range() 에서 고르게
      world(k)         k < 0 이면 default_world(), 아니면 worlds()[k]  (묶음 수를 넘으면 처음으로 돌아감)
      day_range()      달릴 때 쓰는 그날 조건의 범위: 마찰 = 실기 기록에 맞춘 판들의 값이 놓인 구간을 양쪽으로 DAY_MARGIN(구간 폭의 비율)만큼
                       넓힌 것, 배터리 = 찾던 범위 전체. 기록에 없던 조건(아주 미끄러운 바닥 등)에서는 모형을 확인한 적이 없어 뺀다.
                       (기록 재생의 범위를 정할 때 쓴 월드 = make_worlds 의 기본값, 찾던 범위 전체 — sim3d_fit.py)"""
    DAY_MARGIN = 0.25

    def __init__(self, name):
        self.name = name
        self.spec = load_spec(os.path.join(DATA, name + ".json"))
        fit_path = os.path.join(DATA, name + "_fit.json")
        self.fit = json.load(open(fit_path, encoding="utf-8")) if os.path.exists(fit_path) else None
        if self.fit is not None:                              # 맞춘 값은 이 설정에서 찾은 것
            self.spec["motor"]["J_follows_kkr"] = bool(self.spec.get("fit", {}).get("J_follows_kkr"))
        self._worlds = None

    def default_world(self):
        if self.fit is None:                                  # 맞춘 값이 없는 로봇: 사양 범위의 가운데
            return mid_world(self.spec)
        best = self.fit["final"]["best"]
        w = dict(best["robot"])
        for k in self.spec["fit"]["condition"]:
            w[k] = float(np.median([b[k] for b in best["blocks"]]))
        return w

    def day_range(self):
        fr = self.spec["fit"]["range"]
        out = {}
        for k in self.spec["fit"]["condition"]:
            lo, hi = float(fr[k][0]), float(fr[k][1])
            if k.startswith("mu_") and self.fit is not None:
                v = [b[k] for b in self.fit["final"]["best"]["blocks"]]
                m = self.DAY_MARGIN * (max(v) - min(v))
                lo, hi = max(lo, min(v) - m), min(hi, max(v) + m)
            out[k] = (lo, hi)
        return out

    def worlds(self, n=64, seed=0):
        if self.fit is None:
            return sample_worlds(self.spec, n, seed)
        if self._worlds is None:
            fin = self.fit["final"]
            self._worlds = make_worlds(self.spec, fin["robot_keys"], np.array(fin["robot"]), ranges=self.day_range())
        return self._worlds

    def world(self, k):
        if k is None or k < 0:
            return self.default_world()
        ws = self.worlds()
        return ws[k % len(ws)]


_ROBOTS = {}


def load_robot(name="spike_2x"):
    if name not in _ROBOTS:
        _ROBOTS[name] = Robot(name)
    return _ROBOTS[name]


def mid_world(spec):
    return {k: (v[0] + v[1]) / 2 for k, v in spec["unknown"].items()}


def sample_worlds(spec, n, seed=0):
    """모르는 값마다 범위를 n칸으로 나눠 칸마다 한 번씩 뽑는다(라틴 하이퍼큐브)."""
    rng = np.random.default_rng(seed)
    out = [dict() for _ in range(n)]
    for k, v in spec["unknown"].items():
        u = (rng.permutation(n) + rng.uniform(size=n)) / n
        for i in range(n):
            out[i][k] = v[0] + (v[1] - v[0]) * float(u[i])
    return out


def _lump(rows):
    """(무게, 위치, 상자) 묶음 → 무게·무게중심·무게중심 기준 관성."""
    m, c, b = np.array([r[0] for r in rows]), np.array([r[1] for r in rows]), np.array([r[2] for r in rows])
    M = m.sum()
    com = (m[:, None] * c).sum(0) / M
    I = np.zeros((3, 3))
    for mi, ci, bi in zip(m, c, b):
        d = ci - com
        I += mi * (d @ d * np.eye(3) - np.outer(d, d))
        I += np.diag([bi[1] ** 2 + bi[2] ** 2, bi[0] ** 2 + bi[2] ** 2, bi[0] ** 2 + bi[1] ** 2]) * mi / 12
    return M, com, I


def mass_props(spec, w):
    """몸체(바퀴를 뺀 전부)의 무게(kg)·무게중심(m)·무게중심 기준 관성(kg·m²), 바퀴 하나와 앞바퀴의 무게.
    월드에 arm_hz 가 있으면 몸체를 둘로 나눈 값도 함께 낸다: base(바퀴축 쪽) 와 arm(센서가 달린 앞쪽 팔, x ≥ arm_split_x)."""
    rows, wheel, front = [], 0.0, 0.0
    hub = None
    for p in spec["parts"]:
        mass = p["mass_g"] * w["mass_scale"] / 1000.0
        if p["body"] == "chassis":
            rows.append((mass, p["pos"], p["box"]))
            if p["part"] == "bb1142c01":
                hub = p
        elif p["body"] == "wheel_l":
            wheel += mass
        elif p["body"] == "front":
            front += mass
    rows.append((w["hub_extra_g"] / 1000.0, hub["pos"], hub["box"]))                          # 허브 무게 출처 차이
    rows.append((w["cable_g"] / 1000.0, [w["cable_x"], 0.0, 0.035], [0.08, 0.05, 0.01]))      # 조립도에 없는 케이블
    # 조립도와 실물의 차이(선 정리, 부품을 상자로 본 어림): 무게중심 위치와 관성의 오차. 값이 없으면 조립도 그대로
    shift = np.array([w.get("com_x_mm", 0.0), w.get("com_y_mm", 0.0), w.get("com_z_mm", 0.0)]) / 1000.0
    M, com, I = _lump(rows)
    out = dict(mass=M, com=com + shift, inertia=I * w.get("inertia_scale", 1.0), wheel=wheel, front=front)
    if "arm_hz" in w:
        sx = spec["geometry"].get("arm_split_x", 0.06)
        Mb, cb, Ib = _lump([r for r in rows if r[1][0] < sx])
        out["base"] = (Mb, cb + shift, Ib * w.get("inertia_scale", 1.0))
        out["arm"] = _lump([r for r in rows if r[1][0] >= sx])
    return out


def motor(spec, w):
    """모터 값(SI). 출력축 기준. 모형 A와 B 사이를 motor_mix 로 섞는다.
    회전자 관성: 두 출처는 토크의 크기(멈춤 토크)가 1.9배 다르다. 펌웨어 값(A)에서 믿을 수 있는 것은
    '무부하에서 속도가 붙는 시간 = J/kkr = 48 ms' 이므로, J_follows_kkr 가 켜져 있으면 J 를 kkr 에 맞춰 함께 줄인다
    (B 쪽으로 갈수록 토크도 관성도 작아짐). 꺼져 있으면 예전처럼 A 의 J 를 그대로 쓴다."""
    A, B, s = spec["motor"]["A"], spec["motor"]["B"], w["motor_mix"]
    kkr = A["kkr"] + s * (B["kkr"] - A["kkr"])
    J = A["J"] * (kkr / A["kkr"] if spec["motor"].get("J_follows_kkr") else 1.0) * w["rotor_scale"]
    return dict(ktr=A["ktr"] + s * (B["ktr"] - A["ktr"]), kkr=kkr, J=J, tf=A["tf"] * w["tf_scale"], V=w["battery_v"])


def summary(spec, w):
    """바퀴축 가운데 기준 수치 몇 개 (점검·보고용)."""
    mp, geo = mass_props(spec, w), spec["geometry"]
    b, r, fx = w["half_track"], w["wheel_radius"], geo["front_wheel"]["x"]
    M = mp["mass"] + 2 * mp["wheel"] + mp["front"]
    x = (mp["mass"] * mp["com"][0] + mp["front"] * fx) / M
    iz = mp["inertia"][2, 2] + mp["mass"] * (mp["com"][0] ** 2 + mp["com"][1] ** 2) + 2 * mp["wheel"] * b * b + mp["front"] * fx * fx
    mo = motor(spec, w)
    g = geo["gear"]
    w0 = (mo["ktr"] * mo["V"] - mo["tf"]) / mo["kkr"]                     # 모터 무부하 속도 (rad/s)
    return dict(mass=M, com_x=x, com_z=mp["com"][2], iz_axle=iz, n_front=M * G * x / fx, n_wheel=M * G * (1 - x / fx) / 2,
                motor_noload_dps=math.degrees(w0), v_max=w0 * g * r, stall=mo["ktr"] * mo["V"] - mo["tf"],
                rotor_iz=2 * mo["J"] / g / g * (b / r) ** 2)


def build_xml(spec, w, timestep=0.0005):
    """한 월드의 MuJoCo 모형(MJCF 글).
    몸체 하나(무게·무게중심·관성은 부품 표에서) + 구동 바퀴 둘(모터·기어는 관절의 회전자 관성·마찰·구동기로) + 앞바퀴.
    구동기: 바퀴축 토크 = (ktr·V·duty − kkr·모터속도)/기어비, 입력 duty 는 −1..1 (Pybricks dc 의 ±100).

    바닥 접촉 설정(2026-12-12 점검으로 정함, 바꾸려면 check() 를 다시 볼 것):
      MuJoCo 기본 접촉은 마찰과 수직 힘을 한꺼번에 풀어서, 바퀴가 미끄러질 때 마찰을 더 얻으려고 수직 힘을 부풀린다.
      그러면 급제동하는 바퀴가 통통 튄다(하중 표준편차가 평균의 3배, 접촉이 90% 시간 끊김).
      그래서 주 해법의 마찰은 아주 무르게(impratio 0.001) 두고, 마찰은 noslip 후처리가 수직 힘을 고정한 채 따로 푼다.
      이 방식은 미끄럼 마찰 = 마찰계수 × 하중, 구를 때 미끄럼 없음이 계산값과 맞고 스텝 0.25~1 ms 에서 결과가 같다.
      solimp 0.5 = 타이어가 0.1~0.3 mm 눌리는 무른 접촉. 0.9 처럼 딱딱하면 눌림이 0 근처를 오가며 접촉이 한 스텝씩 끊긴다."""
    mp, mo, geo = mass_props(spec, w), motor(spec, w), spec["geometry"]
    g, r, b = geo["gear"], w["wheel_radius"], w["half_track"]
    I, c = mp["inertia"], mp["com"]
    fw = geo["front_wheel"]
    wi = spec["wheel_inertia"]
    k, bias = mo["ktr"] * mo["V"] / g, -mo["kkr"] / g / g
    lr = w.get("motor_lr", 0.0)                                    # 좌우 모터의 세기 차이: 오른쪽이 (1 + lr)배, 왼쪽이 (1 − lr)배
    lash = math.radians(w.get("backlash_deg", 0.0)) / 2            # 유격의 반 (바퀴 각도)
    arm, fr_rotor, fr_wheel = mo["J"] / g / g, mo["tf"] / g, w["drive_friction"]
    # 유격 끝에서 이가 맞물린 뒤의 구동계 비틀림(십자축·기어 이·타이어): 용수철 + 감쇠.
    #   drive_tc_ms 만 있으면 출렁임 없이 그 시간에 힘이 서고(감쇠비 1), drive_hz·drive_zeta 가 있으면 그 진동수·감쇠비로 출렁인다.
    zeta = w.get("drive_zeta", 1.0)
    tw = 1.0 / (2 * math.pi * w["drive_hz"] * zeta) if "drive_hz" in w else w.get("drive_tc_ms", 2.0) / 1000.0
    tw = max(tw, 2 * timestep)
    mj = "r" if lash > 0 else "j"
    tendon = "" if lash <= 0 else """  <tendon>
    <fixed name="lash_l" limited="true" range="%.6f %.6f" solreflimit="%.5f %.3f"><joint joint="rl" coef="1"/><joint joint="jl" coef="-1"/></fixed>
    <fixed name="lash_r" limited="true" range="%.6f %.6f" solreflimit="%.5f %.3f"><joint joint="rr" coef="1"/><joint joint="jr" coef="-1"/></fixed>
  </tendon>""" % (-lash, lash, tw, zeta, -lash, lash, tw, zeta)
    # 센서가 달린 앞쪽 팔(긴 빔 끝에 센서 3개 41 g)이 옆으로 휘는 것: 바퀴축 기준 회전 관성의 약 절반이 이 팔에 있어서,
    #   급하게 돌 때 허브(자이로)는 먼저 돌고 팔은 늦게 따라온다. 팔 = arm_x 에 세로축 경첩 + 용수철·감쇠.
    #   arm_hz = 바퀴축 쪽을 붙잡았을 때 팔이 떠는 진동수, arm_zeta = 감쇠비. arm_hz 가 없으면 예전처럼 한 덩어리.
    front_body = f"""
      <body name="front" pos="{{fx}} 0 {fw['radius']}">
        <joint name="jf" type="hinge" axis="0 1 0" armature="2e-7" frictionloss="0.0002"/>
        <inertial pos="0 0 0" mass="{max(mp['front'], 0.001):.5f}" diaginertia="4e-8 6e-8 4e-8"/>
        <geom name="front" type="ellipsoid" size="{fw['radius']} {fw['half_width']} {fw['radius']}" contype="0" conaffinity="0"/>
      </body>"""
    if "arm_hz" in w:
        (Mc, c, I), (Ma, ca, Ia) = mp["base"], mp["arm"]
        xh = w.get("arm_x", 0.07)
        Ih = Ia[2, 2] + Ma * ((ca[0] - xh) ** 2 + ca[1] ** 2) + max(mp["front"], 0.001) * (fw["x"] - xh) ** 2
        wn = 2 * math.pi * w["arm_hz"]
        front_xml = f"""
      <body name="arm" pos="{xh:.5f} 0 0">
        <joint name="arm" type="hinge" axis="0 0 1" stiffness="{Ih * wn * wn:.5f}" damping="{2 * w.get('arm_zeta', 0.1) * Ih * wn:.6f}"/>
        <inertial pos="{ca[0] - xh:.6f} {ca[1]:.6f} {ca[2]:.6f}" mass="{Ma:.6f}" fullinertia="{Ia[0, 0]:.4e} {Ia[1, 1]:.4e} {Ia[2, 2]:.4e} {Ia[0, 1]:.4e} {Ia[0, 2]:.4e} {Ia[1, 2]:.4e}"/>{front_body.format(fx="%.5f" % (fw["x"] - xh)).replace(chr(10), chr(10) + "  ")}
      </body>"""
    else:
        Mc = mp["mass"]
        front_xml = front_body.format(fx=fw["x"])
    soft = 'solref="%.5f 1" solimp="0.5 0.5 0.001"' % w["contact_tc"]
    tyre = 'condim="4" friction="%.4f %.4f %.5f 0.0001 0.0001" %s' % (w["mu_tyre"], w["mu_tyre"], w["torsion"], soft)

    def wheel(name, y):
        if lash > 0:                                               # 회전자(모터 안)와 바퀴를 따로: 유격 안에서는 서로 힘을 못 전함
            joint = f'<joint name="j{name}" type="hinge" axis="0 1 0" frictionloss="{fr_wheel:.5f}"/>'
            rotor = f"""
      <body name="rotor_{name}" pos="0 {y:.5f} {r:.5f}">
        <joint name="r{name}" type="hinge" axis="0 1 0" armature="{arm:.7f}" frictionloss="{fr_rotor:.5f}"/>
        <inertial pos="0 0 0" mass="0.0001" diaginertia="1e-9 1e-9 1e-9"/>
      </body>"""
        else:
            joint = f'<joint name="j{name}" type="hinge" axis="0 1 0" armature="{arm:.7f}" frictionloss="{fr_rotor + fr_wheel:.5f}"/>'
            rotor = ""
        return rotor + f"""
      <body name="wheel_{name}" pos="0 {y:.5f} {r:.5f}">
        {joint}
        <inertial pos="0 0 0" mass="{mp['wheel']:.5f}" diaginertia="{wi['other']:.3g} {wi['axle']:.3g} {wi['other']:.3g}"/>
        <geom name="tyre_{name}" type="ellipsoid" size="{r:.5f} {geo['tyre_half_width']} {r:.5f}" contype="0" conaffinity="0"/>
      </body>"""

    arm_sensor = '\n    <jointpos name="arm" joint="arm"/>' if "arm_hz" in w else ""
    return f"""<mujoco model="{spec['name']}">
  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="0.001" noslip_iterations="5"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05" contype="0" conaffinity="0"/>
    <body name="chassis">
      <freejoint name="root"/>
      <inertial pos="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" mass="{Mc:.6f}" fullinertia="{I[0, 0]:.4e} {I[1, 1]:.4e} {I[2, 2]:.4e} {I[0, 1]:.4e} {I[0, 2]:.4e} {I[1, 2]:.4e}"/>
      <site name="imu" pos="{geo['imu'][0]} {geo['imu'][1]} {geo['imu'][2]}"/>{wheel('l', b)}{wheel('r', -b)}{front_xml}
    </body>
  </worldbody>
  <contact>
    <pair geom1="floor" geom2="tyre_l" {tyre}/>
    <pair geom1="floor" geom2="tyre_r" {tyre}/>
    <pair geom1="floor" geom2="front" condim="3" friction="{w['mu_front']:.4f} {w['mu_front']:.4f} 0.001 0.0001 0.0001" {soft}/>
  </contact>
{tendon}
  <actuator>
    <general name="ml" joint="{mj}l" ctrlrange="-1 1" gainprm="{k * (1 - lr):.6f}" biastype="affine" biasprm="0 0 {bias:.7f}"/>
    <general name="mr" joint="{mj}r" ctrlrange="-1 1" gainprm="{k * (1 + lr):.6f}" biastype="affine" biasprm="0 0 {bias:.7f}"/>
  </actuator>
  <sensor>
    <gyro name="gyro" site="imu"/>
    <velocimeter name="vel" site="imu"/>
    <jointvel name="wl" joint="jl"/>
    <jointvel name="wr" joint="jr"/>
    <jointvel name="ml" joint="{mj}l"/>
    <jointvel name="mr" joint="{mj}r"/>{arm_sensor}
  </sensor>
</mujoco>"""


S_YAW, S_VX, S_VY, S_WL, S_WR, S_ML, S_MR = 2, 3, 4, 6, 7, 8, 9      # sensordata 칸: 자이로 z(rad/s), 앞·옆 속도(m/s), 바퀴 속도(rad/s), 회전자 속도(바퀴 각도 기준)


def layout(spec, w):
    """build_xml() 이 만든 모형에서 관절 값이 놓이는 자리: qpos·qvel 의 칸 번호.
    rl·rr = 모터 회전자(유격이 없는 모형이면 바퀴와 같은 관절), jl·jr = 바퀴. 각도는 모두 바퀴 각도 기준(rad).
    웹용 MuJoCo 는 이름으로 찾는 기능이 다 묶여 있지 않아 번호로 읽는다 (파이썬 쪽은 engine.py 가 이름으로 다시 확인)."""
    lash = w.get("backlash_deg", 0.0) > 0
    order = (["rl", "jl", "rr", "jr"] if lash else ["jl", "jr"]) + (["arm"] if "arm_hz" in w else []) + ["jf"]
    qpos = {n: 7 + i for i, n in enumerate(order)}                 # 0~6 = 몸체 (위치 3 + 자세 4)
    dof = {n: 6 + i for i, n in enumerate(order)}                  # 0~5 = 몸체 (속도 3 + 각속도 3)
    if not lash:
        for a, b in (("rl", "jl"), ("rr", "jr")):
            qpos[a], dof[a] = qpos[b], dof[b]
    return dict(qpos=qpos, dof=dof, gyro_z=S_YAW)


def duties(steer, power=100):
    """완성판 steering_dc 와 같은 식: 조향(−=왼쪽) → (왼쪽, 오른쪽) duty −1..1."""
    s = max(-100, min(100, steer))
    slope = power * 2 / 100
    if s < 0:
        return (slope * s + power) / 100, power / 100
    return power / 100, (-slope * s + power) / 100


# --------------------------------------------------------------------------------------------------------------
# 조립도 읽기 (사양 파일을 다시 만들 때만 씀)
def read_io(path, weights):
    """Studio .io → 부품 표. LDraw 좌표(x 옆, y 아래, z 뒤, 0.4 mm 단위)를 로봇 좌표로 바꾼다."""
    import zipfile
    col = os.path.expanduser("~/Applications/Studio 2.0/ldraw/collider")
    text = zipfile.ZipFile(path).read("model.ldr").decode("utf-8-sig")
    models, cur, root = {}, None, None
    for ln in text.splitlines():
        if ln.startswith("0 FILE"):
            cur = ln[7:].strip().lower()
            models[cur] = []
            root = root or cur
        elif ln.startswith("1 ") and cur is not None:
            p = ln.split()
            v = [float(x) for x in p[2:14]]
            models[cur].append((" ".join(p[14:]).lower(), np.array(v[:3]), np.array(v[3:]).reshape(3, 3)))

    def flat(name, R=np.eye(3), t=np.zeros(3), path=()):
        out = []
        for child, ct, cR in models[name]:
            Rw, tw = R @ cR, R @ ct + t
            out += flat(child, Rw, tw, path + (child,)) if child in models else [(child.replace(".dat", ""), Rw, tw * 0.4, path)]
        return out

    def box(part):                                        # 부품을 감싸는 상자의 중심과 크기 (부품 좌표, mm)
        lo, hi, f = [], [], os.path.join(col, part + ".col")
        if not os.path.exists(f):
            return np.zeros(3), np.zeros(3)
        for ln in open(f, encoding="utf-8", errors="replace"):
            v = ln.split()
            if len(v) >= 17 and v[0] == "9":
                x = [float(q) for q in v[2:17]]
                R, cc, h = np.array(x[:9]).reshape(3, 3), np.array(x[9:12]), np.array(x[12:15])
                lo.append(cc - np.abs(R) @ h); hi.append(cc + np.abs(R) @ h)
        if not lo:
            return np.zeros(3), np.zeros(3)
        lo, hi = np.min(lo, axis=0), np.max(hi, axis=0)
        return (lo + hi) / 2 * 0.4, (hi - lo) * 0.4

    parts = flat(root)
    axle = np.mean([t for n, R, t, _ in parts if n == "2903"], axis=0)
    A = np.array([[0, 0, -1.0], [-1.0, 0, 0], [0, -1.0, 0]])
    wheel_y = float(np.mean([abs((A @ (t - axle))[1]) for n, R, t, _ in parts if n == "2903"])) / 1000.0
    out = []
    for n, R, t, pth in parts:
        cc, size = box(n)
        pos = A @ (R @ cc + t - axle) / 1000.0
        pos[2] += 0.0408
        grp = "/".join(p.replace("submodel group ", "g") for p in pth)
        body = "chassis"
        # 바퀴와 함께 도는 부품: 휠·타이어·바퀴축·12T 기어·풀리·휠을 축에 묶는 핀과 얇은 빔 가운데 바퀴 원판 안에 있는 것
        if n in ("2903", "2902", "55013", "32270", "4185", "43093", "2825") and math.hypot(pos[0], pos[2] - 0.0408) < 0.03 and abs(abs(pos[1]) - wheel_y) < 0.045:
            body = "wheel_l" if pos[1] > 0 else "wheel_r"
        if n == "55889":
            body = "front"
        out.append(dict(part=n, mass_g=weights[n], pos=[round(float(x), 5) for x in pos],
                        box=[round(float(x), 5) for x in np.abs(A) @ (np.abs(R) @ size) / 1000.0], body=body, group=grp))
    return out


def check(spec):
    """기본 점검: 정지 하중, 직진 최고 속도, 느린 회전이 바퀴 속도대로 도는지."""
    import mujoco
    w = mid_world(spec)
    s = summary(spec, w)
    print("가운데 값 월드: 무게 %.0f g · 무게중심 바퀴축 앞 %.1f mm, 높이 %.1f mm · 회전 관성(바퀴축 가운데) %.2e kg·m² + 회전자 몫 %.2e" % (
        s["mass"] * 1000, s["com_x"] * 1000, s["com_z"] * 1000, s["iz_axle"], s["rotor_iz"]))
    print("  식으로 본 값: 앞바퀴 하중 %.2f N · 구동 바퀴 하나 %.2f N · 모터 무부하 %.0f°/s · 최고 속도 %.2f m/s · 멈춤 토크 %.2f N·m" % (
        s["n_front"], s["n_wheel"], s["motor_noload_dps"], s["v_max"], s["stall"]))
    m = mujoco.MjModel.from_xml_string(build_xml(spec, w))
    d = mujoco.MjData(m)
    dt = m.opt.timestep

    def run(sec, l, r):
        d.ctrl[:] = (l, r)
        mujoco.mj_step(m, d, nstep=int(round(sec / dt)))

    run(0.5, 0, 0)
    f = np.zeros(6)
    forces = {}
    for i in range(d.ncon):
        mujoco.mj_contactForce(m, d, i, f)
        forces[m.geom(d.contact[i].geom2).name] = f[0]
    print("  MuJoCo 정지: 하중 %s N · 몸체 높이 변화 %.2f mm" % ({k: round(v, 2) for k, v in forces.items()}, d.qpos[2] * 1000))
    v, t63 = [], None
    for i in range(int(1.5 / dt)):
        run(dt, 1, 1)
        v.append(d.sensordata[S_VX])
    v = np.array(v)
    print("  직진 dc 100: 최고 %.2f m/s (모터 %.0f°/s) · 63%% 도달 %.0f ms" % (
        v[-1], math.degrees(d.sensordata[S_ML]) / spec["geometry"]["gear"], 1000 * dt * int(np.argmax(v >= 0.632 * v[-1]))))
    mujoco.mj_resetData(m, d)
    run(0.5, 0, 0)
    run(1.5, 0.25, 0.45)
    kin = (d.sensordata[S_WR] - d.sensordata[S_WL]) * w["wheel_radius"] / (2 * w["half_track"])
    print("  느린 회전 dc 25/45: 요 %.1f°/s · 바퀴 속도로 계산한 요 %.1f°/s (비 %.3f)" % (
        math.degrees(d.sensordata[S_YAW]), math.degrees(kin), d.sensordata[S_YAW] / kin))
    mujoco.mj_resetData(m, d)
    run(0.5, 0, 0)
    run(1.0, 1, 1)
    y = []
    for ms in (40, 80, 120, 160, 300, 600):
        run(ms / 1000 - (d.time - 1.5), *duties(-100))
        y.append("%dms %.0f" % (ms, math.degrees(d.sensordata[S_YAW])))
    print("  최고 속도에서 조향 −100: 요(°/s) " + " · ".join(y))


def main():
    spec = load_spec()
    if len(sys.argv) > 2 and sys.argv[1] == "--from-io":
        weights = {p["part"]: p["mass_g"] for p in spec["parts"]}
        spec["parts"] = read_io(sys.argv[2], weights)
        print("부품 %d개 · %.1f g — 사양 파일의 parts 를 이 값으로 바꾸려면 --write 를 덧붙일 것" % (len(spec["parts"]), sum(p["mass_g"] for p in spec["parts"])))
        if "--write" in sys.argv:
            json.dump(spec, open(SPEC, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    try:
        check(spec)
    except ImportError as e:
        sys.exit("MuJoCo 가 없는 파이썬입니다 (%s). ~/.venvs/lfsim3d/bin/python 으로 실행하세요." % e)


if __name__ == "__main__":
    main()
