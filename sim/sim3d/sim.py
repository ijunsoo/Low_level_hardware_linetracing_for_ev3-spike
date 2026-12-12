"""정밀 모드(3D)의 시뮬 본체.

core.Sim(빠른 모드, 평면 2D 모형)에서 '로봇의 운동'만 MuJoCo 3D 모형으로 바꾼 것이다.
센서가 바닥을 보는 방식, 호출마다 드는 시간, 진행·이탈 판정, 주행 기록은 core.Sim 그대로라서
Pybricks 프로그램은 두 모드에서 똑같이 돈다.

  3D 모형이 계산하는 것   몸체(무게·무게중심·관성), 모터(전압 → 토크, 속도가 오르면 줄어듦), 기어 유격과 구동계 비틀림,
                         타이어와 고정 앞바퀴의 마찰·미끄러짐, 자이로(늦음·영점), 명령이 모터에 닿는 지연, 모터 각도
  2D 와 같은 것          컬러센서(보는 넓이·잡음·늦음), 읽기·명령에 드는 시간, 트랙, 완주·이탈 판정
  아직 없는 것           센서 높이가 변할 때의 값 변화(앞이 들릴 때), 장애물과의 충돌(닿으면 2D 처럼 그 자리에서 끝남), 입체 코스

로봇 값은 '월드' 하나다 (robot.Robot.world): 실기 블랙박스에 맞춘 값 묶음 + 그날 조건(마찰·배터리).
프로파일에 "sim3d" 가 있는 로봇만 정밀 모드로 달릴 수 있다 (예: sim/profiles/spike_2x.json).
"""
import math

import core

from . import robot as R
from .engine import (make_engine, T, X, Y, QW, QX, QY, QZ, A_RL, A_JL, A_RR, A_JR, VX, VY, WZ, W_RL, W_JL, W_RR, W_JR, GZ)

PI2 = 2.0 * math.pi


def has_model(params):
    """이 로봇(프로파일)에 3D 모형이 있는가."""
    return bool(params.get("sim3d"))


def _link(params):
    link = params.get("sim3d")
    if not link:
        raise ValueError("this robot has no 3D model for precise mode (its profile has no \"sim3d\" entry)")
    return {"robot": link} if isinstance(link, str) else dict(link)


def robot_of(params):
    return R.load_robot(_link(params)["robot"])


class Sim3D(core.Sim):
    DT = 0.0005             # 물리 스텝 (s). 실기 기록에 맞출 때와 같은 값
    SETTLE_S = 0.3          # 출발 전에 로봇을 바닥에 내려놓고 가만히 두는 시간
    HOLD_KP = 2.9           # hold(): 회전자 각도 오차 1 rad(바퀴 각도 기준)에 거는 duty — 모터축 10°에서 최대. 근사
    HOLD_KD = 0.115         #         회전자 속도 1 rad/s 에 거는 duty
    TIP_COS = 0.5           # 몸체가 60° 넘게 기울면 넘어진 것으로 보고 끝냄 ('crash')

    def __init__(self, params=None, track=None, world=None, engine=None, **kw):
        params = dict(params or core.load_params())
        link = _link(params)
        rb = R.load_robot(link["robot"])
        w = dict(world if world is not None else rb.default_world())
        spec = rb.spec
        # 로봇 편집에서 바꾼 치수는 3D 모형에도 옮긴다 (무게와 무게중심은 그대로). 프로파일의 "sim3d" 에 적힌 값 = 맞춘 모형의 치수
        w["half_track"] *= self._ratio(params, link, "axle_track_mm")
        w["wheel_radius"] *= self._ratio(params, link, "wheel_diameter_mm")
        k = self._ratio(params, link, "gear_ratio")
        if k != 1.0:
            spec = dict(spec, geometry=dict(spec["geometry"], gear=spec["geometry"]["gear"] * k))
        self.world, self.robot3d = w, rb
        self._gear = float(spec["geometry"]["gear"])
        self._mo = R.motor(spec, w)
        # core.Sim 의 것을 그대로 쓰는 값: 명령 지연 줄, 자이로 늦음 줄, 배터리 전압. 2D 운동 모형에만 쓰이는 값은 끈다
        p = dict(params, cmd_lag_ms=float(w.get("cmd_delay_ms", 0.0)), imu_lag_ms=float(w.get("gyro_lag_ms", 0.0)),
                 battery_mv=1000.0 * w["battery_v"], battery_scale=1.0, wheel_wobble=0.0, yaw_delay_ms=0.0)
        super().__init__(p, track, **kw)
        self._gs, self._gb = float(w.get("gyro_scale", 1.0)), float(w.get("gyro_bias", 0.0))
        self._mdir = float(w.get("motor_dir", 0.0))        # 모터가 도는 방향에 따른 세기 차이 (맞춘 값에는 없음. 좌우 치우침의 다른 설명을 시험할 때)
        self.eng = (engine or make_engine)(R.build_xml(spec, w, self.DT), R.layout(spec, w))
        self.eng.step(int(round(self.SETTLE_S / self.DT)), 0.0, 0.0)
        s = self.eng.state.tolist()
        self._t0 = s[T]                                    # 물리 시각 − 시뮬 시각
        self._yaw = math.atan2(2.0 * (s[QW] * s[QZ] + s[QX] * s[QY]), 1.0 - 2.0 * (s[QY] * s[QY] + s[QZ] * s[QZ]))
        a = self.h - self._yaw                             # MuJoCo 좌표 → 트랙 좌표 (돌리고 옮김, m → mm)
        self._c0, self._s0 = math.cos(a), math.sin(a)
        self._ox = self.x - 1000.0 * (self._c0 * s[X] - self._s0 * s[Y])
        self._oy = self.y - 1000.0 * (self._s0 * s[X] + self._c0 * s[Y])
        self._hc = self.h                                  # ±180°에서 끊기지 않게 이어 붙인 방향
        self._a0 = (s[A_RL], s[A_RR], s[A_JL], s[A_JR])    # 출발할 때의 회전자·바퀴 각도
        self._cl = self._cr = 0.0
        self._coast = [False, False]
        self._hold = [None, None]
        self._holding = False
        self._dirty = True
        self._tipped = False
        self._pull()

    @staticmethod
    def _ratio(params, link, key):
        return float(params[key]) / float(link[key]) if link.get(key) and params.get(key) else 1.0

    # ---- 물리 상태 읽기 ----
    def _pull(self):
        s = self.eng.state.tolist()
        tp = s[T] - self._t0
        if getattr(self, "_tp", -1.0) > tp + 1e-9:         # MuJoCo 는 계산이 터지면 스스로 처음 상태로 돌아간다
            raise RuntimeError("precise mode: the 3D physics became unstable (the robot model was reset)")
        self._tp = tp
        qw, qx, qy, qz = s[QW], s[QX], s[QY], s[QZ]
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        d = yaw - self._yaw
        if d > math.pi:
            d -= PI2
        elif d < -math.pi:
            d += PI2
        self._yaw = yaw
        self._hc += d
        c0, s0 = self._c0, self._s0
        self._px = self._ox + 1000.0 * (c0 * s[X] - s0 * s[Y])
        self._py = self._oy + 1000.0 * (s0 * s[X] + c0 * s[Y])
        self._vx = 1000.0 * (c0 * s[VX] - s0 * s[VY])
        self._vy = 1000.0 * (s0 * s[VX] + c0 * s[VY])
        self._wz, self._gz = s[WZ], s[GZ]
        a0 = self._a0
        self._ra = (s[A_RL] - a0[0], s[A_RR] - a0[1])      # 회전자 각도·속도 (바퀴 각도 기준, rad)
        self._rw = (s[W_RL], s[W_RR])
        self.ang_l, self.ang_r = math.degrees(s[A_JL] - a0[2]), math.degrees(s[A_JR] - a0[3])
        self.wl, self.wr = math.degrees(s[W_JL]), math.degrees(s[W_JR])
        if 1.0 - 2.0 * (qx * qx + qy * qy) < self.TIP_COS:
            self._tipped = True

    # ---- 모터 명령 ----
    def _set_motor(self, port, duty, mode):
        self._cmdq.append((self.t + self._cmd_lag, port, duty, mode))

    def set_duty(self, role, physical_duty):
        super().set_duty(role, physical_duty)
        self._dirty = True

    def _controls(self):
        # 모터 상태 → 물리 입력. dc = duty, brake = 0(단자를 이어 전기 제동), coast = 전기 제동도 없음, hold = 그 자리를 붙듦
        self._dirty = False
        out = [0.0, 0.0]
        self._holding = False
        for i, side in enumerate("LR"):
            mode = self._side_mode(side)
            if (mode == "coast") != self._coast[i]:
                self._coast[i] = mode == "coast"
                self.eng.coast(i, self._coast[i])
            if mode == "hold":
                if self._hold[i] is None:
                    self._hold[i] = self._ra[i]
                self._holding = True
            else:
                self._hold[i] = None
                if mode == "dc":
                    out[i] = self._side_fwd(side) / 100.0
        if self._mdir:                                     # 두 모터는 거울처럼 달려 있어, 같은 차이가 왼쪽은 −, 오른쪽은 + 로 나타난다
            out[0] = max(-1.0, min(1.0, out[0] - self._mdir * abs(out[0])))
            out[1] = max(-1.0, min(1.0, out[1] + self._mdir * abs(out[1])))
        self._cl, self._cr = out

    def _hold_duty(self):
        d = [self._cl, self._cr]
        for i in (0, 1):
            if self._hold[i] is not None:
                d[i] = max(-1.0, min(1.0, -self.HOLD_KP * (self._ra[i] - self._hold[i]) - self.HOLD_KD * self._rw[i]))
        self._cl, self._cr = d

    def motor_run(self, port, physical_speed):
        """run(speed) 근사: 짐 없이 그 속도로 돌 때의 duty (닫힌 제어 아님)."""
        mo, wm = self._mo, math.radians(abs(physical_speed))
        duty = (mo["kkr"] * wm + mo["tf"]) / (mo["ktr"] * mo["V"]) if wm > 0 else 0.0
        self.motor_dc(port, math.copysign(100.0 * min(1.0, duty), physical_speed))

    def motor_angle_phys(self, port):
        # 모터축 각도 = 회전자 각도 ÷ 기어 (유격만큼 바퀴와 어긋날 수 있음)
        self.charge("motor_read")
        side, mount = self._motors[port]
        i = 0 if side == 'L' else 1
        return math.degrees(self._ra[i] + self._rw[i] * (self.t - self._tp)) / self._gear * mount

    def motor_speed_phys(self, port):
        self.charge("motor_read")
        side, mount = self._motors[port]
        return math.degrees(self._rw[0 if side == 'L' else 1]) / self._gear * mount

    # ---- 자이로 ----
    def _imu_rate_now(self):
        # 읽는 값 = 배율 × 실제 회전 속도 + 영점 (늦음은 core.Sim 의 imu_lag 줄이 맡는다)
        return self._gs * math.degrees(self._gz) + self._gb

    # ---- 운동 ----
    def _move(self, dt):
        t1 = self.t + dt
        q, DT, eng = self._cmdq, self.DT, self.eng
        while self._tp + DT <= t1 + 1e-9:
            tp = self._tp
            while q and q[0][0] <= tp + 1e-9:              # 이 스텝이 시작되기 전에 모터에 닿은 명령
                _, pt, d, m = q.popleft()
                self._mphys[pt] = d
                self._mmode[pt] = m
                self._dirty = True
            if self._dirty:
                self._controls()
            if self._holding:
                n = 1
                self._hold_duty()
            else:
                n = int((t1 - tp) / DT + 1e-6)             # t1 까지 들어가는 스텝 수
                if q:                                      # 다음 명령이 닿기 전까지만
                    n = min(n, max(1, int(math.ceil((q[0][0] - tp) / DT - 1e-6))))
            eng.step(max(1, n), self._cl, self._cr)
            self._pull()
        self.t = t1
        e = t1 - self._tp                                  # 마지막 물리 스텝 뒤로 흐른 시간(< DT)은 지금 속도로 이어 감
        self.x = self._px + self._vx * e
        self.y = self._py + self._vy * e
        self.h = self._hc + self._wz * e
        if self._tipped:
            self._finish("crash")

    def _finish(self, reason):
        first = self.result is None
        try:
            super()._finish(reason)
        finally:
            if first and self.result is not None:
                self.result["physics"] = "3d"

    def close(self):
        self.eng.close()


def make_sim(params, track=None, precise=False, world=None, **kw):
    """빠른 모드(core.Sim) 또는 정밀 모드(Sim3D). world 는 정밀 모드의 값 묶음 (없으면 그 로봇의 기본 월드)."""
    if precise:
        return Sim3D(params, track, world=world, **kw)
    return core.Sim(params, track, **kw)
