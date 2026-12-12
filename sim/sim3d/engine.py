"""정밀 모드(3D): MuJoCo 를 부르는 얇은 층.

같은 MJCF 글(robot.build_xml)을 받아 같은 값을 돌려주는 두 가지:
  NativeEngine  파이썬의 mujoco 패키지 (pip install mujoco)
  JsEngine      브라우저의 웹용 MuJoCo(@mujoco/mujoco) — web/worker.js 가 만들어 둔 mjBridge 를 Pyodide 에서 부른다

쓰는 법
  eng = make_engine(xml, layout)      # layout = robot.layout(spec, world)
  eng.step(n, left, right)            # 물리 스텝 n번. left·right = 모터 duty −1..1 (앞으로 +)
  eng.state                           # 길이 N_STATE 의 숫자열 (아래 칸 이름)
  eng.coast(side, True)               # 모터를 풀어 둠(전기 제동 없음). side 0 = 왼쪽, 1 = 오른쪽
"""
import numpy as np

# state 칸: 시각(s) · 몸체 위치(m) · 몸체 자세(쿼터니언 w x y z) · 회전자·바퀴 각도(rad, 바퀴 각도 기준)
#           · 몸체 속도(m/s, 바닥 좌표) · 몸체 z축 각속도 · 회전자·바퀴 각속도(rad/s) · 자이로 z(rad/s)
(T, X, Y, Z, QW, QX, QY, QZ, A_RL, A_JL, A_RR, A_JR, VX, VY, WZ, W_RL, W_JL, W_RR, W_JR, GZ) = range(20)
N_STATE = 20
JOINTS = ("rl", "jl", "rr", "jr")


def picks(layout):
    """state 를 채울 때 qpos·qvel 에서 집어 올 칸 번호."""
    qi = list(range(7)) + [layout["qpos"][j] for j in JOINTS]
    vi = [0, 1, 5] + [layout["dof"][j] for j in JOINTS]
    return qi, vi


class NativeEngine:
    def __init__(self, xml, layout):
        import mujoco
        self._mj = mujoco
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        qi, vi = picks(layout)
        for j in JOINTS:                                    # 번호로 읽는 자리가 이름으로 찾은 자리와 같은지
            name = j if mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j) >= 0 else "j" + j[1]
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if self.m.jnt_qposadr[jid] != layout["qpos"][j] or self.m.jnt_dofadr[jid] != layout["dof"][j]:
                raise RuntimeError("sim3d: joint %s is not where robot.layout() says" % j)
        self._qi, self._vi, self._gz = np.array(qi), np.array(vi), int(layout["gyro_z"])
        self._gain = self.m.actuator_gainprm[:, 0].copy()
        self._bias = self.m.actuator_biasprm[:, 2].copy()
        self.state = np.zeros(N_STATE)
        self._read()

    def _read(self):
        s, d = self.state, self.d
        s[T] = d.time
        s[X:VX] = d.qpos[self._qi]
        s[VX:GZ] = d.qvel[self._vi]
        s[GZ] = d.sensordata[self._gz]

    def step(self, n, left, right):
        self.d.ctrl[0] = left
        self.d.ctrl[1] = right
        self._mj.mj_step(self.m, self.d, n)
        self._read()

    def coast(self, side, on):
        self.m.actuator_gainprm[side, 0] = 0.0 if on else self._gain[side]
        self.m.actuator_biasprm[side, 2] = 0.0 if on else self._bias[side]

    def close(self):
        pass


class JsEngine:
    """브라우저: web/worker.js 의 mjBridge (같은 버전의 MuJoCo 를 WebAssembly 로 돌림)."""

    def __init__(self, xml, layout):
        import js
        from pyodide.ffi import to_js
        self._b = js.mjBridge
        qi, vi = picks(layout)
        self._h = self._b.create(xml, to_js(qi), to_js(vi), int(layout["gyro_z"]))
        self.state = np.zeros(N_STATE)
        self._b.state(self._h).assign_to(self.state)

    def step(self, n, left, right):
        self._b.step(self._h, n, left, right).assign_to(self.state)

    def coast(self, side, on):
        self._b.coast(self._h, side, bool(on))

    def close(self):
        if self._h is not None:
            self._b.free(self._h)
            self._h = None


def backend():
    """쓸 수 있는 MuJoCo: 'native' · 'js' · None."""
    try:
        import mujoco  # noqa: F401
        return "native"
    except ImportError:
        pass
    try:
        import js
        return "js" if hasattr(js, "mjBridge") else None
    except ImportError:
        return None


def make_engine(xml, layout):
    b = backend()
    if b == "native":
        return NativeEngine(xml, layout)
    if b == "js":
        return JsEngine(xml, layout)
    raise RuntimeError("precise mode needs MuJoCo: run with a Python that has it (pip install mujoco), "
                       "e.g. ~/.venvs/lfsim3d/bin/python")
