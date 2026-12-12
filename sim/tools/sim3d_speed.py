#!/usr/bin/env python3
"""정밀 모드(3D) 준비: 이 컴퓨터에서 3D 물리가 로봇 하나를 얼마나 빨리 계산하나.

  ~/.venvs/lfsim3d/bin/python       sim/tools/sim3d_speed.py cpu                    MuJoCo 본체 (CPU)
  ~/.venvs/lfsim3d-jax/bin/python   sim/tools/sim3d_speed.py mjx [대수] [스텝]       MuJoCo의 JAX판. CPU로 강제하려면 앞에 JAX_PLATFORMS=cpu
  ~/.venvs/lfsim3d-torch/bin/python sim/tools/sim3d_speed.py mjt cpu|mps [대수] [스텝]  mujoco-torch (MuJoCo의 PyTorch 포팅)

로봇은 physics_check.py의 간단한 모형(바퀴 2개 + 볼캐스터, 2배 기어)이다.
측정은 하나씩 따로 돌릴 것. 동시에 돌리면 서로 방해해서 숫자가 달라진다.
2026-12-12 맥 M4(10코어) 결과는 docs/SIM3D_DESIGN.ko.md 3.7절.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import physics_check as PC  # noqa: E402


def robot_xml(simple=False):
    A, _ = PC.motors()
    xml = PC.mujoco_robot(A, 2.0, 0.25, 0.0, 1.0)
    if simple:   # 포팅판에 없는 것(평면-원통 충돌)을 피하려고 바퀴를 공으로
        xml = xml.replace('type="cylinder" size="0.04 0.008" euler="90 0 0"', 'type="sphere" size="0.04"').replace('condim="4"', 'condim="3"')
    return xml


def steer_ctrl(steer):
    """조향 -1..1 → (왼쪽, 오른쪽) 모터 명령. 안쪽 바퀴를 줄인다."""
    inner = 1.0 - 1.2 * np.abs(steer)
    one = np.ones_like(steer)
    return np.where(steer[..., None] < 0, np.stack([inner, one], -1), np.stack([one, inner], -1))


def run_cpu():
    import mujoco
    from mujoco import rollout
    nth = os.cpu_count()
    full, ctrl_spec = mujoco.mjtState.mjSTATE_FULLPHYSICS, int(mujoco.mjtState.mjSTATE_CTRL)
    print("MuJoCo %s · 코어 %d개" % (mujoco.__version__, nth))
    for dt in (0.0005, 0.001, 0.002):
        m = mujoco.MjModel.from_xml_string(robot_xml())
        m.opt.timestep = dt
        d = mujoco.MjData(m)
        T = 20.0
        n = int(T / dt)
        rng = np.random.default_rng(0)
        u = np.repeat(steer_ctrl(rng.uniform(-1, 1, size=n // int(0.3 / dt) + 1)), int(0.3 / dt), axis=0)[:n]
        # 1) 코어 1개, 제어 주기 1.5 ms마다 파이썬으로 돌아옴 (프로그램이 도는 자리)
        k = max(1, int(round(0.0015 / dt)))
        t0 = time.perf_counter()
        for i in range(0, n, k):
            d.ctrl[:] = u[i]
            mujoco.mj_step(m, d, nstep=k)
        one = T / (time.perf_counter() - t0)
        # 2) 여러 코어, 수천 대를 결정 1번(5 ms)씩 끊어서 (탐색·학습이 도는 자리)
        K = max(1, int(round(0.005 / dt)))
        datas = [mujoco.MjData(m) for _ in range(nth)]
        mujoco.mj_resetData(m, d)
        s0 = np.zeros(mujoco.mj_stateSize(m, full))
        mujoco.mj_getState(m, d, s0, full)
        nb, ndec = 4096, 60
        st = np.tile(s0, (nb, 1))
        kw = dict(nstep=K, control_spec=ctrl_spec, persistent_pool=True)
        rollout.rollout(m, datas, st, np.ones((nb, 1, 2)), **kw)
        t0 = time.perf_counter()
        for _ in range(ndec):
            out, _ = rollout.rollout(m, datas, st, steer_ctrl(rng.uniform(-1, 1, size=nb))[:, None, :], **kw)
            st = out[:, -1, :]
        t = time.perf_counter() - t0
        print("스텝 %.1f ms | 코어 1개: 실제 시간의 %4.0f배 | 코어 %d개 %d대: 결정 %7.0f/초 · 물리 %8.0f 스텝/초 · 로봇 시간 %5.0f초/초 | 값 정상 %s" % (
            dt * 1000, one, nth, nb, nb * ndec / t, nb * ndec * K / t, nb * ndec * K * dt / t, bool(np.isfinite(st).all())), flush=True)
    rollout.shutdown_persistent_pool()


def run_mjx(nb, nstep):
    import mujoco
    import jax
    import jax.numpy as jnp
    from mujoco import mjx
    m = mujoco.MjModel.from_xml_string(robot_xml())
    m.opt.timestep = 0.001
    print("MJX · JAX %s · 장치 %s · %d대 × %d스텝" % (jax.__version__, jax.default_backend(), nb, nstep), flush=True)
    try:
        mx = mjx.put_model(m)
        dx = mjx.make_data(mx)

        def roll(ctrl):
            d, _ = jax.lax.scan(lambda d, _: (mjx.step(mx, d), None), dx.replace(ctrl=ctrl), None, length=nstep)
            return d.qpos

        f = jax.jit(jax.vmap(roll))
        c = jnp.asarray(np.random.default_rng(0).uniform(0.3, 1.0, size=(nb, 2)).astype(np.float32))
        np.asarray(f(c))
        t0 = time.perf_counter()
        q = np.asarray(f(c * 0.99))
        t = time.perf_counter() - t0
    except Exception as e:  # 맥 GPU(Metal)에서는 여기서 멈춘다
        sys.exit("실패: %s %s" % (type(e).__name__, str(e).replace("\n", " ")[:300]))
    print("물리 %.0f 스텝/초 · 로봇 시간 %.1f초/초 | 값 정상 %s" % (nb * nstep / t, nb * nstep * 0.001 / t, bool(np.isfinite(q).all())))


def run_mjt(dev, nb, nstep):
    import mujoco
    import torch
    import mujoco_torch
    from mujoco_torch._src import scan
    f32 = dev == "mps"          # MPS에는 64비트 실수가 없다
    m = mujoco.MjModel.from_xml_string(robot_xml(simple=True))
    m.opt.timestep = 0.001
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER   # 0.2.0의 implicitfast는 이 모형에서 오류
    print("mujoco-torch · torch %s · MuJoCo %s · 장치 %s · %d대 × %d스텝" % (torch.__version__, mujoco.__version__, dev, nb, nstep), flush=True)
    if f32:
        # 0.2.0은 MPS로 옮길 때 안쪽 64비트 캐시에서 멈춘다. 여기서만 32비트로 바꿔 넘긴다 (라이브러리 파일은 그대로).
        def to32(o, device):
            if isinstance(o, torch.Tensor):
                return (o.to(torch.float32) if o.dtype == torch.float64 else o).to(device)
            if isinstance(o, scan._DeviceCachedTensor):
                return to32(o._cpu, device)
            if isinstance(o, dict):
                return {k: to32(v, device) for k, v in o.items()}
            if isinstance(o, (tuple, list)):
                return type(o)(to32(v, device) for v in o)
            return o
        scan._resolve_cached_tensors = to32
    dtype = torch.float32 if f32 else torch.float64
    try:
        mx = mujoco_torch.device_put(m, dtype=dtype)
        dx = mujoco_torch.make_data(mx)
        if f32:
            dx = dx.apply(lambda t: t.to(torch.float32) if t.dtype == torch.float64 else t)
        mx, dx = mx.to(dev), dx.to(dev)
        db = dx.expand(nb).clone()
        db.ctrl = torch.tensor(np.random.default_rng(0).uniform(0.3, 1.0, size=(nb, 2)), dtype=dtype, device=dev)
        f = torch.vmap(lambda d: mujoco_torch.step(mx, d))
        db = f(db)
        t0 = time.perf_counter()
        for _ in range(nstep):
            db = f(db)
        q = db.qpos.detach().cpu().numpy()
        t = time.perf_counter() - t0
    except Exception as e:
        sys.exit("실패: %s %s" % (type(e).__name__, str(e).replace("\n", " ")[:300]))
    print("물리 %.0f 스텝/초 · 로봇 시간 %.1f초/초 | 값 정상 %s" % (nb * nstep / t, nb * nstep * 0.001 / t, bool(np.isfinite(q).all())))


if __name__ == "__main__":
    a = sys.argv[1:]
    if not a or a[0] not in ("cpu", "mjx", "mjt"):
        sys.exit(__doc__)
    try:
        if a[0] == "cpu":
            run_cpu()
        elif a[0] == "mjx":
            run_mjx(int(a[1]) if len(a) > 1 else 1024, int(a[2]) if len(a) > 2 else 200)
        else:
            run_mjt(a[1] if len(a) > 1 else "cpu", int(a[2]) if len(a) > 2 else 8192, int(a[3]) if len(a) > 3 else 10)
    except ImportError as e:
        sys.exit("이 파이썬에는 필요한 패키지가 없습니다 (%s). 파일 맨 위의 실행 방법을 보세요." % e)
