"""정밀 모드(3D 물리): 로봇의 운동을 MuJoCo 3D 모형으로 계산한다. 빠른 모드(core.Sim, 평면 2D)와 같은 프로그램이 그대로 돈다.

  robot.py    로봇 사양 → MuJoCo 모형, 실기 기록에 맞춘 값 묶음(월드)
  engine.py   MuJoCo 를 부르는 층 (파이썬의 mujoco 패키지 · 브라우저의 웹용 MuJoCo)
  sim.py      Sim3D = core.Sim 에서 운동 계산만 3D 로 바꾼 본체
  ranges.py   여러 월드로 달린 결과를 범위로 묶기
  data/       로봇 사양(spike_2x.json)과 맞춘 결과(spike_2x_fit.json)

  import sim3d
  sim = sim3d.make_sim(params, track, precise=True)             # params = "sim3d" 가 있는 프로파일 (예: spike_2x)
  sim = sim3d.make_sim(params, track, precise=True, world=sim3d.robot_of(params).world(3))
"""
from .engine import backend                                    # noqa: F401
from .ranges import summarize                                  # noqa: F401
from .robot import load_robot                                  # noqa: F401
from .sim import Sim3D, has_model, make_sim, robot_of          # noqa: F401
