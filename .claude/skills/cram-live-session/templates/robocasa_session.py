"""
Template of a live session: the PandaOmron in a RoboCasa task, driven one action at a
time in a physical simulation.
"""

# %% cell setup: a RoboCasa task with the PandaOmron in physics, its goal checked after every cell
# `live_kernel.py start --task NAME --seed N --live-port P` defines the three names first
from __future__ import annotations

import functools
import importlib.util
import logging

from experiments.live_session.session import LiveSession
from experiments.robocasa_atomic_tasks.catalogue import TaskModule
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.session_goal import RoboCasaTaskGoal

logging.basicConfig(level=logging.INFO)
logging.getLogger("physics_simulators").setLevel(logging.WARNING)
logging.getLogger("experiments.robocasa_atomic_tasks.free_space").setLevel(logging.WARNING)

task_name = globals().get("task_name", "OpenMicrowave")
seed = globals().get("seed", 0)
live_port = globals().get("live_port", 8765)

if importlib.util.find_spec("cramera_bridge") is not None:
    from cramera_bridge.coraplex_backend import CoraplexBackendRegistration
    from cramera_bridge.visualization import LiveVisualization

    registration = CoraplexBackendRegistration(
        factory=functools.partial(LiveVisualization, port=live_port)
    )
    registration.__enter__()
    print(f"live view on port {live_port}")
else:
    print("cramera is not installed: no live view")

task = TaskModule.tasks_by_name[task_name](
    robot=RobotModel.PANDA_OMRON, physics=True, seed=seed
)
episode = task.compose()
world = episode.world
robot = episode.robot
arm = episode.arm

# %% cell physics
physics = episode.executed(physics=True)
physics.__enter__()
run = episode.run_steps_in_turn

# %% cell the live session
session = LiveSession(simulation=episode.simulation, goal=RoboCasaTaskGoal(episode=episode))
print(f"{task_name} seed {seed}: {session.goal.description}")
session.take_snapshot(name="composed")
session.report(label="session started")
