"""
RoboCasa's CloseOven task performed by the PandaOmron in MuJoCo.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.doors import CloseOven
from experiments.robocasa_atomic_tasks.robots import RobotModel

# %% swinging the oven door shut


@pytest.mark.parametrize("seed", [0, 3])
def test_the_panda_omron_swings_the_oven_door_shut_in_physics(seed: int):
    task = CloseOven(robot=RobotModel.PANDA_OMRON, physics=True, seed=seed)

    assert task.run()
