"""
RoboCasa's sink tasks performed by the PandaOmron in MuJoCo.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.sink import (
    AdjustWaterTemperature,
    SinkTask,
    TurnOffSinkFaucet,
    TurnOnSinkFaucet,
    TurnSinkSpout,
)

# %% the sink tasks


@pytest.mark.parametrize(
    "task_type",
    [TurnOnSinkFaucet, TurnOffSinkFaucet, AdjustWaterTemperature, TurnSinkSpout],
)
def test_the_panda_omron_accomplishes_the_sink_task_in_physics(
    task_type: type[SinkTask],
):
    task = task_type(robot=RobotModel.PANDA_OMRON, physics=True, seed=0)

    assert task.run()
