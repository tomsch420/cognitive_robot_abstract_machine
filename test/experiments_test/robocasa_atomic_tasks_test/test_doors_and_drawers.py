"""
Tests of the PandaOmron moving the doors and drawers of RoboCasa's kitchen in MuJoCo.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.doors import (
    CloseFridge,
    OpenFridge,
    OpenToasterOvenDoor,
)
from experiments.robocasa_atomic_tasks.drawer import CloseDrawer, OpenFridgeDrawer
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask

# %% moving a door or drawer all the way


@pytest.mark.parametrize(
    "task_type",
    [CloseDrawer, CloseFridge, OpenFridge, OpenFridgeDrawer, OpenToasterOvenDoor],
)
def test_the_panda_omron_moves_the_door_or_drawer(task_type: type[DoorShareTask]):
    task = task_type(robot=RobotModel.PANDA_OMRON, physics=True, seed=0)

    assert task.run()


# %% brushing what stands around


def test_a_brush_is_tolerated_only_within_the_context():
    episode = OpenFridge(robot=RobotModel.PANDA_OMRON, physics=True, seed=0).compose()
    hand = episode.arm.end_effector.bodies_with_collision[0]
    [joint_name, *_] = episode.environment.fxtr.door_joint_names
    door = episode.joints.connection(joint_name).child
    collision_manager = episode.world.collision_manager
    tolerance = 0.01

    with episode.allowances.brushing_tolerated(
        robot=episode.robot, tolerance=tolerance
    ):
        within = collision_manager.get_violated_distance(body_a=hand, body_b=door)

    assert within == -tolerance
    assert collision_manager.get_violated_distance(body_a=hand, body_b=door) == 0.0
