"""
The goal of a live session in which a robot performs one of RoboCasa's atomic tasks.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.doors import OpenMicrowave
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.session_goal import RoboCasaTaskGoal

# %% the task's goal


@pytest.fixture(scope="module")
def open_microwave() -> OpenMicrowave:
    """
    OpenMicrowave with the PandaOmron, its episode composed.
    """
    task = OpenMicrowave(robot=RobotModel.PANDA_OMRON)
    task.compose()
    return task


def test_a_task_goal_is_described_by_the_tasks_instruction(
    open_microwave: OpenMicrowave,
):
    goal = RoboCasaTaskGoal(episode=open_microwave.episode)

    assert goal.description == open_microwave.episode.task.instruction


def test_a_task_goal_is_reached_once_robocasa_finds_the_task_accomplished(
    open_microwave: OpenMicrowave,
):
    episode = open_microwave.episode
    goal = RoboCasaTaskGoal(episode=episode)
    reached_when_composed = goal.is_reached()

    for joint_goal in open_microwave.joint_goals(episode):
        episode.joints.connection(
            joint_goal.joint_name
        ).position = joint_goal.world_position
    episode.judge.mirror.synchronize()

    assert (reached_when_composed, goal.is_reached()) == (False, True)
