"""
Tests of turning a stove's knob, taking it again where the hand slips off it.
"""

from __future__ import annotations

from dataclasses import replace

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.exceptions import KnobNotTurned
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.stove import LowerHeat, TurnOffStove

# %% turning the knob of a composed episode


@pytest.mark.parametrize("seed", [0, 1])
def test_a_knob_is_turned_off_however_its_bar_stands(seed: int):
    task = TurnOffStove(robot=RobotModel.PANDA_OMRON, physics=True, seed=seed)

    assert task.run()


def test_the_heat_under_the_kettle_is_lowered():
    task = LowerHeat(robot=RobotModel.PANDA_OMRON, physics=True, seed=0)

    assert task.run()


def test_a_knob_the_fingers_close_on_towards_the_kitchen_is_taken_tilted():
    task = TurnOffStove(robot=RobotModel.PANDA_OMRON, physics=True, seed=1)

    turner = task.turner(episode=task.compose())

    assert turner.parameters == task.tilted_hold


def test_a_knob_the_fingers_close_on_sideways_is_taken_straight():
    task = TurnOffStove(robot=RobotModel.PANDA_OMRON, physics=True, seed=0)

    turner = task.turner(episode=task.compose())

    assert turner.parameters == task.straight_hold


def test_a_knob_no_hold_turned_is_reported():
    task = TurnOffStove(robot=RobotModel.PANDA_OMRON, physics=True, seed=1)
    episode = task.compose()
    turner = replace(task.turner(episode=episode), maximum_number_of_holds=0)

    with episode.executed(collision_avoidance=True, physics=True):
        with pytest.raises(KnobNotTurned):
            turner.turn()
