"""
Tests of the actions at the sink: lifting the hand out of the basin and turning the
faucet on with one finger, and the preconditions that refuse them.
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest
from typing_extensions import Iterator

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.exceptions import PreconditionsNotMet
from experiments.robocasa_atomic_tasks.robocasa_names import SinkJoint
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.sink import SinkActions, TurnOnSinkFaucet
from semantic_digital_twin.adapters.multi_sim import MujocoSimulationSnapshot

# %% the sink of a composed episode


@dataclass(kw_only=True)
class SinkOfAnEpisode(SinkActions):
    """
    The actions at the sink of an episode, in a physical simulation, and the moment it
    was composed in.
    """

    composed: MujocoSimulationSnapshot
    """
    The simulation as it was right after the episode was composed.
    """


@pytest.fixture(scope="module")
def composed_sink() -> Iterator[SinkOfAnEpisode]:
    episode = TurnOnSinkFaucet(robot=RobotModel("panda_omron")).compose()
    with episode.executed(physics=True):
        yield SinkOfAnEpisode(
            episode=episode, composed=episode.simulation.take_snapshot()
        )


@pytest.fixture
def sink(composed_sink: SinkOfAnEpisode) -> SinkOfAnEpisode:
    composed_sink.episode.simulation.restore_snapshot(snapshot=composed_sink.composed)
    return composed_sink


# %% lifting the hand out of the sink


def test_lifting_the_hand_out_of_the_sink_leaves_it_outside_the_basin(
    sink: SinkOfAnEpisode,
):
    assert sink.hand_is_in_the_basin

    outcome = sink.episode.run([sink.lift_the_hand_out()])

    assert outcome.succeeded
    assert not sink.hand_is_in_the_basin


def test_lifting_the_hand_out_is_refused_once_it_is_out(sink: SinkOfAnEpisode):
    sink.episode.run([sink.lift_the_hand_out()]).raise_if_failed()

    outcome = sink.episode.run([sink.lift_the_hand_out()])

    assert isinstance(outcome.failure, PreconditionsNotMet)


# %% turning the faucet on


def test_turning_the_faucet_on_once_the_hand_is_out_makes_the_water_run(
    sink: SinkOfAnEpisode,
):
    sink.episode.run([sink.lift_the_hand_out()]).raise_if_failed()

    outcome = sink.episode.run([sink.turn_on_the_faucet()])

    assert outcome.succeeded
    sink.episode.judge.mirror.synchronize()
    assert sink.episode.judge.pass_judgement().accomplished


def test_turning_the_faucet_on_with_the_lever_swung_to_hot_makes_the_water_run(
    sink: SinkOfAnEpisode,
):
    sink.connection(
        joint=SinkJoint.TEMPERATURE_HANDLE
    ).position = sink.episode.joints.world_position_along_range(
        sink.joint_name(joint=SinkJoint.TEMPERATURE_HANDLE), 1.0
    )
    sink.episode.run([sink.lift_the_hand_out()]).raise_if_failed()

    outcome = sink.episode.run([sink.turn_on_the_faucet()])

    assert outcome.succeeded
    sink.episode.judge.mirror.synchronize()
    assert sink.episode.judge.pass_judgement().accomplished


def test_turning_the_faucet_on_is_refused_while_the_hand_is_in_the_sink(
    sink: SinkOfAnEpisode,
):
    outcome = sink.episode.run([sink.turn_on_the_faucet()])

    assert isinstance(outcome.failure, PreconditionsNotMet)


def test_turning_the_faucet_on_is_refused_while_the_water_runs(
    sink: SinkOfAnEpisode,
):
    sink.episode.run([sink.lift_the_hand_out()]).raise_if_failed()
    sink.episode.run([sink.turn_on_the_faucet()]).raise_if_failed()

    outcome = sink.episode.run([sink.turn_on_the_faucet()])

    assert isinstance(outcome.failure, PreconditionsNotMet)
