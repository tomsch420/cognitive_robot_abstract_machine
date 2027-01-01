"""
Tests of putting an object into a fixture: taking it from above, carrying it with the
whole body to above a spot inside the fixture, and setting it down there.
"""

from __future__ import annotations

import pytest
from typing_extensions import Iterator

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.exceptions import NothingTouched
from experiments.robocasa_atomic_tasks.into_fixtures import (
    PutIntoAFixtureFromAbove,
)
from experiments.robocasa_atomic_tasks.pick_place import PickPlaceCounterToSink
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.skills import (
    LowerTheToolUntilTouchingAction,
)
from krrood_spatial_math.spatial_types import (
    Point3Dimensional,
)
from .test_sink_actions import SinkOfAnEpisode

# %% the sink of a composed episode asking for an object put into it


@pytest.fixture(scope="module")
def counter_to_sink() -> Iterator[SinkOfAnEpisode]:
    episode = PickPlaceCounterToSink(robot=RobotModel("panda_omron")).compose()
    with episode.executed(physics=True):
        yield SinkOfAnEpisode(
            episode=episode, composed=episode.simulation.take_snapshot()
        )


@pytest.fixture
def sink(counter_to_sink: SinkOfAnEpisode) -> SinkOfAnEpisode:
    counter_to_sink.episode.simulation.restore_snapshot(
        snapshot=counter_to_sink.composed
    )
    return counter_to_sink


def put_into_the_sink(sink: SinkOfAnEpisode) -> PutIntoAFixtureFromAbove:
    """
    :param sink: The sink of an episode asking for an object put into it.
    :return: What puts the object into the sink on the first spot the task offers.
    """
    episode = sink.episode
    task = PickPlaceCounterToSink()
    [spot, *_] = task.spots(episode)
    return PutIntoAFixtureFromAbove(
        episode=episode,
        graspable=episode.graspable(task.picked_object),
        fixture=sink.basin,
        fixture_bodies=episode.fixtures.bodies_of(task.fixture(episode)),
        spot=Point3Dimensional(*spot, reference_frame=episode.world.root),
    )


# %% putting the object into the sink


def test_putting_the_object_into_the_sink_from_above_accomplishes_the_task(
    sink: SinkOfAnEpisode,
):
    episode = sink.episode
    episode.run([sink.lift_the_hand_out()]).raise_if_failed()

    put_into_the_sink(sink).perform()

    episode.judge.mirror.synchronize()
    assert episode.judge.pass_judgement().accomplished


# %% lowering the tool onto nothing


def test_lowering_the_tool_until_touching_fails_where_it_touches_nothing(
    sink: SinkOfAnEpisode,
):
    episode = sink.episode
    episode.run([sink.lift_the_hand_out()]).raise_if_failed()

    outcome = episode.run(
        [
            LowerTheToolUntilTouchingAction(
                arm=episode.arm,
                bodies=list(episode.arm.end_effector.bodies_with_collision),
                others=[sink.basin],
                distance=0.02,
            )
        ]
    )

    assert isinstance(outcome.failure, NothingTouched)
