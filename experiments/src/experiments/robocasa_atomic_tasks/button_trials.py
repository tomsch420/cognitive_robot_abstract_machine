"""
Trials of the PandaOmron pressing the button of one of RoboCasa's tasks in MuJoCo that
vary how it stands and holds its hand.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field

from experiments.robocasa_atomic_tasks.button_pressing import (
    ButtonPresser,
    PressParameters,
)
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.judge import FixtureStates
from experiments.robocasa_atomic_tasks.tasks import PressTask
from krrood.bounds import Bounds
from krrood.entity_query_language.factories import ConditionType, or_
from krrood.entity_query_language.query.match import Match
from krrood.ormatic.data_access_objects.dao import DataAccessObject
from krrood.parametrization.trials.campaigns import TrialPerformer, TrialSetup
from krrood.parametrization.trials.database import DatabaseTrialStore
from krrood.parametrization.trials.models import TrialModel
from krrood.parametrization.trials.parameter_spaces import ParameterSpace
from krrood.parametrization.trials.records import Trial, TrialMeasurements
from semantic_digital_twin.adapters.multi_sim import MujocoSimulationSnapshot

logger = logging.getLogger(__name__)

# %% what a trial varies by


@dataclass(kw_only=True)
class PressParameterSpace(ParameterSpace[PressParameters]):
    """
    Where the robot may stand and how it may hold its hand.
    """

    stand_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.6, upper=1.15)
    )
    """
    The values of :attr:`PressParameters.stand_distance`.
    """

    stand_offset_to_the_left: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.5, upper=0.6)
    )
    """
    The values of :attr:`PressParameters.stand_offset_to_the_left`.
    """

    stand_turn: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.6, upper=0.6)
    )
    """
    The values of :attr:`PressParameters.stand_turn`.
    """

    downward_tilt: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.3, upper=1.2)
    )
    """
    The values of :attr:`PressParameters.downward_tilt`.
    """

    hand_turn: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-math.pi, upper=math.pi)
    )
    """
    The values of :attr:`PressParameters.hand_turn`.
    """

    def conditions(self, *, parameters: Match[PressParameters]) -> list[ConditionType]:
        return [
            *self.conditions_within(
                value=parameters.stand_distance, bounds=self.stand_distance
            ),
            *self.conditions_within(
                value=parameters.stand_offset_to_the_left,
                bounds=self.stand_offset_to_the_left,
            ),
            *self.conditions_within(
                value=parameters.stand_turn, bounds=self.stand_turn
            ),
            *self.conditions_within(
                value=parameters.downward_tilt, bounds=self.downward_tilt
            ),
            *self.conditions_within(value=parameters.hand_turn, bounds=self.hand_turn),
            or_(*[parameters.hold_base == held for held in (False, True)]),
        ]


# %% what a trial measures


@dataclass(kw_only=True)
class ButtonMeasurements(TrialMeasurements):
    """
    What is measured once the button was pressed, or the press failed.
    """

    task_name: str
    """
    The name of the task tried.
    """

    seed: int
    """
    The seed RoboCasa sampled the episode with.
    """

    button_height: float
    """
    How high above the floor the button is, in meters.
    """

    stand_is_clear: bool
    """
    Whether the robot keeps clear of the kitchen where it was to stand.
    """

    distance_left: float | None
    """
    How far from the button the fingertips ended up, in meters; ``None`` where the robot
    had no clear stand.
    """

    button_is_pressed: bool
    """
    Whether RoboCasa judges the task accomplished, even where a later step failed.
    """

    failure: str | None = None
    """
    The name of the failure the steps ended with, if any.
    """

    failure_message: str | None = None
    """
    The first lines of the failure's message, if any.
    """


@dataclass(kw_only=True)
class ButtonTrial(Trial[PressParameters, ButtonMeasurements]):
    """
    One try of pressing the button, succeeded when RoboCasa judges the task accomplished
    and the hand withdrew.
    """


@dataclass(kw_only=True)
class ButtonTrialModel(TrialModel[ButtonTrial]):
    """
    What the trials tell about how to stand and hold the hand to press a button.
    """


# %% pressing the button


@dataclass(kw_only=True)
class ButtonPerformer(TrialPerformer[PressParameters, ButtonTrial]):
    """
    Presses the button in a physically simulated episode, each time from the same moment
    of the simulation.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    task: PressTask
    """
    The task tried.
    """

    starting_moment: MujocoSimulationSnapshot
    """
    The moment of the simulation every trial starts from.
    """

    starting_fixture_states: FixtureStates
    """
    What RoboCasa's fixtures remember when every trial starts.
    """

    def perform(self, *, parameters: PressParameters) -> ButtonTrial:
        episode = self.episode
        episode.simulation.restore_snapshot(snapshot=self.starting_moment)
        self.starting_fixture_states.restore()
        episode.judge.mirror.synchronize()
        episode.judge.update_fixture_states()
        geom_name = self.task.button_geom(episode)
        presser = ButtonPresser(
            episode=episode, geom_name=geom_name, parameters=parameters
        )
        stand_is_clear = presser.clear_stand() is not None
        failure = presser.press().failure if stand_is_clear else None
        episode.let_physics_run()
        episode.judge.mirror.synchronize()
        button_is_pressed = episode.judge.pass_judgement().accomplished
        trial = ButtonTrial(
            parameters=parameters,
            measurements=ButtonMeasurements(
                task_name=type(self.task).__name__,
                seed=self.task.seed,
                button_height=float(episode.geom_center(geom_name)[2]),
                stand_is_clear=stand_is_clear,
                distance_left=presser.distance_left,
                button_is_pressed=button_is_pressed,
                failure=None if failure is None else type(failure).__name__,
                failure_message=(
                    None
                    if failure is None
                    else " | ".join(str(failure).splitlines()[:3])[:400]
                ),
            ),
            succeeded=stand_is_clear and button_is_pressed and failure is None,
        )
        logger.info("Trial %s", trial)
        return trial


# %% the campaign's setup


@dataclass(kw_only=True)
class ButtonTrialsInADatabase(DatabaseTrialStore[ButtonTrial]):
    """
    Keeps trials of pressing a button in a database of the experiments' ORM interface.
    """

    @property
    def data_access_object_class(self) -> type[DataAccessObject]:
        from experiments.orm.ormatic_interface import ButtonTrialDAO

        return ButtonTrialDAO


@dataclass(kw_only=True)
class ButtonSetup(TrialSetup[PressParameters, ButtonTrial]):
    """
    The PandaOmron in the episode of a task pressing a button, physically simulated in
    MuJoCo.
    """

    database_url: str
    """
    Where the trials are kept.
    """

    task: PressTask
    """
    The task tried.
    """

    @contextmanager
    def performing(self) -> Iterator[ButtonPerformer]:
        episode = self.task.compose()
        with (
            episode.executed(collision_avoidance=True, physics=True),
            episode.allowances.brushing_tolerated(
                robot=episode.robot, tolerance=self.task.touch_tolerance
            ),
        ):
            episode.let_physics_run()
            yield ButtonPerformer(
                episode=episode,
                task=self.task,
                starting_moment=episode.simulation.take_snapshot(),
                starting_fixture_states=FixtureStates(environment=episode.environment),
            )

    def create_store(self) -> ButtonTrialsInADatabase:
        return ButtonTrialsInADatabase(database_url=self.database_url)
