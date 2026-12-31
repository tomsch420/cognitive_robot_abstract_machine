"""
Trials of the PandaOmron turning the knob of one of RoboCasa's stove tasks in MuJoCo
that vary which steps the robot takes, in which order, as well as their parameters.
"""

from __future__ import annotations

import itertools
import logging
import math
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from enum import Enum, auto

import numpy as np

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.knob_turning import (
    BackTheBaseOff,
    KnobParameters,
    KnobStep,
    KnobTurner,
    LetGoOfTheKnob,
    ParkTheArms,
    ReachTheKnob,
    TakeHoldOfTheKnob,
    TurnTheKnob,
    WithdrawTheHand,
)
from experiments.robocasa_atomic_tasks.stove import StoveKnobTask
from krrood.bounds import Bounds
from krrood.entity_query_language.factories import ConditionType, or_
from krrood.entity_query_language.query.match import Match
from krrood.ormatic.data_access_objects.dao import DataAccessObject
from krrood.parametrization.model_registries import UniformPriorRegistry
from krrood.parametrization.trials.campaigns import TrialPerformer, TrialSetup
from krrood.parametrization.trials.database import DatabaseTrialStore
from krrood.parametrization.trials.models import TrialModel
from krrood.parametrization.trials.parameter_spaces import (
    ParameterSource,
    ParameterSpace,
)
from krrood.parametrization.trials.records import TrialMeasurements
from krrood.parametrization.trials.steps import (
    ParametersWithSteps,
    TrialWithSteps,
)
from krrood.parametrization.trials.structure_campaigns import StructureSpace
from semantic_digital_twin.adapters.multi_sim import MujocoSimulationSnapshot

logger = logging.getLogger(__name__)

# %% what a trial varies by


@dataclass(kw_only=True)
class KnobParametersWithSteps(ParametersWithSteps[KnobParameters, KnobStep]):
    """
    What turning a knob is tried with.
    """


@dataclass(kw_only=True)
class KnobParameterSpace(ParameterSpace[KnobParameters]):
    """
    Where the robot may stand and how it may take the knob.
    """

    stand_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.62, upper=0.86)
    )
    """
    The values of :attr:`KnobParameters.stand_distance`.
    """

    stand_offset_to_the_left: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.3, upper=0.5)
    )
    """
    The values of :attr:`KnobParameters.stand_offset_to_the_left`.
    """

    approach_tilt: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.0, upper=math.pi / 3)
    )
    """
    The values of :attr:`KnobParameters.approach_tilt`.
    """

    grasp_height: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.0, upper=0.014)
    )
    """
    The values of :attr:`KnobParameters.grasp_height`.
    """

    def conditions(self, *, parameters: Match[KnobParameters]) -> list[ConditionType]:
        return [
            *self.conditions_within(
                value=parameters.grasp_height, bounds=self.grasp_height
            ),
            *self.conditions_within(
                value=parameters.stand_distance, bounds=self.stand_distance
            ),
            *self.conditions_within(
                value=parameters.stand_offset_to_the_left,
                bounds=self.stand_offset_to_the_left,
            ),
            *self.conditions_within(
                value=parameters.approach_tilt, bounds=self.approach_tilt
            ),
            or_(
                *[
                    parameters.hand_turned_around == turned_around
                    for turned_around in (False, True)
                ]
            ),
        ]


@dataclass(kw_only=True)
class KnobStructureSpace(StructureSpace[KnobParametersWithSteps]):
    """
    The ways of turning a knob that may be tried.
    """

    parameter_space: KnobParameterSpace = field(default_factory=KnobParameterSpace)
    """
    Where the robot may stand and how it may take the knob.
    """

    minimum_number_of_steps: int = 3
    """
    Reaching, taking hold and turning at least.
    """

    maximum_number_of_steps: int = 11
    """
    As many as :attr:`ScriptChange.TURN_REPEATED` makes of the script.
    """

    clearance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.05, upper=0.25)
    )
    """
    The values of :attr:`ReachTheKnob.clearance` and
    :attr:`TakeHoldOfTheKnob.approach_clearance`.
    """

    share_of_the_way: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.8, upper=1.0)
    )
    """
    The values of :attr:`TurnTheKnob.share_of_the_way`.
    """

    withdrawal: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.05, upper=0.3)
    )
    """
    The values of :attr:`WithdrawTheHand.distance`.
    """

    backing_off: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.1, upper=0.4)
    )
    """
    The values of :attr:`BackTheBaseOff.distance`.
    """

    def step_conditions(self, *, step: Match[KnobStep]) -> list[ConditionType]:
        within = ParameterSpace.conditions_within
        kind = step._type_
        if issubclass(kind, ReachTheKnob):
            return within(value=step.clearance, bounds=self.clearance)
        if issubclass(kind, TakeHoldOfTheKnob):
            return within(value=step.approach_clearance, bounds=self.clearance)
        if issubclass(kind, TurnTheKnob):
            return within(value=step.share_of_the_way, bounds=self.share_of_the_way)
        if issubclass(kind, WithdrawTheHand):
            return within(value=step.distance, bounds=self.withdrawal)
        if issubclass(kind, BackTheBaseOff):
            return within(value=step.distance, bounds=self.backing_off)
        return []


# %% the first trials, near what the robot does already


class ScriptChange(Enum):
    """
    How the steps of a script are changed.
    """

    NOTHING = auto()
    """
    The steps stay as they are.
    """

    STEP_DROPPED = auto()
    """
    One step is left out.
    """

    STEP_ADDED = auto()
    """
    A step of any kind follows one of the steps.
    """

    NEIGHBOURS_SWAPPED = auto()
    """
    One step and the next change places.
    """

    TURN_REPEATED = auto()
    """
    The knob is taken, turned and let go of a second time.
    """


@dataclass(kw_only=True)
class ChangedScripts(ParameterSource[KnobParametersWithSteps]):
    """
    A script of steps, each time as it is or with one step dropped, added or swapped
    with the next, in equal shares, and with every parameter drawn uniformly.
    """

    structure_space: KnobStructureSpace = field(default_factory=KnobStructureSpace)
    """
    The values the parameters are drawn from.
    """

    script: tuple[type[KnobStep], ...] = (
        ReachTheKnob,
        TakeHoldOfTheKnob,
        TurnTheKnob,
        LetGoOfTheKnob,
        WithdrawTheHand,
        ParkTheArms,
    )
    """
    The steps the script takes, by default those the task's own solution takes; the last
    one ends the script and is never repeated.
    """

    number_of_draws: int = 40
    """
    How many parameters to draw.
    """

    draw_seed: int = 0
    """
    Seeds the draws, so the same source draws the same parameters.
    """

    def changed_script(
        self, *, change: ScriptChange, generator: np.random.Generator
    ) -> tuple[type[KnobStep], ...]:
        """
        :param change: How the script is changed.
        :param generator: Where the draws come from.
        :return: The changed script, the place of the change drawn.
        """
        steps = list(self.script)
        place = int(generator.integers(len(steps)))
        match change:
            case ScriptChange.STEP_DROPPED:
                del steps[place]
            case ScriptChange.STEP_ADDED:
                kinds = self.structure_space.step_classes
                steps.insert(place + 1, kinds[int(generator.integers(len(kinds)))])
            case ScriptChange.NEIGHBOURS_SWAPPED:
                place = min(place, len(steps) - 2)
                steps[place : place + 2] = reversed(steps[place : place + 2])
            case ScriptChange.TURN_REPEATED:
                steps = steps[:-1] + steps
        return tuple(steps)

    def parameters_to_try(self) -> list[KnobParametersWithSteps]:
        # the probabilistic models draw from numpy's global random state
        np.random.seed(self.draw_seed)
        generator = np.random.default_rng(self.draw_seed)
        return self.structure_space.drawn_parameters(
            structures=[
                self.changed_script(change=change, generator=generator)
                for change in itertools.islice(
                    itertools.cycle(ScriptChange), self.number_of_draws
                )
            ],
            model_registry=UniformPriorRegistry(),
        )


# %% what a trial measures


@dataclass(kw_only=True)
class KnobMeasurements(TrialMeasurements):
    """
    What is measured once the steps were taken, or one of them failed.
    """

    seed: int
    """
    The seed RoboCasa sampled the episode with.
    """

    distance_left_to_turn: float
    """
    How far from its goal the knob ended up, in radians.
    """

    knob_is_right: bool
    """
    Whether RoboCasa judges the task accomplished, even where a later step failed.
    """

    number_of_steps_taken: int
    """
    How many steps succeeded before one failed.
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
class KnobTrial(TrialWithSteps[KnobParameters, KnobMeasurements, KnobStep]):
    """
    One try of turning the knob, succeeded when RoboCasa judges the task accomplished
    and every step succeeded.
    """


@dataclass(kw_only=True)
class KnobTrialModel(TrialModel[KnobTrial]):
    """
    What the trials tell about which steps and parameters turn the knob.
    """


# %% turning the knob


@dataclass(kw_only=True)
class KnobPerformer(TrialPerformer[KnobParametersWithSteps, KnobTrial]):
    """
    Turns the knob in a physically simulated episode, each time from the same moment of
    the simulation.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    task: StoveKnobTask
    """
    The task tried.
    """

    starting_moment: MujocoSimulationSnapshot
    """
    The moment of the simulation every trial starts from.
    """

    def perform(self, *, parameters: KnobParametersWithSteps) -> KnobTrial:
        episode = self.episode
        episode.simulation.restore_snapshot(snapshot=self.starting_moment)
        [goal] = self.task.joint_goals(episode)
        turner = KnobTurner(
            episode=episode, goal=goal, parameters=parameters.trial_parameters
        )
        knob = turner.grasped_knob()
        failure = None
        steps_taken = 0
        stand = turner.stand()
        if stand:
            failure = episode.run([episode.create_parking_step(), *stand]).failure
        while stand and failure is None and steps_taken < len(parameters.steps):
            step = parameters.steps[steps_taken]
            if isinstance(step, ReachTheKnob):
                # the bar stands elsewhere once the knob was turned
                knob = turner.grasped_knob()
            failure = episode.run(step.actions(knob=knob)).failure
            steps_taken += failure is None
        episode.let_physics_run()
        episode.judge.mirror.synchronize()
        knob_is_right = episode.judge.pass_judgement().accomplished
        trial = KnobTrial(
            parameters=parameters.trial_parameters,
            steps=parameters.steps,
            measurements=KnobMeasurements(
                seed=self.task.seed,
                distance_left_to_turn=knob.distance_left_to_turn,
                knob_is_right=knob_is_right,
                number_of_steps_taken=steps_taken,
                failure=None if failure is None else type(failure).__name__,
                failure_message=(
                    None
                    if failure is None
                    else " | ".join(str(failure).splitlines()[:3])[:400]
                ),
            ),
            succeeded=knob_is_right and steps_taken == len(parameters.steps),
        )
        logger.info("Trial %s", trial)
        return trial


# %% the campaign's setup


@dataclass(kw_only=True)
class KnobTrialsInADatabase(DatabaseTrialStore[KnobTrial]):
    """
    Keeps trials of turning a knob in a database of the experiments' ORM interface.
    """

    @property
    def data_access_object_class(self) -> type[DataAccessObject]:
        from experiments.orm.ormatic_interface import KnobTrialDAO

        return KnobTrialDAO


@dataclass(kw_only=True)
class KnobSetup(TrialSetup[KnobParametersWithSteps, KnobTrial]):
    """
    The PandaOmron in the episode of a stove task, physically simulated in MuJoCo.
    """

    database_url: str
    """
    Where the trials are kept.
    """

    task: StoveKnobTask
    """
    The task tried.
    """

    @contextmanager
    def performing(self) -> Iterator[KnobPerformer]:
        episode = self.task.compose()
        [goal] = self.task.joint_goals(episode)
        handle = episode.joints.part_moved_by(goal.joint_name)
        with (
            episode.executed(collision_avoidance=True, physics=True),
            episode.allowances.gripper_may_touch(
                episode.arm, episode.fixtures.bodies_around(handle.root)
            ),
        ):
            episode.let_physics_run()
            yield KnobPerformer(
                episode=episode,
                task=self.task,
                starting_moment=episode.simulation.take_snapshot(),
            )

    def create_store(self) -> KnobTrialsInADatabase:
        return KnobTrialsInADatabase(database_url=self.database_url)
