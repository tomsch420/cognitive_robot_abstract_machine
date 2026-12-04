"""
Trials of the PandaOmron performing RoboCasa's sink tasks with the actions of
:mod:`experiments.robocasa_atomic_tasks.sink_actions`, in MuJoCo, to learn which of the
actions' parameters succeed.
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from enum import StrEnum

from typing_extensions import Iterator

from experiments.robocasa_atomic_tasks.robocasa_names import SinkJoint
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.sink import (
    AdjustWaterTemperature,
    SinkActions,
    SinkTask,
    TurnOnSinkFaucet,
)
from experiments.robocasa_atomic_tasks.sink_actions import (
    FaucetMovedWithAFingerAction,
    TurnOnTheFaucetWithAFingerAction,
    TurnTheWaterColdWithAFingerAction,
    TurnTheWaterHotWithAFingerAction,
)
from krrood.bounds import Bounds
from krrood.entity_query_language.factories import ConditionType
from krrood.entity_query_language.query.match import Match
from krrood.ormatic.data_access_objects.dao import DataAccessObject
from krrood.parametrization.trials.campaigns import TrialPerformer, TrialSetup
from krrood.parametrization.trials.database import DatabaseTrialStore
from krrood.parametrization.trials.parameter_spaces import ParameterSpace
from krrood.parametrization.trials.records import (
    Trial,
    TrialMeasurements,
    TrialParameters,
)
from semantic_digital_twin.adapters.multi_sim import MujocoSimulationSnapshot

logger = logging.getLogger(__name__)

# %% what a trial varies by


@dataclass(kw_only=True)
class SinkActionParameters(TrialParameters, ABC):
    """
    The fields of one action at the sink that a trial varies, named as the action names
    them.
    """

    stand_distance: float
    """
    See :attr:`~experiments.robocasa_atomic_tasks.sink_actions.FaucetMovedWithAFingerAction.stand_distance`.
    """

    stand_sideways_offset: float
    """
    See :attr:`~experiments.robocasa_atomic_tasks.sink_actions.FaucetMovedWithAFingerAction.stand_sideways_offset`.
    """

    approach_distance: float
    """
    How far from where the finger is placed it comes in from, in metres.
    """

    @abstractmethod
    def configure(
        self, *, action: FaucetMovedWithAFingerAction
    ) -> FaucetMovedWithAFingerAction:
        """
        :param action: The action the task performs, with its fields at their defaults.
        :return: A copy of it with these parameters as its fields.
        """


@dataclass(kw_only=True)
class TurnOnTheFaucetParameters(SinkActionParameters):
    """
    The fields of :class:`TurnOnTheFaucetWithAFingerAction` a trial varies.
    """

    contact_height_share: float
    """
    See :attr:`TurnOnTheFaucetWithAFingerAction.contact_height_share`.
    """

    finger_gap: float
    """
    See :attr:`TurnOnTheFaucetWithAFingerAction.finger_gap`.
    """

    def configure(
        self, *, action: TurnOnTheFaucetWithAFingerAction
    ) -> TurnOnTheFaucetWithAFingerAction:
        return replace(
            action,
            stand_distance=self.stand_distance,
            stand_sideways_offset=self.stand_sideways_offset,
            approach_distance=self.approach_distance,
            contact_height_share=self.contact_height_share,
            finger_gap=self.finger_gap,
        )


@dataclass(kw_only=True)
class TurnTheWaterHotParameters(SinkActionParameters):
    """
    The fields of :class:`TurnTheWaterHotWithAFingerAction` a trial varies.
    """

    bar_share: float
    """
    See :attr:`TurnTheWaterHotWithAFingerAction.bar_share`.
    """

    pull_distance: float
    """
    See :attr:`TurnTheWaterHotWithAFingerAction.pull_distance`.
    """

    slide_distance: float
    """
    See :attr:`TurnTheWaterHotWithAFingerAction.slide_distance`.
    """

    back_distance: float
    """
    See :attr:`TurnTheWaterHotWithAFingerAction.back_distance`.
    """

    def configure(
        self, *, action: TurnTheWaterHotWithAFingerAction
    ) -> TurnTheWaterHotWithAFingerAction:
        return replace(
            action,
            stand_distance=self.stand_distance,
            stand_sideways_offset=self.stand_sideways_offset,
            approach_distance=self.approach_distance,
            bar_share=self.bar_share,
            pull_distance=self.pull_distance,
            slide_distance=self.slide_distance,
            back_distance=self.back_distance,
        )


@dataclass(kw_only=True)
class TurnTheWaterColdParameters(SinkActionParameters):
    """
    The fields of :class:`TurnTheWaterColdWithAFingerAction` a trial varies.
    """

    bar_share: float
    """
    See :attr:`TurnTheWaterColdWithAFingerAction.bar_share`.
    """

    push_distance: float
    """
    See :attr:`TurnTheWaterColdWithAFingerAction.push_distance`.
    """

    retreat_distance: float
    """
    See :attr:`TurnTheWaterColdWithAFingerAction.retreat_distance`.
    """

    def configure(
        self, *, action: TurnTheWaterColdWithAFingerAction
    ) -> TurnTheWaterColdWithAFingerAction:
        return replace(
            action,
            stand_distance=self.stand_distance,
            stand_sideways_offset=self.stand_sideways_offset,
            approach_distance=self.approach_distance,
            bar_share=self.bar_share,
            push_distance=self.push_distance,
            retreat_distance=self.retreat_distance,
        )


# %% the parameter spaces


@dataclass(kw_only=True)
class TurnOnTheFaucetSpace(ParameterSpace[TurnOnTheFaucetParameters]):
    """
    The trials of turning the faucet on with one finger.
    """

    stand_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.7, upper=0.95)
    )
    """
    The values of :attr:`TurnOnTheFaucetParameters.stand_distance`.
    """

    stand_sideways_offset: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.15, upper=0.15)
    )
    """
    The values of :attr:`TurnOnTheFaucetParameters.stand_sideways_offset`.
    """

    approach_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.08, upper=0.18)
    )
    """
    The values of :attr:`TurnOnTheFaucetParameters.approach_distance`.
    """

    contact_height_share: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.6, upper=0.95)
    )
    """
    The values of :attr:`TurnOnTheFaucetParameters.contact_height_share`.
    """

    finger_gap: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.005, upper=0.02)
    )
    """
    The values of :attr:`TurnOnTheFaucetParameters.finger_gap`.
    """

    def conditions(
        self, *, parameters: Match[TurnOnTheFaucetParameters]
    ) -> list[ConditionType]:
        return [
            *self.conditions_within(
                value=parameters.stand_distance, bounds=self.stand_distance
            ),
            *self.conditions_within(
                value=parameters.stand_sideways_offset,
                bounds=self.stand_sideways_offset,
            ),
            *self.conditions_within(
                value=parameters.approach_distance, bounds=self.approach_distance
            ),
            *self.conditions_within(
                value=parameters.contact_height_share,
                bounds=self.contact_height_share,
            ),
            *self.conditions_within(
                value=parameters.finger_gap, bounds=self.finger_gap
            ),
        ]


@dataclass(kw_only=True)
class TurnTheWaterHotSpace(ParameterSpace[TurnTheWaterHotParameters]):
    """
    The trials of turning the water hot by pulling the lever with the base.
    """

    stand_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.7, upper=0.95)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.stand_distance`.
    """

    stand_sideways_offset: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.15, upper=0.15)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.stand_sideways_offset`.
    """

    approach_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.08, upper=0.18)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.approach_distance`.
    """

    bar_share: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.25, upper=0.6)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.bar_share`.
    """

    pull_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.1, upper=0.2)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.pull_distance`.
    """

    slide_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.08, upper=0.16)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.slide_distance`.
    """

    back_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.05, upper=0.12)
    )
    """
    The values of :attr:`TurnTheWaterHotParameters.back_distance`.
    """

    def conditions(
        self, *, parameters: Match[TurnTheWaterHotParameters]
    ) -> list[ConditionType]:
        return [
            *self.conditions_within(
                value=parameters.stand_distance, bounds=self.stand_distance
            ),
            *self.conditions_within(
                value=parameters.stand_sideways_offset,
                bounds=self.stand_sideways_offset,
            ),
            *self.conditions_within(
                value=parameters.approach_distance, bounds=self.approach_distance
            ),
            *self.conditions_within(value=parameters.bar_share, bounds=self.bar_share),
            *self.conditions_within(
                value=parameters.pull_distance, bounds=self.pull_distance
            ),
            *self.conditions_within(
                value=parameters.slide_distance, bounds=self.slide_distance
            ),
            *self.conditions_within(
                value=parameters.back_distance, bounds=self.back_distance
            ),
        ]


@dataclass(kw_only=True)
class TurnTheWaterColdSpace(ParameterSpace[TurnTheWaterColdParameters]):
    """
    The trials of turning the water cold by pushing the lever with the base.
    """

    stand_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.75, upper=0.95)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.stand_distance`.
    """

    stand_sideways_offset: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.15, upper=0.35)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.stand_sideways_offset`.
    """

    approach_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.06, upper=0.16)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.approach_distance`.
    """

    bar_share: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.7, upper=0.95)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.bar_share`.
    """

    push_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.12, upper=0.22)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.push_distance`.
    """

    retreat_distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.08, upper=0.18)
    )
    """
    The values of :attr:`TurnTheWaterColdParameters.retreat_distance`.
    """

    def conditions(
        self, *, parameters: Match[TurnTheWaterColdParameters]
    ) -> list[ConditionType]:
        return [
            *self.conditions_within(
                value=parameters.stand_distance, bounds=self.stand_distance
            ),
            *self.conditions_within(
                value=parameters.stand_sideways_offset,
                bounds=self.stand_sideways_offset,
            ),
            *self.conditions_within(
                value=parameters.approach_distance, bounds=self.approach_distance
            ),
            *self.conditions_within(value=parameters.bar_share, bounds=self.bar_share),
            *self.conditions_within(
                value=parameters.push_distance, bounds=self.push_distance
            ),
            *self.conditions_within(
                value=parameters.retreat_distance, bounds=self.retreat_distance
            ),
        ]


# %% what a trial measures


@dataclass(kw_only=True)
class SinkMeasurements(TrialMeasurements):
    """
    What is measured once a sink task was performed.
    """

    handle_lift: float
    """
    Where the joint the faucet's handle is lifted about ended up, in radians.
    """

    handle_swing: float
    """
    Where the joint the faucet's handle is swung about to choose the temperature ended
    up, in radians.
    """

    failure: str | None = None
    """
    The name of the failure the last plan ended with; ``None`` if every plan succeeded.
    """


@dataclass(kw_only=True)
class SinkTrial(Trial[SinkActionParameters, SinkMeasurements]):
    """
    One try of a sink task, succeeded when RoboCasa judges it accomplished.
    """


# %% performing a sink task


@dataclass(kw_only=True)
class SinkTaskPerformer(TrialPerformer[SinkActionParameters, SinkTrial]):
    """
    Performs a sink task with the parameters of each trial, each time from the same
    moment of the simulation.
    """

    task: SinkTask
    """
    The task performed.
    """

    sink: SinkActions
    """
    The actions at the sink of the episode the task is performed in.
    """

    starting_moment: MujocoSimulationSnapshot
    """
    The moment of the simulation every trial starts from.
    """

    def perform(self, *, parameters: SinkActionParameters) -> SinkTrial:
        episode = self.sink.episode
        episode.simulation.restore_snapshot(snapshot=self.starting_moment)
        [goal] = self.task.joint_goals(episode)
        outcome = self.task.perform(
            sink=self.sink,
            action=parameters.configure(
                action=self.task.create_action(sink=self.sink, goal=goal)
            ),
        )
        episode.let_physics_run()
        episode.judge.mirror.synchronize()
        trial = SinkTrial(
            parameters=parameters,
            measurements=SinkMeasurements(
                handle_lift=float(
                    self.sink.connection(joint=SinkJoint.HANDLE).position
                ),
                handle_swing=float(
                    self.sink.connection(joint=SinkJoint.TEMPERATURE_HANDLE).position
                ),
                failure=(
                    None if outcome.failure is None else type(outcome.failure).__name__
                ),
            ),
            succeeded=episode.judge.pass_judgement().accomplished,
        )
        logger.info("Trial %s", trial)
        return trial


# %% the campaign's setup


@dataclass(kw_only=True)
class SinkTrialsInADatabase(DatabaseTrialStore[SinkTrial]):
    """
    Keeps trials of sink tasks in a database of the experiments' ORM interface.
    """

    @property
    def data_access_object_class(self) -> type[DataAccessObject]:
        from experiments.orm.ormatic_interface import SinkTrialDAO

        return SinkTrialDAO


@dataclass(kw_only=True)
class SinkTaskSetup(TrialSetup[SinkActionParameters, SinkTrial]):
    """
    A sink task's episode, composed and physically simulated in MuJoCo.
    """

    database_url: str
    """
    Where the trials are kept.
    """

    task: SinkTask
    """
    The task tried, with the PandaOmron in physics and the seed RoboCasa samples its
    episode with.
    """

    @contextmanager
    def performing(self) -> Iterator[SinkTaskPerformer]:
        episode = self.task.compose()
        with episode.executed(collision_avoidance=True, physics=True):
            episode.let_physics_run()
            yield SinkTaskPerformer(
                task=self.task,
                sink=SinkActions(episode=episode),
                starting_moment=episode.simulation.take_snapshot(),
            )

    def create_store(self) -> SinkTrialsInADatabase:
        return SinkTrialsInADatabase(database_url=self.database_url)


# %% the campaigns


class SinkCampaign(StrEnum):
    """
    The actions at the sink a campaign varies the parameters of.
    """

    TURNING_ON_THE_FAUCET = "turning-on-the-faucet"
    """
    :class:`TurnOnTheFaucetWithAFingerAction`, for :class:`TurnOnSinkFaucet`.
    """

    TURNING_THE_WATER_HOT = "turning-the-water-hot"
    """
    :class:`TurnTheWaterHotWithAFingerAction`, for :class:`AdjustWaterTemperature` in
    episodes that ask for hot water.
    """

    TURNING_THE_WATER_COLD = "turning-the-water-cold"
    """
    :class:`TurnTheWaterColdWithAFingerAction`, for :class:`AdjustWaterTemperature` in
    episodes that ask for cold water.
    """

    def create_space(self) -> ParameterSpace[SinkActionParameters]:
        """
        :return: A new space of the parameters this campaign varies.
        """
        if self is SinkCampaign.TURNING_ON_THE_FAUCET:
            return TurnOnTheFaucetSpace()
        if self is SinkCampaign.TURNING_THE_WATER_HOT:
            return TurnTheWaterHotSpace()
        return TurnTheWaterColdSpace()

    def create_task(self, *, seed: int) -> SinkTask:
        """
        :param seed: The seed RoboCasa samples the episode with.
        :return: A new task this campaign performs, with the PandaOmron in physics.
        """
        if self is SinkCampaign.TURNING_ON_THE_FAUCET:
            return TurnOnSinkFaucet(
                robot=RobotModel.PANDA_OMRON, physics=True, seed=seed
            )
        return AdjustWaterTemperature(
            robot=RobotModel.PANDA_OMRON, physics=True, seed=seed
        )
