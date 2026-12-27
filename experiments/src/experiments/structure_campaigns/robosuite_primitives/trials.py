"""
A manipulation trial: a sequence of primitives the gripper performs, at one speed, in a
fresh episode of a task, which succeeds when the task is done.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from typing_extensions import Generic, TypeVar

from krrood.bounds import Bounds
from krrood.entity_query_language.factories import ConditionType
from krrood.entity_query_language.query.match import Match
from krrood.parametrization.trials.campaigns import TrialPerformer
from krrood.parametrization.trials.models import TrialModel
from krrood.parametrization.trials.parameter_spaces import ParameterSpace
from krrood.parametrization.trials.records import (
    Trial,
    TrialMeasurements,
    TrialParameters,
)
from krrood.parametrization.trials.steps import ParametersWithSteps, TrialWithSteps
from krrood.parametrization.trials.structure_campaigns import StructureSpace
from krrood.patterns.classproperty import classproperty
from krrood.patterns.subclass_safe_generic import SubClassSafeGeneric

from experiments.structure_campaigns.robosuite_primitives.exceptions import (
    NoBoundsOfPrimitiveKindError,
    TooManyPrimitivesForSlotsError,
)
from experiments.structure_campaigns.robosuite_primitives.primitives import (
    Grasp,
    Lift,
    ManipulationEnvironment,
    ManipulationPrimitive,
    PrimitiveKind,
    Push,
    Reach,
    Release,
)

# %% what a manipulation varies by and measures


@dataclass(kw_only=True)
class ManipulationParameters(TrialParameters):
    """
    How the primitives of a manipulation are performed.
    """

    speed: float
    """
    The share of the controller's largest motion per control step the gripper moves.
    """


@dataclass(kw_only=True)
class ManipulationMeasurements(TrialMeasurements):
    """
    How a manipulation went.
    """

    duration: float
    """
    How long the primitives took, in simulated seconds.
    """


@dataclass(kw_only=True)
class Manipulation(
    TrialWithSteps[
        ManipulationParameters, ManipulationMeasurements, ManipulationPrimitive
    ]
):
    """
    One episode of a task, with the primitives performed in it.
    """


@dataclass(kw_only=True)
class ManipulationParametersWithSteps(
    ParametersWithSteps[ManipulationParameters, ManipulationPrimitive]
):
    """
    What a manipulation is tried with: its primitives and their speed.
    """


@dataclass(kw_only=True)
class ModelOfManipulations(TrialModel[Manipulation]):
    """
    What manipulations, with their primitives, tell about which succeed.
    """


# %% the values each kind of primitive may take

PrimitiveTypeVar = TypeVar("PrimitiveTypeVar", bound=ManipulationPrimitive)


@dataclass(kw_only=True)
class PrimitiveSlot:
    """
    A primitive as its kind and up to three shares of the bounds of its parameters, in
    the order of its fields; the shares it has no parameter for are ``0``.
    """

    kind: PrimitiveKind = PrimitiveKind.NONE
    """
    The kind of the primitive; :attr:`PrimitiveKind.NONE` for a slot without one.
    """

    first: float = 0.0
    """
    The share of the first parameter.
    """

    second: float = 0.0
    """
    The share of the second parameter.
    """

    third: float = 0.0
    """
    The share of the third parameter.
    """


@dataclass(kw_only=True)
class PrimitiveBounds(Generic[PrimitiveTypeVar], SubClassSafeGeneric, ABC):
    """
    The values the parameters of one kind of primitive may take.
    """

    @property
    def primitive_type(self) -> type[PrimitiveTypeVar]:
        """
        The kind of primitive the bounds are of.
        """
        return self.get_type_of_generic_parameter(parameter=PrimitiveTypeVar)

    @abstractmethod
    def conditions(self, *, primitive: Match[PrimitiveTypeVar]) -> list[ConditionType]:
        """
        :param primitive: The pattern of a primitive of the kind.
        :return: The conditions that keep each of its parameters within its bounds.
        """

    @abstractmethod
    def to_slot(self, *, primitive: PrimitiveTypeVar) -> PrimitiveSlot:
        """
        :param primitive: A primitive of the kind, within the bounds.
        :return: The primitive as its kind and its parameters as shares of their bounds.
        """

    @abstractmethod
    def from_slot(self, *, slot: PrimitiveSlot) -> PrimitiveTypeVar:
        """
        :param slot: A slot of the kind.
        :return: The primitive of the kind with the parameters the slot's shares give.
        """


@dataclass(kw_only=True)
class ReachBounds(PrimitiveBounds[Reach]):
    """
    The points beside and above the reference point the gripper may reach.
    """

    offset_x: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.03, upper=0.03)
    )
    """
    The values of :attr:`Reach.offset_x`.
    """

    offset_y: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.03, upper=0.03)
    )
    """
    The values of :attr:`Reach.offset_y`.
    """

    height: Bounds[float] = field(default_factory=lambda: Bounds(lower=0.0, upper=0.15))
    """
    The values of :attr:`Reach.height`.
    """

    def conditions(self, *, primitive: Match[Reach]) -> list[ConditionType]:
        return [
            *ParameterSpace.conditions_within(
                value=primitive.offset_x, bounds=self.offset_x
            ),
            *ParameterSpace.conditions_within(
                value=primitive.offset_y, bounds=self.offset_y
            ),
            *ParameterSpace.conditions_within(
                value=primitive.height, bounds=self.height
            ),
        ]

    def to_slot(self, *, primitive: Reach) -> PrimitiveSlot:
        return PrimitiveSlot(
            kind=primitive.kind,
            first=self.offset_x.normalize(value=primitive.offset_x),
            second=self.offset_y.normalize(value=primitive.offset_y),
            third=self.height.normalize(value=primitive.height),
        )

    def from_slot(self, *, slot: PrimitiveSlot) -> Reach:
        return Reach(
            offset_x=self.offset_x.denormalize(normalized_value=slot.first),
            offset_y=self.offset_y.denormalize(normalized_value=slot.second),
            height=self.height.denormalize(normalized_value=slot.third),
        )


@dataclass(kw_only=True)
class GraspBounds(PrimitiveBounds[Grasp]):
    """
    The heights above the reference point the gripper may close at.
    """

    height: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-0.02, upper=0.06)
    )
    """
    The values of :attr:`Grasp.height`.
    """

    def conditions(self, *, primitive: Match[Grasp]) -> list[ConditionType]:
        return ParameterSpace.conditions_within(
            value=primitive.height, bounds=self.height
        )

    def to_slot(self, *, primitive: Grasp) -> PrimitiveSlot:
        return PrimitiveSlot(
            kind=primitive.kind,
            first=self.height.normalize(value=primitive.height),
        )

    def from_slot(self, *, slot: PrimitiveSlot) -> Grasp:
        return Grasp(height=self.height.denormalize(normalized_value=slot.first))


@dataclass(kw_only=True)
class LiftBounds(PrimitiveBounds[Lift]):
    """
    How far the gripper may be lifted.
    """

    height: Bounds[float] = field(default_factory=lambda: Bounds(lower=0.0, upper=0.25))
    """
    The values of :attr:`Lift.height`.
    """

    def conditions(self, *, primitive: Match[Lift]) -> list[ConditionType]:
        return ParameterSpace.conditions_within(
            value=primitive.height, bounds=self.height
        )

    def to_slot(self, *, primitive: Lift) -> PrimitiveSlot:
        return PrimitiveSlot(
            kind=primitive.kind,
            first=self.height.normalize(value=primitive.height),
        )

    def from_slot(self, *, slot: PrimitiveSlot) -> Lift:
        return Lift(height=self.height.denormalize(normalized_value=slot.first))


@dataclass(kw_only=True)
class PushBounds(PrimitiveBounds[Push]):
    """
    The directions and distances the gripper may be moved horizontally.
    """

    direction: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=-math.pi, upper=math.pi)
    )
    """
    The values of :attr:`Push.direction`.
    """

    distance: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=0.0, upper=0.3)
    )
    """
    The values of :attr:`Push.distance`.
    """

    def conditions(self, *, primitive: Match[Push]) -> list[ConditionType]:
        return [
            *ParameterSpace.conditions_within(
                value=primitive.direction, bounds=self.direction
            ),
            *ParameterSpace.conditions_within(
                value=primitive.distance, bounds=self.distance
            ),
        ]

    def to_slot(self, *, primitive: Push) -> PrimitiveSlot:
        return PrimitiveSlot(
            kind=primitive.kind,
            first=self.direction.normalize(value=primitive.direction),
            second=self.distance.normalize(value=primitive.distance),
        )

    def from_slot(self, *, slot: PrimitiveSlot) -> Push:
        return Push(
            direction=self.direction.denormalize(normalized_value=slot.first),
            distance=self.distance.denormalize(normalized_value=slot.second),
        )


@dataclass(kw_only=True)
class ReleaseBounds(PrimitiveBounds[Release]):
    """
    Opening the gripper, which has no parameters to bound.
    """

    def conditions(self, *, primitive: Match[Release]) -> list[ConditionType]:
        return []

    def to_slot(self, *, primitive: Release) -> PrimitiveSlot:
        return PrimitiveSlot(
            kind=primitive.kind,
        )

    def from_slot(self, *, slot: PrimitiveSlot) -> Release:
        return Release()


# %% the manipulations a campaign may try


@dataclass(kw_only=True)
class ManipulationSpace(ParameterSpace[ManipulationParameters]):
    """
    The speeds the primitives may be performed at.
    """

    speed: Bounds[float] = field(default_factory=lambda: Bounds(lower=0.3, upper=1.0))
    """
    The values of :attr:`ManipulationParameters.speed`.
    """

    def conditions(
        self, *, parameters: Match[ManipulationParameters]
    ) -> list[ConditionType]:
        return self.conditions_within(value=parameters.speed, bounds=self.speed)


@dataclass(kw_only=True)
class PrimitiveStructureSpace(StructureSpace[ManipulationParametersWithSteps]):
    """
    Every sequence of up to :attr:`maximum_number_of_steps` primitives, each within the
    bounds of its kind, performed at a speed :attr:`parameter_space` allows.
    """

    parameter_space: ManipulationSpace = field(default_factory=ManipulationSpace)
    """
    The speeds the primitives may be performed at.
    """

    maximum_number_of_steps: int = 5
    """
    The most primitives a manipulation performs.
    """

    primitive_bounds: list[PrimitiveBounds] = field(
        default_factory=lambda: [
            ReachBounds(),
            GraspBounds(),
            LiftBounds(),
            PushBounds(),
            ReleaseBounds(),
        ]
    )
    """
    The bounds of every kind of primitive.
    """

    def __post_init__(self) -> None:
        """
        :raises TooManyPrimitivesForSlotsError: If the space allows more primitives than
            the flat parameters have slots for.
        """
        if self.maximum_number_of_steps > FlatManipulationParameters.number_of_slots:
            raise TooManyPrimitivesForSlotsError(
                maximum_number_of_steps=self.maximum_number_of_steps,
                number_of_slots=FlatManipulationParameters.number_of_slots,
            )

    def bounds_of_kind(self, *, kind: PrimitiveKind) -> PrimitiveBounds:
        """
        :param kind: A kind of primitive.
        :return: The bounds of its parameters.
        """
        for bounds in self.primitive_bounds:
            if bounds.primitive_type.kind is kind:
                return bounds
        raise NoBoundsOfPrimitiveKindError(kind=kind)

    def step_conditions(
        self, *, step: Match[ManipulationPrimitive]
    ) -> list[ConditionType]:
        return self.bounds_of_kind(kind=step._type_.kind).conditions(primitive=step)

    def to_flat_parameters(
        self, *, parameters: ManipulationParametersWithSteps
    ) -> FlatManipulationParameters:
        """
        :param parameters: Primitives, at most five, and their speed.
        :return: The same, as slots.
        """
        return FlatManipulationParameters.from_slots(
            speed=parameters.trial_parameters.speed,
            slots=[
                self.bounds_of_kind(kind=step.kind).to_slot(primitive=step)
                for step in parameters.steps
            ],
        )

    def to_parameters_with_steps(
        self, *, parameters: FlatManipulationParameters
    ) -> ManipulationParametersWithSteps:
        """
        :param parameters: Primitives as slots, and their speed.
        :return: The primitives of the slots that hold one, in order, at that speed.
        """
        return ManipulationParametersWithSteps(
            trial_parameters=ManipulationParameters(speed=parameters.speed),
            steps=[
                self.bounds_of_kind(kind=slot.kind).from_slot(slot=slot)
                for slot in parameters.slots
                if slot.kind is not PrimitiveKind.NONE
            ],
        )


# %% the primitives as plain parameters


@dataclass(kw_only=True)
class FlatManipulationParameters(ManipulationParameters):
    """
    The primitives of a manipulation as five slots, each a kind and three shares of the
    bounds of that kind's parameters, beside the speed; slots of kind
    :attr:`PrimitiveKind.NONE` hold no primitive.
    """

    first_slot_kind: PrimitiveKind
    """
    The kind of the first primitive.
    """

    first_slot_first_share: float
    """
    The share of the first parameter of the first primitive.
    """

    first_slot_second_share: float
    """
    The share of the second parameter of the first primitive.
    """

    first_slot_third_share: float
    """
    The share of the third parameter of the first primitive.
    """

    second_slot_kind: PrimitiveKind
    """
    The kind of the second primitive.
    """

    second_slot_first_share: float
    """
    The share of the first parameter of the second primitive.
    """

    second_slot_second_share: float
    """
    The share of the second parameter of the second primitive.
    """

    second_slot_third_share: float
    """
    The share of the third parameter of the second primitive.
    """

    third_slot_kind: PrimitiveKind
    """
    The kind of the third primitive.
    """

    third_slot_first_share: float
    """
    The share of the first parameter of the third primitive.
    """

    third_slot_second_share: float
    """
    The share of the second parameter of the third primitive.
    """

    third_slot_third_share: float
    """
    The share of the third parameter of the third primitive.
    """

    fourth_slot_kind: PrimitiveKind
    """
    The kind of the fourth primitive.
    """

    fourth_slot_first_share: float
    """
    The share of the first parameter of the fourth primitive.
    """

    fourth_slot_second_share: float
    """
    The share of the second parameter of the fourth primitive.
    """

    fourth_slot_third_share: float
    """
    The share of the third parameter of the fourth primitive.
    """

    fifth_slot_kind: PrimitiveKind
    """
    The kind of the fifth primitive.
    """

    fifth_slot_first_share: float
    """
    The share of the first parameter of the fifth primitive.
    """

    fifth_slot_second_share: float
    """
    The share of the second parameter of the fifth primitive.
    """

    fifth_slot_third_share: float
    """
    The share of the third parameter of the fifth primitive.
    """

    @classproperty
    def number_of_slots(cls) -> int:
        """
        How many primitives the slots hold at most.
        """
        return 5

    @classmethod
    def from_slots(
        cls, *, speed: float, slots: list[PrimitiveSlot]
    ) -> FlatManipulationParameters:
        """
        :param speed: The speed of the primitives.
        :param slots: Up to five primitives, in order.
        :return: The parameters, with the slots after the given ones empty.
        """
        first, second, third, fourth, fifth = slots + [PrimitiveSlot()] * (
            cls.number_of_slots - len(slots)
        )
        return cls(
            speed=speed,
            first_slot_kind=first.kind,
            first_slot_first_share=first.first,
            first_slot_second_share=first.second,
            first_slot_third_share=first.third,
            second_slot_kind=second.kind,
            second_slot_first_share=second.first,
            second_slot_second_share=second.second,
            second_slot_third_share=second.third,
            third_slot_kind=third.kind,
            third_slot_first_share=third.first,
            third_slot_second_share=third.second,
            third_slot_third_share=third.third,
            fourth_slot_kind=fourth.kind,
            fourth_slot_first_share=fourth.first,
            fourth_slot_second_share=fourth.second,
            fourth_slot_third_share=fourth.third,
            fifth_slot_kind=fifth.kind,
            fifth_slot_first_share=fifth.first,
            fifth_slot_second_share=fifth.second,
            fifth_slot_third_share=fifth.third,
        )

    @property
    def slots(self) -> list[PrimitiveSlot]:
        """
        Every slot, in order, empty ones included; a kind drawn as its value is given as
        its member.
        """
        return [
            PrimitiveSlot(
                kind=PrimitiveKind(self.first_slot_kind),
                first=self.first_slot_first_share,
                second=self.first_slot_second_share,
                third=self.first_slot_third_share,
            ),
            PrimitiveSlot(
                kind=PrimitiveKind(self.second_slot_kind),
                first=self.second_slot_first_share,
                second=self.second_slot_second_share,
                third=self.second_slot_third_share,
            ),
            PrimitiveSlot(
                kind=PrimitiveKind(self.third_slot_kind),
                first=self.third_slot_first_share,
                second=self.third_slot_second_share,
                third=self.third_slot_third_share,
            ),
            PrimitiveSlot(
                kind=PrimitiveKind(self.fourth_slot_kind),
                first=self.fourth_slot_first_share,
                second=self.fourth_slot_second_share,
                third=self.fourth_slot_third_share,
            ),
            PrimitiveSlot(
                kind=PrimitiveKind(self.fifth_slot_kind),
                first=self.fifth_slot_first_share,
                second=self.fifth_slot_second_share,
                third=self.fifth_slot_third_share,
            ),
        ]

    @property
    def primitive_kinds(self) -> tuple[PrimitiveKind, ...]:
        """
        The kind of every primitive, in order, without the empty slots.
        """
        return tuple(
            slot.kind for slot in self.slots if slot.kind is not PrimitiveKind.NONE
        )


@dataclass(kw_only=True)
class FlatManipulation(Trial[FlatManipulationParameters, ManipulationMeasurements]):
    """
    One episode of a task, with its primitives as parameters.
    """


@dataclass(kw_only=True)
class ModelOfFlatManipulations(TrialModel[FlatManipulation]):
    """
    What manipulations, with their primitives as parameters, tell about which succeed.
    """


@dataclass(kw_only=True)
class FlatManipulationSpace(ParameterSpace[FlatManipulationParameters]):
    """
    Every five slots of primitives, each share within ``0`` and ``1``, performed at a
    speed :attr:`manipulation_space` allows.
    """

    manipulation_space: ManipulationSpace = field(default_factory=ManipulationSpace)
    """
    The speeds the primitives may be performed at.
    """

    maximum_number_of_primitives: int = 5
    """
    How many of the slots, from the first, may hold a primitive; the later ones hold
    none.
    """

    def conditions(
        self, *, parameters: Match[FlatManipulationParameters]
    ) -> list[ConditionType]:
        shares = Bounds(lower=0.0, upper=1.0)
        slot_kinds = (
            parameters.first_slot_kind,
            parameters.second_slot_kind,
            parameters.third_slot_kind,
            parameters.fourth_slot_kind,
            parameters.fifth_slot_kind,
        )
        return (
            self.manipulation_space.conditions(parameters=parameters)
            + [
                slot_kind == PrimitiveKind.NONE
                for slot_kind in slot_kinds[self.maximum_number_of_primitives :]
            ]
            + [
                condition
                for share in (
                    parameters.first_slot_first_share,
                    parameters.first_slot_second_share,
                    parameters.first_slot_third_share,
                    parameters.second_slot_first_share,
                    parameters.second_slot_second_share,
                    parameters.second_slot_third_share,
                    parameters.third_slot_first_share,
                    parameters.third_slot_second_share,
                    parameters.third_slot_third_share,
                    parameters.fourth_slot_first_share,
                    parameters.fourth_slot_second_share,
                    parameters.fourth_slot_third_share,
                    parameters.fifth_slot_first_share,
                    parameters.fifth_slot_second_share,
                    parameters.fifth_slot_third_share,
                )
                for condition in self.conditions_within(value=share, bounds=shares)
            ]
        )


# %% performing manipulations


@dataclass(kw_only=True)
class ManipulationPerformer(
    TrialPerformer[ManipulationParametersWithSteps, Manipulation], ABC
):
    """
    Performs the primitives of a manipulation in a fresh episode of a task.
    """

    seed: int = 0
    """
    Seeds the episodes, such as where their objects are placed.
    """

    @abstractmethod
    def start_episode(self) -> ManipulationEnvironment:
        """
        :return: A fresh episode of the task.
        """

    def perform(self, *, parameters: ManipulationParametersWithSteps) -> Manipulation:
        environment = self.start_episode()
        for step in parameters.steps:
            step.perform(
                environment=environment, speed=parameters.trial_parameters.speed
            )
        duration = environment.elapsed_time
        environment.hold_still()
        return Manipulation(
            parameters=parameters.trial_parameters,
            measurements=ManipulationMeasurements(duration=duration),
            succeeded=environment.task_succeeded,
            steps=parameters.steps,
        )


@dataclass(kw_only=True)
class FlatManipulationPerformer(
    TrialPerformer[FlatManipulationParameters, FlatManipulation]
):
    """
    Performs manipulations whose primitives are given as slots.
    """

    performer: ManipulationPerformer
    """
    Performs the primitives the slots hold.
    """

    structure_space: PrimitiveStructureSpace
    """
    Gives the bounds the shares of the slots are of.
    """

    def perform(self, *, parameters: FlatManipulationParameters) -> FlatManipulation:
        trial = self.performer.perform(
            parameters=self.structure_space.to_parameters_with_steps(
                parameters=parameters
            )
        )
        return FlatManipulation(
            parameters=parameters,
            measurements=trial.measurements,
            succeeded=trial.succeeded,
        )
