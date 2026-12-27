"""
Parameterized motion primitives of a parallel gripper, each a kind of step of a
manipulation trial, and the environment they move the gripper in.
"""

from __future__ import annotations

import enum
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from krrood.parametrization.trials.steps import TrialStep
from krrood.patterns.classproperty import classproperty

# %% the environment a primitive acts in


class PrimitiveKind(enum.StrEnum):
    """
    The kinds of primitive, and none, for a slot of a structure without a primitive.
    """

    NONE = "none"
    """
    No primitive.
    """

    REACH = "reach"
    """
    :class:`Reach`.
    """

    GRASP = "grasp"
    """
    :class:`Grasp`.
    """

    LIFT = "lift"
    """
    :class:`Lift`.
    """

    PUSH = "push"
    """
    :class:`Push`.
    """

    RELEASE = "release"
    """
    :class:`Release`.
    """


class ManipulationEnvironment(ABC):
    """
    One episode of a manipulation task: a gripper, the objects it handles, and whether
    the task is done.

    Positions are in metres, in the frame of the world.
    """

    @property
    @abstractmethod
    def end_effector_position(self) -> np.ndarray:
        """
        Where the gripper is.
        """

    @property
    @abstractmethod
    def reference_position(self) -> np.ndarray:
        """
        The point of the task the gripper is positioned relative to now, such as the
        object to grasp, or where to put the object it holds.
        """

    @property
    @abstractmethod
    def task_succeeded(self) -> bool:
        """
        Whether the task is done.
        """

    @property
    @abstractmethod
    def elapsed_time(self) -> float:
        """
        How long the episode ran, in simulated seconds.
        """

    @abstractmethod
    def move_end_effector_to(self, *, target: np.ndarray, speed: float) -> None:
        """
        Moves the gripper towards the target until it is there or runs out of time.

        :param target: Where the gripper is moved to.
        :param speed: The share of the controller's largest motion per control step.
        """

    @abstractmethod
    def hold_still(self) -> None:
        """
        Keeps the gripper where it is for a moment, so what it moved comes to rest.
        """

    @abstractmethod
    def close_gripper(self) -> None:
        """
        Closes the gripper.
        """

    @abstractmethod
    def open_gripper(self) -> None:
        """
        Opens the gripper.
        """


# %% the primitives


@dataclass(kw_only=True)
class ManipulationPrimitive(TrialStep, ABC):
    """
    One motion of the gripper, positioned relative to the task's reference point.
    """

    @classproperty
    @abstractmethod
    def kind(cls) -> PrimitiveKind:
        """
        The kind of the primitive.
        """

    @abstractmethod
    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        """
        Moves the gripper of the environment.

        :param environment: The episode the primitive acts in.
        :param speed: The share of the controller's largest motion per control step.
        """


@dataclass(kw_only=True)
class Reach(ManipulationPrimitive):
    """
    Moves the gripper to a point beside and above the reference point.
    """

    offset_x: float
    """
    How far the point is from the reference point along the world's x axis, in metres.
    """

    offset_y: float
    """
    How far the point is from the reference point along the world's y axis, in metres.
    """

    height: float
    """
    How far the point is above the reference point, in metres.
    """

    @classproperty
    def kind(cls) -> PrimitiveKind:
        return PrimitiveKind.REACH

    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        environment.move_end_effector_to(
            target=environment.reference_position
            + np.array([self.offset_x, self.offset_y, self.height]),
            speed=speed,
        )


@dataclass(kw_only=True)
class Grasp(ManipulationPrimitive):
    """
    Moves the gripper straight down to a height above the reference point and closes it.
    """

    height: float
    """
    How far above the reference point the gripper closes, in metres.
    """

    @classproperty
    def kind(cls) -> PrimitiveKind:
        return PrimitiveKind.GRASP

    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        target = environment.end_effector_position.copy()
        target[2] = environment.reference_position[2] + self.height
        environment.move_end_effector_to(target=target, speed=speed)
        environment.close_gripper()


@dataclass(kw_only=True)
class Lift(ManipulationPrimitive):
    """
    Moves the gripper straight up.
    """

    height: float
    """
    How far the gripper is moved up, in metres.
    """

    @classproperty
    def kind(cls) -> PrimitiveKind:
        return PrimitiveKind.LIFT

    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        environment.move_end_effector_to(
            target=environment.end_effector_position
            + np.array([0.0, 0.0, self.height]),
            speed=speed,
        )


@dataclass(kw_only=True)
class Push(ManipulationPrimitive):
    """
    Moves the gripper horizontally, pushing or pulling what it touches or holds.
    """

    direction: float
    """
    The direction of the motion, as the angle from the world's x axis, in radians.
    """

    distance: float
    """
    How far the gripper is moved, in metres.
    """

    @classproperty
    def kind(cls) -> PrimitiveKind:
        return PrimitiveKind.PUSH

    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        environment.move_end_effector_to(
            target=environment.end_effector_position
            + self.distance
            * np.array([math.cos(self.direction), math.sin(self.direction), 0.0]),
            speed=speed,
        )


@dataclass(kw_only=True)
class Release(ManipulationPrimitive):
    """
    Opens the gripper.
    """

    @classproperty
    def kind(cls) -> PrimitiveKind:
        return PrimitiveKind.RELEASE

    def perform(self, *, environment: ManipulationEnvironment, speed: float) -> None:
        environment.open_gripper()
