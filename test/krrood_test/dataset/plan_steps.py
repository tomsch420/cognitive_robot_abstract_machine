"""
Plans whose steps get their parameters from parameter mixins, in the shape of robot
plans: a step class inherits its kind of step first and every parameter mixin next to
it, so the fields a mixin adds are stored apart from the step's own.
"""

from __future__ import annotations

import enum
import math
from abc import ABC
from dataclasses import dataclass, field

import numpy as np

from krrood.patterns.mixin import ParameterMixin

# %% what an inspection looks for


@dataclass(kw_only=True)
class InspectedItem(ABC):
    """
    Something an inspection looks for, named only by its class.
    """


@dataclass(kw_only=True)
class Cup(InspectedItem):
    """
    A cup to look for.
    """


@dataclass(kw_only=True)
class Bowl(InspectedItem):
    """
    A bowl to look for.
    """


# %% where a drive goes


@dataclass(kw_only=True)
class FloorGoal:
    """
    A spot on the floor, which computes its distance from the origin from its
    coordinates, as a pose computes its transform.
    """

    x: float
    """
    The coordinate along the first axis, in metres.
    """

    y: float
    """
    The coordinate along the second axis, in metres.
    """

    distance: float = field(init=False)
    """
    The distance of the spot from the origin, in metres.
    """

    def __post_init__(self) -> None:
        self.distance = math.hypot(self.x, self.y)


# %% what a grasp is made with


@dataclass(kw_only=True, eq=False)
class Gripper:
    """
    A gripper of the robot: an object of the robot's world that a plan refers to rather
    than builds.
    """

    mount_height: float
    """
    How high the gripper is mounted, in metres.
    """

    serial_number: int
    """
    The number the maker gave the gripper, which says nothing about how it grasps.
    """


# %% the parameters steps share


class LiftHeight(enum.Enum):
    """
    The heights a lift brings the robot's torso to.
    """

    LOW = enum.auto()
    HIGH = enum.auto()


@dataclass(kw_only=True, eq=False)
class HasLiftHeightParameter(ParameterMixin):
    """
    Mixin for steps that bring the torso to a height.
    """

    lift_height: LiftHeight
    """
    The height the step brings the torso to.
    """


@dataclass(kw_only=True, eq=False)
class HasDriveSpeedParameter(ParameterMixin):
    """
    Mixin for steps that drive the robot's base.
    """

    drive_speed: float
    """
    How fast the base drives, in metres per second.
    """


@dataclass(kw_only=True, eq=False)
class HasFloorGoalParameter(ParameterMixin):
    """
    Mixin for steps that drive the robot's base to a spot on the floor.
    """

    floor_goal: FloorGoal
    """
    Where the base ends up.
    """


@dataclass(kw_only=True, eq=False)
class HasGripperParameter(ParameterMixin):
    """
    Mixin for steps that grasp with a gripper.
    """

    gripper: Gripper
    """
    The gripper the step grasps with.
    """


# %% the steps


@dataclass(kw_only=True, eq=False)
class PlanStep(ABC):
    """
    A step of a plan, of which only its concrete kinds are ever taken.
    """


@dataclass(kw_only=True, eq=False)
class LiftStep(PlanStep, HasLiftHeightParameter):
    """
    Brings the torso to a height.
    """


@dataclass(kw_only=True, eq=False)
class DriveStep(PlanStep, HasDriveSpeedParameter, HasFloorGoalParameter):
    """
    Drives the base to a spot on the floor.
    """


@dataclass(kw_only=True, eq=False)
class InspectStep(PlanStep):
    """
    Looks for an item of a class.
    """

    looked_for: type[InspectedItem]
    """
    The class of the item looked for.
    """


@dataclass(kw_only=True, eq=False)
class GraspStep(PlanStep, HasGripperParameter):
    """
    Grasps with a gripper.
    """


@dataclass(kw_only=True, eq=False)
class StepPlan:
    """
    A plan that takes its steps in order.
    """

    steps: list[PlanStep]
    """
    The steps, in the order they are taken.
    """


# %% plans to learn from


@dataclass(kw_only=True)
class StepPlanWriter:
    """
    Writes plans of four shapes: a high lift alone, a low lift followed by a drive to a
    near spot, a drive to a far spot followed by an inspection for a cup, and a grasp
    with a gripper mounted high.
    """

    def plans(self, *, count: int, seed: int) -> list[StepPlan]:
        """
        :param count: The number of plans.
        :param seed: The seed of the random draws.
        :return: Plans cycling through the four shapes.
        """
        generator = np.random.default_rng(seed)
        shapes = [
            lambda: [LiftStep(lift_height=LiftHeight.HIGH)],
            lambda: [
                LiftStep(lift_height=LiftHeight.LOW),
                self.drive(near=True, generator=generator),
            ],
            lambda: [
                self.drive(near=False, generator=generator),
                InspectStep(looked_for=Cup),
            ],
            lambda: [
                GraspStep(
                    gripper=Gripper(
                        mount_height=float(generator.uniform(1.4, 1.6)),
                        serial_number=int(generator.integers(0, 1000)),
                    )
                )
            ],
        ]
        return [StepPlan(steps=shapes[index % len(shapes)]()) for index in range(count)]

    @staticmethod
    def drive(*, near: bool, generator: np.random.Generator) -> DriveStep:
        """
        :param near: Whether the spot is near the origin or far from it.
        :param generator: The random generator.
        :return: A drive to a spot, slow to a near spot and fast to a far one.
        """
        low, high = (1.0, 2.0) if near else (5.0, 6.0)
        return DriveStep(
            drive_speed=float(
                generator.uniform(0.2, 0.4) if near else generator.uniform(0.8, 1.0)
            ),
            floor_goal=FloorGoal(
                x=float(generator.uniform(low, high)),
                y=float(generator.uniform(0.0, 1.0)),
            ),
        )
