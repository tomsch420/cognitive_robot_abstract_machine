"""
The robots that pick objects up in the physical pick-up experiment, and where each of
them finds the objects it picks up.
"""

from __future__ import annotations

import operator
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, StrEnum

import numpy as np
from typing_extensions import Callable, Tuple

from experiments.physical_pick_up.physical_simulation_preparation import (
    PR2PhysicalSimulationPreparation,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import (
    StaticJointState,
    TorsoState,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from krrood.random_events.interval import SimpleInterval, closed
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
from semantic_digital_twin.robots.tracy import Tracy
from semantic_digital_twin.semantic_annotations.semantic_annotations import Table
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Color, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

# %% where objects stand


@dataclass
class ObjectPlacement:
    """
    Where an object stands: the middle of its footprint, in the world frame, and how far
    it is turned about the vertical axis.
    """

    x: float
    """
    The x-coordinate of the middle of the object's footprint, in meters.
    """

    y: float
    """
    The y-coordinate of the middle of the object's footprint, in meters.
    """

    yaw: float = 0.0
    """
    How far the object is turned about the vertical axis from how it is modeled, in
    radians.
    """


@dataclass
class PickUpArea:
    """
    A rectangle on a horizontal surface where objects stand for a robot to pick them up,
    within reach of the robot's arm.
    """

    height: float
    """
    The height of the surface above the floor, in meters.
    """

    x: SimpleInterval
    """
    Where the middle of an object's footprint may be along the world's x-axis.
    """

    y: SimpleInterval
    """
    Where the middle of an object's footprint may be along the world's y-axis.
    """

    def middle(self) -> ObjectPlacement:
        """
        :return: The middle of the area, with the object turned as it is modeled.
        """
        return ObjectPlacement(
            x=(self.x.lower + self.x.upper) / 2, y=(self.y.lower + self.y.upper) / 2
        )

    def random_placement(
        self, generator: np.random.Generator, maximum_yaw: float
    ) -> ObjectPlacement:
        """
        :param generator: The source of randomness.
        :param maximum_yaw: How far the object may be turned either way, in radians.
        :return: A placement drawn uniformly within the area and the turn.
        """
        return ObjectPlacement(
            x=float(generator.uniform(self.x.lower, self.x.upper)),
            y=float(generator.uniform(self.y.lower, self.y.upper)),
            yaw=float(generator.uniform(-maximum_yaw, maximum_yaw)),
        )


# %% robots


class RobotSetup(ABC):
    """
    How a robot is put into a pick-up scene, which of its arms picks up, and where the
    objects it picks up stand.
    """

    @abstractmethod
    def spawn(self, world: World) -> AbstractRobot:
        """
        :param world: The world to put the robot into.
        :return: The robot, prepared for physical simulation and in its start
            configuration.
        """

    @abstractmethod
    def arm(self, robot: AbstractRobot) -> Arm:
        """
        :param robot: The robot this setup spawned.
        :return: The arm that picks objects up.
        """

    @staticmethod
    def _park_arms(world: World, robot: AbstractRobot) -> None:
        """
        Put every arm of the robot into its parking configuration.

        :param world: The world the robot is in.
        :param robot: The robot.
        """
        for arm in robot.all_arms:
            arm.get_joint_state_by_type(state_type=StaticJointState.PARK).apply_to(
                world=world
            )
        world.notify_state_change()

    @abstractmethod
    def add_pick_up_area(self, world: World, robot: AbstractRobot) -> PickUpArea:
        """
        Add what the objects stand on, unless the robot brings it along.

        :param world: The world the robot was spawned into.
        :param robot: The robot this setup spawned.
        :return: Where objects stand for the robot to pick them up.
        """


@dataclass
class PR2Setup(RobotSetup):
    """
    A PR2 standing at the world's origin, facing a table along the x-axis, picking up
    with its left arm.
    """

    grip_torque: float = 8.0
    """
    The torque the finger servos press an object with, in newton meters.
    """

    table_scale: Scale = field(default_factory=lambda: Scale(x=0.6, y=1.0, z=0.72))
    """
    Depth, width and height of the table.
    """

    table_position: Point3Dimensional = field(
        default_factory=lambda: Point3Dimensional(0.85, 0.0, 0.0)
    )
    """
    Where the middle of the table stands on the floor.
    """

    reachable_x: SimpleInterval = field(
        default_factory=lambda: closed(0.62, 0.74).simple_sets[0]
    )
    """
    Where along the x-axis the left arm reaches objects on the table.
    """

    reachable_y: SimpleInterval = field(
        default_factory=lambda: closed(0.08, 0.22).simple_sets[0]
    )
    """
    Where along the y-axis the left arm reaches objects on the table.
    """

    def spawn(self, world: World) -> PR2:
        robot = RobotSpecification(semantic_annotation_type=PR2).spawn(world=world)
        PR2PhysicalSimulationPreparation(
            robot=robot, grip_torque=self.grip_torque
        ).apply()
        robot.mobile_base.torso.get_joint_state_by_type(
            state_type=TorsoState.HIGH
        ).apply_to(world=world)
        self._park_arms(world, robot)
        return robot

    def arm(self, robot: PR2) -> Arm:
        return robot.left_arm

    def add_pick_up_area(self, world: World, robot: PR2) -> PickUpArea:
        body = Body(name=PrefixedName(name="table"))
        box = Box(
            origin=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                reference_frame=body
            ),
            scale=self.table_scale,
            color=Color(0.6, 0.45, 0.3, 1.0),
        )
        body.collision = ShapeCollection(shapes=[box], reference_frame=body)
        body.visual = ShapeCollection(shapes=[box], reference_frame=body)
        x, y, _ = self.table_position.to_np()[:3]
        with world.modify_world():
            world.add_connection(
                connection=FixedConnection(
                    parent=world.root,
                    child=body,
                    parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        x=x,
                        y=y,
                        z=self.table_scale.z / 2,
                        reference_frame=world.root,
                    ),
                )
            )
            world.add_semantic_annotation(semantic_annotation=Table(root=body))
        return PickUpArea(
            height=self.table_scale.z, x=self.reachable_x, y=self.reachable_y
        )


class ArmBody(StrEnum):
    """
    The ends of the names of the bodies of one of Tracy's UR10e arms.
    """

    BASE = "base_link_inertia"
    """
    The base the arm is mounted with.
    """

    FOREARM = "forearm_link"
    """
    The forearm.
    """


@dataclass
class TracySetup(RobotSetup):
    """
    Tracy at the world's origin, its two arms mounted at the near end of its own table,
    picking up with its left arm from that table.
    """

    reachable_x: SimpleInterval = field(
        default_factory=lambda: closed(0.55, 0.75).simple_sets[0]
    )
    """
    Where along the x-axis the left arm reaches objects on the table.
    """

    reachable_y: SimpleInterval = field(
        default_factory=lambda: closed(0.15, 0.35).simple_sets[0]
    )
    """
    Where along the y-axis the left arm reaches objects on the table.
    """

    def spawn(self, world: World) -> Tracy:
        """
        In MuJoCo each arm's forearm touches the arm's own base in every pose, which
        holds the shoulder and the elbow away from where their servos drive them; so
        the two bodies are allowed to collide, which MuJoCo then does not check.
        """
        robot = RobotSpecification(semantic_annotation_type=Tracy).spawn(world=world)
        with world.modify_world():
            for arm in robot.all_arms:
                world.collision_manager.add_ignore_collision_rule(
                    rule=AllowCollisionBetweenGroups(
                        body_group_a=[self._arm_body(arm, ArmBody.BASE)],
                        body_group_b=[self._arm_body(arm, ArmBody.FOREARM)],
                    )
                )
        self._park_arms(world, robot)
        return robot

    @staticmethod
    def _arm_body(arm: Arm, arm_body: ArmBody) -> Body:
        """
        :param arm: One of Tracy's arms.
        :param arm_body: Which of its bodies.
        :return: That body of the arm.
        """
        [body] = [body for body in arm.bodies if body.name.name.endswith(arm_body)]
        return body

    def arm(self, robot: Tracy) -> Arm:
        return robot.left_arm

    def add_pick_up_area(self, world: World, robot: Tracy) -> PickUpArea:
        return PickUpArea(
            height=robot.table.top_z, x=self.reachable_x, y=self.reachable_y
        )


# %% choosing a robot


class PickUpRobot(Enum):
    """
    The robots that can pick objects up in the experiment.
    """

    PR2 = PR2Setup()
    """
    A PR2 picking up from a table in front of it with its left arm.
    """

    TRACY = TracySetup()
    """
    Tracy picking up from its own table with its left arm.
    """

    def __reduce_ex__(self, protocol: int) -> Tuple[Callable, Tuple]:
        """
        Pickle the robot by its name: its setup holds symbolic expressions that cannot
        be pickled, and another process builds the same setup anyway.
        """
        return operator.getitem, (type(self), self.name)
