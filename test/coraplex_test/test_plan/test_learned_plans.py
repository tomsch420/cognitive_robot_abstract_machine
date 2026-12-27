"""
Drawing plans of actions from a relational circuit learned from plans, where the actions
refer to entities of the world the plans run in.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pytest
from typing_extensions import Self, TypeVar

from coraplex.robot_plans.actions.composite.tool_based import (
    MixingAction,
    WipingAction,
)
from coraplex.robot_plans.actions.core.navigation import ElevatorNavigation
from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveFingersToWidthAction,
    MoveManipulatorAction,
    SetGripperAction,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.datastructures.robots.gripper_configuration import (
    GripperStateConfiguration,
)
from cramph.composites import Sequence
from krrood.entity_query_language.core.mapped_variable import Attribute
from krrood.entity_query_language.core.variable import Variable
from krrood.entity_query_language.exceptions import UnboundPatternVariable
from krrood.entity_query_language.factories import a, variable
from krrood.entity_query_language.query.match import Match
from krrood.entity_query_language.query.unstated_fields import UnstatedFieldTreatment
from krrood.parametrization.feature_extraction.feature_definition import (
    FeatureDefinition,
)
from krrood.parametrization.model_registries import RelationalCircuitRegistry
from krrood.parametrization.probabilistic_backend import ProbabilisticBackend
from krrood.probabilistic_models.learning.learning_method import LayeredLearning
from krrood.probabilistic_models.learning.structure.jpt.jpt import JointProbabilityTree
from krrood.probabilistic_models.probabilistic_circuit.relational.part_learning_methods import (
    PartLearningMethods,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
    RelationalProbabilisticCircuit,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
    Pose3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.pr2 import PR2Gripper
from semantic_digital_twin.robots.robot_parts import (
    Arm,
    EndEffector,
    RobotKinematicChain,
)
from semantic_digital_twin.semantic_annotations.mixins import (
    HasRootKinematicStructureEntity,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Elevator,
    FirstFloor,
    Level,
    Sponge,
    Whisk,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import (
    Body,
    KinematicStructureEntity,
    Region,
    SemanticAnnotation,
)

TStep = TypeVar("TStep")
"""
The class of a drawn step.
"""

TAnnotation = TypeVar("TAnnotation", bound=SemanticAnnotation)
"""
The class of the annotations a drawn step chooses among.
"""

# %% telling the entities of a world apart by where they are


@dataclass(kw_only=True, eq=False)
class KinematicStructureEntityPosition(FeatureDefinition[KinematicStructureEntity]):
    """
    Where a kinematic structure entity is in the world.
    """

    x: float
    """
    The x coordinate relative to the root of the world.
    """

    y: float
    """
    The y coordinate relative to the root of the world.
    """

    z: float
    """
    The z coordinate relative to the root of the world.
    """

    @classmethod
    def from_instance(cls, *, instance: KinematicStructureEntity) -> Self:
        pose = instance.global_pose
        return cls(
            associated_object=instance,
            x=float(pose.x),
            y=float(pose.y),
            z=float(pose.z),
        )


@dataclass(kw_only=True, eq=False)
class BodyFeatures(KinematicStructureEntityPosition, FeatureDefinition[Body]):
    """
    A body is told apart by its position alone.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.visual,
            cls.symbolic_object.collision,
            cls.symbolic_object.collision_spheres,
            cls.symbolic_object.inertial,
            cls.symbolic_object.simulator_additional_properties,
        ]


@dataclass(kw_only=True, eq=False)
class RegionFeatures(KinematicStructureEntityPosition, FeatureDefinition[Region]):
    """
    A region is told apart by its position alone.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.area,
            cls.symbolic_object.simulator_additional_properties,
        ]


@dataclass(kw_only=True, eq=False)
class ArmFeatures(FeatureDefinition[Arm]):
    """
    An arm is told apart by its tip, since the arms of a robot may share their root.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.end_effector,
            cls.symbolic_object.root,
            cls.symbolic_object.source,
            cls.symbolic_object.joint_states,
        ]


@dataclass(kw_only=True, eq=False)
class GripperFeatures(FeatureDefinition[PR2Gripper]):
    """
    A gripper is told apart by its root.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.fingers,
            cls.symbolic_object.joint_states,
            cls.symbolic_object.tool_frame,
        ]


@dataclass(kw_only=True, eq=False)
class WhiskFeatures(FeatureDefinition[Whisk]):
    """
    A whisk is told apart by its root.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.handle,
        ]


@dataclass(kw_only=True, eq=False)
class ElevatorFeatures(FeatureDefinition[Elevator]):
    """
    An elevator is told apart by its root.
    """

    @classmethod
    def excluded_features(cls) -> list[Attribute]:
        return [
            cls.symbolic_object.doors,
            cls.symbolic_object.objects,
            cls.symbolic_object.supporting_surface,
        ]


# %% drawing from a tensorized circuit learned from plans


def tensorized_learning_method() -> LayeredLearning:
    """
    :return: A fresh method that fits a tensorized circuit, one for every circuit, since
        fitting keeps the fitted tree in the method.
    """
    return LayeredLearning(method=JointProbabilityTree(minimum_samples_per_leaf=0.2))


def tensorized_circuit_of(*, plans: list[Sequence]) -> RelationalProbabilisticCircuit:
    """
    :param plans: The training plans.
    :return: A tensorized circuit fitted on the plans.
    """
    return RelationalProbabilisticCircuit(
        learning_method=tensorized_learning_method(),
        part_learning_methods=PartLearningMethods(default=tensorized_learning_method()),
    ).fit(instances=plans)


def drawn_steps(
    *,
    circuit: RelationalProbabilisticCircuit,
    step: Match[TStep],
    count: int = 5,
) -> list[TStep]:
    """
    :param circuit: The circuit learned from plans of one step.
    :param step: The pattern of the step of a drawn plan.
    :param count: How many plans are drawn.
    :return: The step of every drawn plan.
    """
    backend = ProbabilisticBackend(
        model_registry=RelationalCircuitRegistry(
            relational_probabilistic_circuit=circuit
        ),
        unstated_field_treatment=UnstatedFieldTreatment.OVERWRITE_DEFAULTS,
    )
    np.random.seed(0)
    drawn = list(a(Sequence)(nodes=[step]).limit(n=count).evaluate(backend=backend))
    assert len(drawn) == count
    return [plan.nodes[0] for plan in drawn]


def any_annotation_of(
    *, world: World, annotation_type: type[TAnnotation]
) -> Variable[TAnnotation]:
    """
    :param world: The world a drawn step refers to.
    :param annotation_type: The type of the annotation to choose.
    :return: A variable over all annotations of the type in the world.
    """
    return variable(
        annotation_type,
        world.get_semantic_annotations_by_type(
            semantic_annotation_type=annotation_type
        ),
    )


def box_body_in(
    *, world: World, name: str, position: tuple[float, float, float]
) -> Body:
    """
    :param world: The world the body is added to.
    :param name: The name of the body.
    :param position: Where the body is, relative to the world's root.
    :return: A small box body fixed to the world's root.
    """
    shapes = ShapeCollection(shapes=[Box(scale=Scale(x=0.1, y=0.1, z=0.1))])
    body = Body(name=PrefixedName(name=name), collision=shapes, visual=shapes)
    with world.modify_world():
        world.add_kinematic_structure_entity(kinematic_structure_entity=body)
        world.add_connection(
            connection=FixedConnection(
                parent=world.root,
                child=body,
                parent_T_connection_expression=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=position[0],
                    y=position[1],
                    z=position[2],
                    reference_frame=world.root,
                ),
            )
        )
    return body


# %% entities of the world


def test_a_drawn_action_chooses_the_arm_the_training_plans_used(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    generator = np.random.default_rng(0)
    plans = [
        Sequence(
            nodes=[
                MoveManipulatorAction(
                    goal_pose=Pose3Dimensional.from_xyz_rpy(
                        x=float(generator.uniform(0.4, 0.6)),
                        y=float(generator.uniform(0.1, 0.3)),
                        z=1.0,
                        reference_frame=world.root,
                    ),
                    arm=robot.left_arm,
                )
            ]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=RelationalProbabilisticCircuit().fit(instances=plans),
        step=a(MoveManipulatorAction)(
            arm=any_annotation_of(world=world, annotation_type=Arm)
        ),
        count=10,
    )
    assert all(step.arm is robot.left_arm for step in steps)


def test_a_drawn_finger_width_chooses_the_gripper_the_training_plans_used(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    generator = np.random.default_rng(0)
    gripper = robot.left_arm.end_effector
    plans = [
        Sequence(
            nodes=[
                MoveFingersToWidthAction(
                    width=float(generator.uniform(0.02, 0.05)),
                    two_finger_gripper=gripper,
                )
            ]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(MoveFingersToWidthAction)(
            two_finger_gripper=any_annotation_of(
                world=world, annotation_type=EndEffector
            )
        ),
    )
    assert all(step.two_finger_gripper is gripper for step in steps)


def test_a_drawn_tool_action_chooses_the_tool_the_training_plans_used(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    container = box_body_in(world=world, name="bowl", position=(2.4, 2.2, 1.0))
    whisks = [
        Whisk(root=box_body_in(world=world, name=f"whisk_{index}", position=position))
        for index, position in enumerate([(1.0, 1.0, 1.0), (3.0, 3.0, 1.0)])
    ]
    with world.modify_world():
        for whisk in whisks:
            world.add_semantic_annotation(semantic_annotation=whisk)
    plans = [
        Sequence(
            nodes=[
                MixingAction(container=container, arm=robot.right_arm, tool=whisks[0])
            ]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(MixingAction)(
            container=variable(Body, world.bodies),
            arm=any_annotation_of(world=world, annotation_type=Arm),
            tool=any_annotation_of(world=world, annotation_type=Whisk),
        ),
    )
    assert all(step.tool is whisks[0] for step in steps)
    assert all(step.container is container for step in steps)


def test_a_drawn_wipe_holds_the_target_pose_the_training_plans_set(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    sponge = Sponge(
        root=box_body_in(world=world, name="sponge", position=(1.0, 1.0, 1.0))
    )
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=sponge)
    generator = np.random.default_rng(0)
    plans = [
        Sequence(
            nodes=[
                WipingAction(
                    arm=robot.right_arm,
                    tool=sponge,
                    target_pose=Pose3Dimensional.from_xyz_rpy(
                        x=float(generator.uniform(2.0, 2.5)),
                        y=2.2,
                        z=1.0,
                        reference_frame=world.root,
                    ),
                )
            ]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(WipingAction)(
            arm=any_annotation_of(world=world, annotation_type=Arm),
            tool=any_annotation_of(world=world, annotation_type=Sponge),
            target_pose=a(Pose3Dimensional)(position=a(Point3Dimensional)()),
        ),
    )
    assert all(step.surface is None for step in steps)
    assert all(2.0 <= float(step.target_pose.x) <= 2.5 for step in steps)


def test_a_drawn_elevator_navigation_rides_the_elevator_of_the_building(
    multi_story_building,
):
    world = multi_story_building
    [elevator] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=Elevator
    )
    [first_floor] = world.get_semantic_annotations_by_type(
        semantic_annotation_type=FirstFloor
    )
    plans = [
        Sequence(
            nodes=[ElevatorNavigation(elevator=elevator, target_floor=first_floor)]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(ElevatorNavigation)(
            elevator=any_annotation_of(world=world, annotation_type=Elevator),
            target_floor=any_annotation_of(world=world, annotation_type=Level),
        ),
    )
    assert all(step.elevator is elevator for step in steps)
    assert all(step.target_floor is first_floor for step in steps)


def test_a_drawn_tool_center_point_path_holds_the_learned_waypoints(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    generator = np.random.default_rng(0)
    plans = [
        Sequence(
            nodes=[
                FollowToolCenterPointPathAction(
                    arm=robot.left_arm,
                    target_locations=PoseTrajectory(
                        poses=[
                            Pose3Dimensional.from_xyz_rpy(
                                x=float(generator.uniform(1.0, 1.5)),
                                y=2.0,
                                z=1.0,
                                reference_frame=world.root,
                            )
                            for _ in range(2)
                        ]
                    ),
                )
            ]
        )
        for _ in range(10)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(FollowToolCenterPointPathAction)(
            arm=any_annotation_of(world=world, annotation_type=Arm)
        ),
    )
    waypoints = [pose for step in steps for pose in step.target_locations.poses]
    assert all(len(step.target_locations.poses) == 2 for step in steps)
    assert all(1.0 <= float(pose.x) <= 1.5 for pose in waypoints)


@pytest.mark.xfail(
    raises=UnboundPatternVariable,
    strict=True,
    reason="A choice among objects of a mapped class held by a single field is not "
    "bound: the circuit names their features with the position of the part.",
)
def test_a_drawn_gripper_setting_holds_the_state_the_training_plans_used(
    apartment_world_pr2_copy_with_context,
):
    world, robot, extensions = apartment_world_pr2_copy_with_context
    gripper = robot.left_arm.end_effector
    plans = [
        Sequence(
            nodes=[
                SetGripperAction(
                    gripper_configuration=gripper.default_configuration(
                        state_type=GripperState.OPEN
                    )
                )
            ]
        )
        for _ in range(10)
    ]
    configurations_of_grippers = [
        end_effector.default_configuration(state_type=state_type)
        for end_effector in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        )
        for state_type in (GripperState.CLOSE, GripperState.OPEN)
    ]
    steps = drawn_steps(
        circuit=tensorized_circuit_of(plans=plans),
        step=a(SetGripperAction)(
            gripper_configuration=variable(
                GripperStateConfiguration, configurations_of_grippers
            )
        ),
    )
    configurations = [step.gripper_configuration for step in steps]
    assert all(
        type(configuration) is GripperStateConfiguration
        for configuration in configurations
    )
    assert all(
        configuration.end_effector is gripper for configuration in configurations
    )
    assert all(
        configuration.state_type is GripperState.OPEN
        for configuration in configurations
    )
