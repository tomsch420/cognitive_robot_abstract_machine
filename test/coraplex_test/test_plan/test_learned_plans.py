"""
Drawing plans of actions from a relational circuit learned from plans, where the actions
refer to entities of the world the plans run in.
"""

from __future__ import annotations

import numpy as np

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
from krrood.entity_query_language.factories import a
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
    Pose3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Elevator,
    FirstFloor,
    Sponge,
    Whisk,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body
from semantic_digital_twin.world_description.world_entity_features import (
    WorldEntityCandidates,
)

# %% drawing from a tensorized circuit learned from plans


def tensorized_learning_method() -> LayeredLearning:
    """
    :return: A fresh method that fits a tensorized circuit, one for every circuit, since
        fitting keeps the fitted tree in the method.
    """
    return LayeredLearning(method=JointProbabilityTree(minimum_samples_per_leaf=0.2))


def backend_learned_from(
    *, plans: list[Sequence], world: World, follows_optional_fields: bool = False
) -> ProbabilisticBackend:
    """
    :param plans: The training plans.
    :param world: The world whose entities the drawn plans refer to.
    :param follows_optional_fields: Whether optional fields holding dataclasses are
        drawn.
    :return: A backend drawing from a tensorized circuit fitted on the plans.
    """
    return ProbabilisticBackend(
        model_registry=RelationalCircuitRegistry(
            relational_probabilistic_circuit=RelationalProbabilisticCircuit(
                entity_features=WorldEntityCandidates.entity_features,
                learning_method=tensorized_learning_method(),
                part_learning_methods=PartLearningMethods(
                    default=tensorized_learning_method()
                ),
            ).fit(instances=plans)
        ),
        entity_candidates=WorldEntityCandidates(world=world),
        follows_optional_fields=follows_optional_fields,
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
    backend = ProbabilisticBackend(
        model_registry=RelationalCircuitRegistry(
            relational_probabilistic_circuit=RelationalProbabilisticCircuit(
                entity_features=WorldEntityCandidates.entity_features
            ).fit(instances=plans)
        ),
        entity_candidates=WorldEntityCandidates(world=world),
    )
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=10).evaluate(backend=backend))
    assert len(drawn) == 10
    assert all(plan.nodes[0].arm is robot.left_arm for plan in drawn)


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
    backend = backend_learned_from(plans=plans, world=world)
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    assert all(plan.nodes[0].two_finger_gripper is gripper for plan in drawn)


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
    backend = backend_learned_from(plans=plans, world=world)
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    assert all(plan.nodes[0].tool is whisks[0] for plan in drawn)
    assert all(plan.nodes[0].container is container for plan in drawn)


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
    backend = backend_learned_from(
        plans=plans, world=world, follows_optional_fields=True
    )
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    assert all(plan.nodes[0].surface is None for plan in drawn)
    assert all(2.0 <= float(plan.nodes[0].target_pose.x) <= 2.5 for plan in drawn)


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
    backend = backend_learned_from(plans=plans, world=world)
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    assert all(plan.nodes[0].elevator is elevator for plan in drawn)
    assert all(plan.nodes[0].target_floor is first_floor for plan in drawn)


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
    backend = backend_learned_from(plans=plans, world=world)
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    waypoints = [
        pose for plan in drawn for pose in plan.nodes[0].target_locations.poses
    ]
    assert all(len(plan.nodes[0].target_locations.poses) == 2 for plan in drawn)
    assert all(1.0 <= float(pose.x) <= 1.5 for pose in waypoints)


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
    backend = backend_learned_from(plans=plans, world=world)
    np.random.seed(0)
    drawn = list(a(Sequence)().limit(n=5).evaluate(backend=backend))
    configurations = [plan.nodes[0].gripper_configuration for plan in drawn]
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
