"""
Learning and drawing plans whose steps get their parameters from parameter mixins, look
for a class of item, and drive to a spot that computes from its coordinates.
"""

from __future__ import annotations

import numpy as np
import pytest

from krrood.entity_query_language.factories import a, type_
from krrood.parametrization.feature_extraction.feature_extractor import (
    FeatureExtractor,
)
from krrood.parametrization.feature_extraction.entity_features import EntityFeatures
from krrood.parametrization.model_registries import RelationalCircuitRegistry
from krrood.parametrization.probabilistic_backend import ProbabilisticBackend
from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
    RelationalProbabilisticCircuit,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.structure_distribution import (
    StructureGrounding,
)

from ..dataset.plan_step_grippers import GripperFeatures, GripperRack
from ..dataset.plan_steps import (
    Cup,
    DriveStep,
    FloorGoal,
    GraspStep,
    InspectStep,
    LiftHeight,
    LiftStep,
    StepPlan,
    StepPlanWriter,
)

# %% fixtures


@pytest.fixture
def plans() -> list[StepPlan]:
    return StepPlanWriter().plans(count=30, seed=0)


@pytest.fixture
def plan_circuit(plans) -> RelationalProbabilisticCircuit:
    return RelationalProbabilisticCircuit(entity_features=(GripperFeatures,)).fit(
        instances=plans
    )


@pytest.fixture
def plan_registry(plan_circuit) -> RelationalCircuitRegistry:
    return RelationalCircuitRegistry(relational_probabilistic_circuit=plan_circuit)


def feature_names(
    instances: list, entity_features: tuple[type[EntityFeatures], ...] = ()
) -> set[str]:
    """
    :return: The names of the features the extractor finds in the instances.
    """
    return {
        feature.get_clean_name_from_mapped_variable()
        for feature in FeatureExtractor.from_instances(
            instances=instances, entity_features=entity_features
        ).features
    }


def steps_of_structures(structures) -> set[tuple[type, ...]]:
    """
    :return: The classes of the steps of every structure of the distribution.
    """
    return {
        tuple(structure.part_classes["steps"])
        for structure in structures.most_probable_structures()
    }


def drawn_plans(registry: RelationalCircuitRegistry, query) -> list[StepPlan]:
    """
    :return: Plans the probabilistic backend draws for the query.
    """
    np.random.seed(0)
    backend = ProbabilisticBackend(
        model_registry=registry, entity_candidates=GripperRack()
    )
    return list(query.limit(n=20).evaluate(backend=backend))


# %% the fields of parameter mixins


def test_the_fields_parameter_mixins_add_are_features(plans):
    drives = [
        step for plan in plans for step in plan.steps if isinstance(step, DriveStep)
    ]
    assert {"drive_speed", "floor_goal.x", "floor_goal.y"} <= feature_names(drives)


def test_a_field_holding_a_class_is_a_feature(plans):
    inspections = [
        step for plan in plans for step in plan.steps if isinstance(step, InspectStep)
    ]
    assert "looked_for" in feature_names(inspections)


def test_drawn_steps_hold_the_parameters_their_mixins_add(plan_registry):
    steps = [
        step
        for plan in drawn_plans(plan_registry, a(StepPlan)())
        for step in plan.steps
    ]
    assert all(
        isinstance(step.lift_height, LiftHeight)
        for step in steps
        if isinstance(step, LiftStep)
    )
    assert all(
        isinstance(step.drive_speed, float) and isinstance(step.floor_goal, FloorGoal)
        for step in steps
        if isinstance(step, DriveStep)
    )


def test_drawn_steps_hold_the_classes_they_look_for(plan_registry):
    steps = [
        step
        for plan in drawn_plans(plan_registry, a(StepPlan)())
        for step in plan.steps
        if isinstance(step, InspectStep)
    ]
    assert steps
    assert {step.looked_for for step in steps} == {Cup}


def open_steps_of_structures(plan_circuit) -> set[tuple[type, ...]]:
    """
    :return: The classes of the steps of every structure of a plan left open.
    """
    return steps_of_structures(
        StructureGrounding(relational_circuit=plan_circuit).ground(query=a(StepPlan)())
    )


def test_a_condition_on_a_mixin_parameter_of_the_last_step_selects_structures(
    plan_circuit, plan_registry
):
    plan = a(StepPlan)()
    plan.where(plan.steps[-1].lift_height == LiftHeight.HIGH)
    structures = StructureGrounding(
        relational_circuit=plan_circuit, parameter_models=plan_registry
    ).ground(query=plan)
    assert steps_of_structures(structures) == {
        steps
        for steps in open_steps_of_structures(plan_circuit)
        if steps[-1] is LiftStep
    }


def test_a_condition_on_a_class_held_by_a_step_selects_structures(
    plan_circuit, plan_registry
):
    plan = a(StepPlan)()
    plan.where(plan.steps[-1].looked_for == Cup)
    structures = StructureGrounding(
        relational_circuit=plan_circuit, parameter_models=plan_registry
    ).ground(query=plan)
    assert steps_of_structures(structures) == {
        steps
        for steps in open_steps_of_structures(plan_circuit)
        if steps[-1] is InspectStep
    }


# %% parts that compute from their fields


def test_a_step_whose_goal_computes_from_its_fields_is_drawn(plan_registry):
    plan = a(StepPlan)()
    plan.where(type_(plan.steps[0]) == DriveStep)
    drives = [plan.steps[0] for plan in drawn_plans(plan_registry, plan)]
    assert len(drives) == 20
    assert all(
        drive.floor_goal.distance
        == pytest.approx(np.hypot(drive.floor_goal.x, drive.floor_goal.y))
        for drive in drives
    )


# %% entities a step refers to


def test_an_entity_is_learned_by_its_features_alone(plans):
    grasps = [
        step for plan in plans for step in plan.steps if isinstance(step, GraspStep)
    ]
    names = feature_names(grasps, entity_features=(GripperFeatures,))
    assert "gripper.mount_height" in names
    assert "gripper.serial_number" not in names


def test_an_entity_without_declared_features_is_learned_as_an_instance(plans):
    grasps = [
        step for plan in plans for step in plan.steps if isinstance(step, GraspStep)
    ]
    assert {"gripper.mount_height", "gripper.serial_number"} <= feature_names(grasps)


def test_entities_given_themselves_are_learned_by_their_features_alone():
    grippers = [GripperRack().low_gripper]
    assert feature_names(grippers, entity_features=(GripperFeatures,)) == {
        "mount_height"
    }


def test_a_drawn_step_chooses_the_entity_whose_features_fit(plan_registry):
    rack = GripperRack()
    plan = a(StepPlan)()
    plan.where(type_(plan.steps[0]) == GraspStep)
    np.random.seed(0)
    backend = ProbabilisticBackend(model_registry=plan_registry, entity_candidates=rack)
    grasps = [drawn.steps[0] for drawn in plan.limit(n=20).evaluate(backend=backend)]
    assert len(grasps) == 20
    assert all(grasp.gripper is rack.high_gripper for grasp in grasps)
