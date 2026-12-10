"""
Drawing plans of actions from a relational circuit learned from plans, where the actions
refer to entities of the world the plans run in.
"""

from __future__ import annotations

import numpy as np

from coraplex.robot_plans.actions.core.robot_body import MoveManipulatorAction
from cramph.composites import Sequence
from krrood.entity_query_language.factories import a
from krrood.parametrization.model_registries import RelationalCircuitRegistry
from krrood.parametrization.probabilistic_backend import ProbabilisticBackend
from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
    RelationalProbabilisticCircuit,
)
from krrood_spatial_math.spatial_types import Pose3Dimensional
from semantic_digital_twin.world_description.world_entity_features import (
    WorldEntityCandidates,
)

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
