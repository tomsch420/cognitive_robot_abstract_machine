"""
Tests of the primitives performed by a Panda arm in robosuite; skipped where robosuite
is not installed.
"""

from __future__ import annotations

import pytest
from typing_extensions import TYPE_CHECKING

from experiments.structure_campaigns.robosuite_primitives.primitives import (
    Grasp,
    Lift,
    Reach,
    Release,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    ManipulationParameters,
    ManipulationParametersWithSteps,
)

if TYPE_CHECKING:
    from experiments.structure_campaigns.robosuite_primitives.robosuite_environment import (
        ObjectPlacementTask,
    )

robosuite_environment = pytest.importorskip(
    "experiments.structure_campaigns.robosuite_primitives.robosuite_environment"
)

# %% lifting


def test_a_panda_arm_lifts_the_cube_by_reaching_grasping_and_lifting():
    trial = robosuite_environment.RobosuiteManipulation(
        task=robosuite_environment.LiftTask()
    ).perform(
        parameters=ManipulationParametersWithSteps(
            trial_parameters=ManipulationParameters(speed=1.0),
            steps=[
                Reach(offset_x=0.0, offset_y=0.0, height=0.1),
                Grasp(height=0.0),
                Lift(height=0.2),
            ],
        )
    )
    assert trial.succeeded


# %% putting an object down at a target


@pytest.mark.parametrize(
    "task_type, seed, grasping_height",
    [
        (robosuite_environment.StackTask, 0, 0.0),
        (robosuite_environment.PickPlaceBreadTask, 0, 0.0),
        (robosuite_environment.PickPlaceCanTask, 0, 0.0),
        (robosuite_environment.PickPlaceMilkTask, 0, 0.02),
        (robosuite_environment.PickPlaceCerealTask, 3, 0.02),
        (robosuite_environment.NutAssemblyRoundTask, 1, 0.0),
        (robosuite_environment.NutAssemblySquareTask, 1, 0.0),
    ],
)
def test_a_panda_arm_puts_the_object_down_at_its_target(
    task_type: type[ObjectPlacementTask], seed: int, grasping_height: float
):
    trial = robosuite_environment.RobosuiteManipulation(
        task=task_type(), seed=seed
    ).perform(
        parameters=ManipulationParametersWithSteps(
            trial_parameters=ManipulationParameters(speed=1.0),
            steps=[
                Reach(offset_x=0.0, offset_y=0.0, height=0.1),
                Grasp(height=grasping_height),
                Lift(height=0.2),
                Reach(offset_x=0.0, offset_y=0.0, height=0.1),
                Release(),
            ],
        )
    )
    assert trial.succeeded
