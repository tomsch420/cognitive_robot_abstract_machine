"""
Tests of the primitives performed by a Panda arm in robosuite; skipped where robosuite
is not installed.
"""

from __future__ import annotations

import pytest

from experiments.structure_campaigns.robosuite_primitives.primitives import (
    Grasp,
    Lift,
    Reach,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    ManipulationParameters,
    ManipulationParametersWithSteps,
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
