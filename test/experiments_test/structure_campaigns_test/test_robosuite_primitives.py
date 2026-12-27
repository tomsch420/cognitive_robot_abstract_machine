"""
Tests of manipulation campaigns on primitives, against a point gripper and, where it is
installed, robosuite.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from krrood.bounds import Bounds


from experiments.structure_campaigns.evaluation import CampaignMethod
from experiments.structure_campaigns.robosuite_primitives.evaluation import (
    ManipulationEvaluation,
)
from experiments.structure_campaigns.robosuite_primitives.exceptions import (
    NoBoundsOfPrimitiveKindError,
    TooManyPrimitivesForSlotsError,
)
from experiments.structure_campaigns.robosuite_primitives.primitives import (
    Grasp,
    Lift,
    PrimitiveKind,
    Push,
    Reach,
    Release,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    ManipulationParameters,
    ManipulationParametersWithSteps,
    ManipulationSpace,
    PrimitiveStructureSpace,
    ReachBounds,
)

from .point_gripper import PointGripperEpisode, PointGripperLifting

# %% the primitives


@pytest.fixture
def episode():
    return PointGripperEpisode(cube_position=np.array([0.1, 0.2, 0.0]))


def test_reaching_moves_the_gripper_beside_and_above_the_reference_point(episode):
    Reach(offset_x=0.01, offset_y=-0.02, height=0.1).perform(
        environment=episode, speed=1.0
    )
    assert episode.gripper_position == pytest.approx([0.11, 0.18, 0.1])


def test_grasping_closes_the_gripper_at_a_height_above_the_reference_point(episode):
    episode.gripper_position = np.array([0.1, 0.2, 0.3])
    Grasp(height=0.01).perform(environment=episode, speed=1.0)
    assert (episode.gripper_position.tolist(), episode.holds_cube) == (
        pytest.approx([0.1, 0.2, 0.01]),
        True,
    )


def test_lifting_moves_the_gripper_straight_up(episode):
    Lift(height=0.2).perform(environment=episode, speed=1.0)
    assert episode.gripper_position == pytest.approx([0.0, 0.0, 0.5])


def test_pushing_moves_the_gripper_horizontally_in_its_direction(episode):
    Push(direction=math.pi / 2, distance=0.1).perform(environment=episode, speed=1.0)
    assert episode.gripper_position == pytest.approx([0.0, 0.1, 0.3])


def test_releasing_opens_the_gripper(episode):
    episode.holds_cube = True
    Release().perform(environment=episode, speed=1.0)
    assert not episode.holds_cube


# %% the structures and their slots


def test_the_structures_are_every_sequence_of_up_to_five_primitives():
    assert len(PrimitiveStructureSpace().structures()) == sum(
        5**number_of_steps for number_of_steps in range(1, 6)
    )


@pytest.fixture
def reach_grasp_lift():
    return ManipulationParametersWithSteps(
        trial_parameters=ManipulationParameters(speed=0.5),
        steps=[
            Reach(offset_x=0.01, offset_y=-0.02, height=0.1),
            Grasp(height=0.01),
            Lift(height=0.2),
        ],
    )


def test_the_slots_of_a_structure_hold_its_primitives_and_then_none(reach_grasp_lift):
    flat = PrimitiveStructureSpace().to_flat_parameters(parameters=reach_grasp_lift)
    assert [slot.kind for slot in flat.slots] == [
        PrimitiveKind.REACH,
        PrimitiveKind.GRASP,
        PrimitiveKind.LIFT,
        PrimitiveKind.NONE,
        PrimitiveKind.NONE,
    ]


def test_the_primitives_of_the_slots_of_a_structure_are_its_primitives(
    reach_grasp_lift,
):
    space = PrimitiveStructureSpace()
    restored = space.to_parameters_with_steps(
        parameters=space.to_flat_parameters(parameters=reach_grasp_lift)
    )
    assert [type(step) for step in restored.steps] == [Reach, Grasp, Lift]
    assert restored.steps[0].offset_y == pytest.approx(
        reach_grasp_lift.steps[0].offset_y
    )
    assert restored.trial_parameters == reach_grasp_lift.trial_parameters


def test_slots_drawn_with_the_values_of_their_kinds_hold_the_kinds(reach_grasp_lift):
    space = PrimitiveStructureSpace()
    flat = space.to_flat_parameters(parameters=reach_grasp_lift)
    flat.first_slot_kind = PrimitiveKind.REACH.value
    flat.fourth_slot_kind = PrimitiveKind.NONE.value
    assert [
        type(step) for step in space.to_parameters_with_steps(parameters=flat).steps
    ] == [Reach, Grasp, Lift]


def test_more_primitives_than_the_flat_parameters_have_slots_for_are_refused():
    with pytest.raises(TooManyPrimitivesForSlotsError):
        PrimitiveStructureSpace(maximum_number_of_steps=6)


def test_flat_trials_drawn_near_successes_keep_to_the_speeds_of_the_structures():
    slow = Bounds(lower=0.3, upper=0.4)
    evaluation = ManipulationEvaluation(
        performer=PointGripperLifting(),
        structure_space=PrimitiveStructureSpace(
            maximum_number_of_steps=3, parameter_space=ManipulationSpace(speed=slow)
        ),
        first_round_size=400,
    )
    trials = [
        evaluation.to_flat_trial(trial=trial)
        for trial in evaluation.perform_first_round()
    ]
    drawn = evaluation.draw_flat_parameters(
        method=CampaignMethod.FLAT_NEAR_SUCCESSES, round_index=1, trials=trials
    )
    assert all(slow.lower <= parameters.speed < slow.upper for parameters in drawn)


def test_a_kind_of_primitive_without_bounds_is_refused():
    with pytest.raises(NoBoundsOfPrimitiveKindError):
        PrimitiveStructureSpace(primitive_bounds=[ReachBounds()]).bounds_of_kind(
            kind=PrimitiveKind.LIFT
        )


# %% performing manipulations


def test_reaching_grasping_and_lifting_the_cube_succeeds(reach_grasp_lift):
    reach_grasp_lift.steps[0] = Reach(offset_x=0.0, offset_y=0.0, height=0.1)
    reach_grasp_lift.steps[1] = Grasp(height=0.0)
    assert PointGripperLifting().perform(parameters=reach_grasp_lift).succeeded


def test_releasing_the_cube_after_lifting_it_fails(reach_grasp_lift):
    reach_grasp_lift.steps[0] = Reach(offset_x=0.0, offset_y=0.0, height=0.1)
    reach_grasp_lift.steps[1] = Grasp(height=0.0)
    reach_grasp_lift.steps.append(Release())
    assert not PointGripperLifting().perform(parameters=reach_grasp_lift).succeeded


def test_a_manipulation_lasts_as_long_as_its_primitives_without_resting(
    reach_grasp_lift,
):
    trial = PointGripperLifting().perform(parameters=reach_grasp_lift)
    assert (
        trial.measurements.duration
        == PointGripperEpisode(
            cube_position=np.zeros(3), number_of_motions=4
        ).elapsed_time
    )


# %% the evaluation


@pytest.fixture(scope="module")
def short_evaluation_results():
    """
    Two rounds of every method on the point gripper, with up to three primitives.
    """
    return ManipulationEvaluation(
        performer=PointGripperLifting(),
        structure_space=PrimitiveStructureSpace(maximum_number_of_steps=3),
        number_of_rounds=2,
        first_round_size=400,
        trials_per_round=150,
    ).run_campaigns()


def test_the_structure_trees_are_fitted_with_the_learning_of_the_evaluation():
    evaluation = ManipulationEvaluation(performer=PointGripperLifting())
    model = evaluation.create_method_model(
        method=CampaignMethod.STRUCTURE_FROM_JOINT_PROBABILITY_TREES, trials=[]
    )
    assert model.learning_method is evaluation.joint_probability_tree_learning


def test_every_method_runs_every_round_of_the_manipulations(short_evaluation_results):
    assert [
        (result.method, result.round_index) for result in short_evaluation_results
    ] == [(method, round_index) for method in CampaignMethod for round_index in (0, 1)]


def test_every_campaign_starts_from_the_same_manipulations(short_evaluation_results):
    first_rounds = {
        (result.success_rate, result.number_of_successful_structures)
        for result in short_evaluation_results
        if result.round_index == 0
    }
    assert len(first_rounds) == 1


def test_drawing_the_primitives_of_successes_succeeds_more_often_than_exploring(
    short_evaluation_results,
):
    second_round = {
        result.method: result.success_rate
        for result in short_evaluation_results
        if result.round_index == 1
    }
    assert (
        second_round[CampaignMethod.STRUCTURE_FROM_JOINT_PROBABILITY_TREES]
        > second_round[CampaignMethod.EXPLORING_ONLY]
    )
