"""
Structure campaigns on a synthetic table in the layout of NAS-Bench-201.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from krrood.bounds import Bounds

from experiments.structure_campaigns.evaluation import CampaignMethod
from experiments.structure_campaigns.nasbench201.evaluation import NasBench201Evaluation
from experiments.structure_campaigns.nasbench201.table import (
    CellOperationKind,
    NasBench201Dataset,
    NasBench201Metric,
    NasBench201Table,
)
from experiments.structure_campaigns.nasbench201.trials import (
    AveragePooling3x3,
    CellStructureSpace,
    CellTrainingParameters,
    Convolution1x1,
    Convolution3x3,
    FlatCellParameters,
    SkipConnection,
    TabulatedCellTraining,
    TrainingParameters,
    TrainingSpace,
    Zero,
)

# %% the table


def test_the_table_of_one_dataset_is_read_from_the_files_of_the_blackbox(
    table_directory, synthetic_table
):
    table = NasBench201Table.from_directory(
        directory=table_directory, dataset=NasBench201Dataset.CIFAR100
    )
    assert np.array_equal(table.operations, synthetic_table.operations)
    assert np.array_equal(table.evaluations, synthetic_table.evaluations)


def test_an_evaluation_is_read_after_the_epochs_it_names(synthetic_table):
    operations = (CellOperationKind.CONVOLUTION_3X3,) * 6
    evaluation = synthetic_table.evaluation(operations=operations, seed=1, epochs=3)
    metrics = synthetic_table.evaluations[
        synthetic_table.cell_indices[operations], 1, 2
    ]
    assert evaluation.validation_accuracy == pytest.approx(
        1.0 - metrics[NasBench201Metric.VALIDATION_ERROR]
    )
    assert evaluation.elapsed_time == pytest.approx(
        metrics[NasBench201Metric.ELAPSED_TIME]
    )


# %% trials


@pytest.fixture
def cell_of_every_kind() -> CellTrainingParameters:
    """
    A cell with an operation of every kind and a 3x3 convolution twice, trained for a
    little over 4 epochs.
    """
    return CellTrainingParameters(
        trial_parameters=TrainingParameters(epochs=4.2),
        steps=[
            Zero(),
            SkipConnection(),
            Convolution1x1(),
            Convolution3x3(),
            AveragePooling3x3(),
            Convolution3x3(),
        ],
    )


def test_the_operations_of_a_cell_are_its_steps_in_order(cell_of_every_kind):
    flat = FlatCellParameters.from_cell_training_parameters(
        parameters=cell_of_every_kind
    )
    assert flat.operations == tuple(
        step.operation_kind for step in cell_of_every_kind.steps
    )
    assert flat.epochs == cell_of_every_kind.trial_parameters.epochs


def test_a_started_epoch_is_trained_to_its_end(synthetic_table, cell_of_every_kind):
    performer = TabulatedCellTraining(
        table=synthetic_table, generator=np.random.default_rng(0)
    )
    trial = performer.perform(parameters=cell_of_every_kind)
    seed = int(np.random.default_rng(0).integers(synthetic_table.number_of_seeds))
    assert (
        trial.measurements.training_time
        == synthetic_table.evaluation(
            operations=tuple(step.operation_kind for step in cell_of_every_kind.steps),
            seed=seed,
            epochs=math.ceil(cell_of_every_kind.trial_parameters.epochs),
        ).elapsed_time
    )
    assert trial.steps == cell_of_every_kind.steps


def test_a_training_run_succeeds_when_accurate_enough_in_time(
    synthetic_table, cell_of_every_kind
):
    trial = TabulatedCellTraining(
        table=synthetic_table, generator=np.random.default_rng(0)
    ).perform(parameters=cell_of_every_kind)
    accurate = TabulatedCellTraining(
        table=synthetic_table,
        accuracy_threshold=trial.measurements.validation_accuracy,
        training_time_budget=trial.measurements.training_time,
        generator=np.random.default_rng(0),
    )
    too_slow = TabulatedCellTraining(
        table=synthetic_table,
        accuracy_threshold=trial.measurements.validation_accuracy,
        training_time_budget=trial.measurements.training_time - 1.0,
        generator=np.random.default_rng(0),
    )
    assert accurate.perform(parameters=cell_of_every_kind).succeeded
    assert not too_slow.perform(parameters=cell_of_every_kind).succeeded


def test_the_structures_of_a_cell_are_every_choice_of_six_operations():
    structures = CellStructureSpace().structures()
    assert len(structures) == len(CellOperationKind) ** 6
    assert {len(structure) for structure in structures} == {6}


# %% the evaluation


@pytest.fixture(scope="module")
def short_evaluation_results(synthetic_table):
    """
    Two rounds of every method on the synthetic table, where cells of many 3x3
    convolutions trained long enough, but not too long, succeed.
    """
    return NasBench201Evaluation(
        performer=TabulatedCellTraining(
            table=synthetic_table, accuracy_threshold=0.6, training_time_budget=900.0
        ),
        number_of_rounds=2,
        first_round_size=150,
        trials_per_round=150,
        structure_space=CellStructureSpace(
            parameter_space=TrainingSpace(epochs=Bounds(lower=1.0, upper=20.0))
        ),
    ).run_campaigns()


def test_every_method_runs_every_round(short_evaluation_results):
    assert [
        (result.method, result.round_index) for result in short_evaluation_results
    ] == [(method, round_index) for method in CampaignMethod for round_index in (0, 1)]


def test_every_campaign_explores_the_same_cells_first(short_evaluation_results):
    first_rounds = [
        result for result in short_evaluation_results if result.round_index == 0
    ]
    assert (
        len(
            {
                (result.success_rate, result.number_of_successful_structures)
                for result in first_rounds
            }
        )
        == 1
    )


def test_drawing_the_structure_of_successes_succeeds_more_often_than_exploring(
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
