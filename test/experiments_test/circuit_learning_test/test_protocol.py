"""
Tests of the protocol every method of the circuit learning benchmark is evaluated by.
"""

from __future__ import annotations

# %% imports
import dataclasses
from datetime import timedelta
from pathlib import Path

import numpy as np
import pytest
from krrood.random_events.variable import Symbolic
from krrood_compute_resources.devices import Device

from experiments.circuit_learning.database import BenchmarkDatabase
from experiments.circuit_learning.datasets import BenchmarkDataset, DatasetName
from experiments.circuit_learning.exceptions import NoConfigurationLearnedError
from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    JointProbabilityTreeBaseline,
    LearningMethod,
    TrainingContext,
    ValidationScore,
)
from experiments.circuit_learning.measurements import TrainingMeasurement
from experiments.circuit_learning.protocol import (
    ConfigurationChoice,
    EvaluationProtocol,
    RunInputs,
)
from experiments.circuit_learning.records import BenchmarkRun, RunKind
from experiments.circuit_learning.rows import TrainingResult
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

# %% fixtures


@pytest.fixture
def context() -> TrainingContext:
    """
    :return: Limits of a short training.
    """
    return TrainingContext(
        convergence=Convergence(
            maximum_epochs=3, maximum_duration=timedelta(seconds=20)
        ),
        memory_budget_bytes=2**30,
    )


@pytest.fixture
def search_results(dataset, context) -> list[TrainingResult]:
    """
    :return: The measured search over the configurations of the joint probability tree.
    """
    method = JointProbabilityTreeBaseline()
    runs = EvaluationProtocol().search_runs(
        dataset=dataset.name, method=method, setting=ComputationSetting.host()
    )
    return [
        TrainingMeasurement(
            measured_run=run,
            dataset=dataset,
            method=RunInputs(
                run=run, configuration=run.configuration
            ).configured_method(),
            context=context,
        )
        .run()
        .result
        for run in runs
    ]


@pytest.fixture
def chosen_run(dataset) -> BenchmarkRun:
    """
    :return: A training of the chosen configuration of the joint probability tree.
    """
    return BenchmarkRun(
        kind=RunKind.TRAINING,
        dataset=dataset.name,
        method=LearningMethod.JOINT_PROBABILITY_TREE,
        setting=ComputationSetting.host(),
    )


# %% budget


@pytest.mark.parametrize("name", list(LearningMethod))
def test_every_method_has_the_same_number_of_different_configurations(name):
    """
    Every method offers exactly as many configurations as the protocol tries, no two of
    them equal, all of the method's name.
    """
    configurations = BenchmarkMethods().find(name=name).configurations()

    assert len(configurations) == EvaluationProtocol().configurations_per_method
    assert {configuration.name for configuration in configurations} == {name}
    assert not any(
        first == second
        for index, first in enumerate(configurations)
        for second in configurations[:index]
    )


def test_the_chosen_configuration_is_trained_with_every_seed():
    """
    The search uses the first seed for every configuration, the repetitions every other
    seed once.
    """
    protocol = EvaluationProtocol(seeds=(1, 2, 3), configurations_per_method=2)
    setting = ComputationSetting.host()
    method = JointProbabilityTreeBaseline()

    searched = protocol.search_runs(
        dataset=DatasetName.NLTCS, method=method, setting=setting
    )
    repeated = protocol.repeated_runs(
        dataset=DatasetName.NLTCS, method=method.name, setting=setting
    )

    assert [(run.seed, run.configuration) for run in searched] == [(1, 0), (1, 1)]
    assert [(run.seed, run.configuration) for run in repeated] == [(2, None), (3, None)]
    assert len({run.key for run in searched + repeated}) == 4


# %% choice


def test_the_configuration_of_the_best_validation_score_is_chosen(
    search_results, chosen_run
):
    """
    The chosen training is the one of the largest validation score, other methods left
    out.
    """
    best = max(search_results, key=lambda result: result.validation_score)
    other_method = dataclasses.replace(
        best,
        run=dataclasses.replace(best.run, method=LearningMethod.STRUDEL),
        validation_score=ValidationScore(
            possible_rows=10**9,
            evaluated_rows=10**9,
            mean_log_likelihood_of_possible_rows=0.0,
        ),
    )

    chosen = ConfigurationChoice(results=[*search_results, other_method]).chosen_result(
        run=chosen_run
    )

    assert chosen.validation_score == best.validation_score
    assert chosen.run.method is chosen_run.method


def test_no_configuration_is_chosen_without_a_search(chosen_run):
    """
    A run of the chosen configuration fails if the search learned nothing.
    """
    with pytest.raises(NoConfigurationLearnedError):
        ConfigurationChoice(results=[]).chosen_result(run=chosen_run)


def test_a_stored_result_keeps_its_run_and_validation_score(
    tmp_path: Path, search_results
):
    """
    The database gives back the run and the score the choice reads.
    """
    database = BenchmarkDatabase(path=tmp_path / "results.sqlite")
    database.store(records=search_results)

    stored = database.stored(record_type=TrainingResult)

    assert [(result.run, result.validation_score) for result in stored] == [
        (result.run, result.validation_score) for result in search_results
    ]


# %% rows a training is evaluated on


def test_a_sample_of_the_training_rows_leaves_the_other_scores_alone(
    dataset, context, chosen_run
):
    """
    With fewer evaluated training rows only the average training log-likelihood is
    computed on a sample, always the same one, of rows of the training split.
    """
    everything = TrainingMeasurement(
        measured_run=chosen_run,
        dataset=dataset,
        method=JointProbabilityTreeBaseline(),
        context=context,
    )
    sampled = dataclasses.replace(everything, evaluated_training_rows=10)

    rows = sampled.training_rows_to_evaluate()
    result, expected = sampled.run().result, everything.run().result

    assert len(rows) == 10
    assert rows.equals(dataset.train.loc[rows.index])
    assert rows.equals(sampled.training_rows_to_evaluate())
    assert everything.training_rows_to_evaluate() is dataset.train
    assert result.validation_score == expected.validation_score
    assert result.average_test_log_likelihood == expected.average_test_log_likelihood


# %% inputs of a run


def test_the_seed_of_a_run_reaches_every_configuration(chosen_run):
    """
    The configured method draws from the seed of the run.
    """
    run = dataclasses.replace(chosen_run, seed=5)

    method = RunInputs(run=run, configuration=1).configured_method()

    assert method.seed_sequence == ComparableSeedSequence(entropy=(5,))
    assert (
        method.minimum_samples_per_leaf
        == JointProbabilityTreeBaseline().configurations()[1].minimum_samples_per_leaf
    )


def test_values_are_missing_from_the_training_rows_alone(dataset, chosen_run):
    """
    About the fraction of the training values is missing, the others and all other rows
    are unchanged, and so are the variables.
    """
    run = dataclasses.replace(chosen_run, missing_fraction=0.5)

    visible = RunInputs(run=run, configuration=0).visible_dataset(dataset=dataset)

    is_missing = visible.train.isna()
    assert is_missing.to_numpy().mean() == pytest.approx(0.5, abs=0.06)
    assert visible.train.equals(dataset.train.mask(is_missing))
    assert visible.validation.equals(dataset.validation)
    assert visible.variables == dataset.variables
    encoded = visible.encoded(frame=visible.train)
    np.testing.assert_array_equal(np.isnan(encoded).sum(), is_missing.to_numpy().sum())


@pytest.mark.parametrize(
    "name",
    [
        method.name
        for method in BenchmarkMethods().methods
        if method.learns_from_missing_values
    ],
)
def test_methods_that_say_so_learn_from_missing_values(
    name, dataset, context, chosen_run
):
    """
    Learned from rows with a quarter of the values missing, the circuit gives every
    complete test row a positive likelihood.
    """
    method = BenchmarkMethods().find(name=name).configurations()[0]
    setting = next(
        setting
        for setting in method.settings()
        if setting.device is Device.CENTRAL_PROCESSOR
    )
    visible = RunInputs(
        run=dataclasses.replace(chosen_run, missing_fraction=0.25), configuration=0
    ).visible_dataset(dataset=dataset)
    if name is LearningMethod.BAYESIAN_SUM_PRODUCT_NETWORK:
        method.schedule = dataclasses.replace(
            method.schedule, burn_in_sweeps=5, sampling_sweeps=5, number_of_samples=2
        )

    learned = method.learn(dataset=visible, setting=setting, context=context)

    rows = setting.asarray(rows=dataset.encoded(frame=dataset.test))
    assert np.isfinite(np.asarray(learned.circuit.log_likelihood(events=rows))).all()


# %% mixtures


@pytest.fixture
def continuous_dataset(dataset) -> BenchmarkDataset:
    """
    :return: The continuous columns of the dataset.
    """
    columns = [
        variable.name
        for variable in dataset.variables
        if not isinstance(variable, Symbolic)
    ]
    return dataclasses.replace(
        dataset,
        train=dataset.train[columns],
        validation=dataset.validation[columns],
        test=dataset.test[columns],
    )


def test_a_gaussian_mixture_learns_from_continuous_variables_alone(
    dataset, continuous_dataset, context
):
    """
    The Gaussian mixture supports only the dataset without symbolic columns, on which it
    learns one component per cluster as well as StepMix does.
    """
    setting = ComputationSetting.host()
    rows = continuous_dataset.encoded(frame=continuous_dataset.test)
    methods = [
        dataclasses.replace(BenchmarkMethods().find(name=name), number_of_components=2)
        for name in (LearningMethod.GAUSSIAN_MIXTURE, LearningMethod.STEP_MIX)
    ]

    assert not methods[0].supports(dataset=dataset)
    assert methods[0].supports(dataset=continuous_dataset)
    [gaussian_mixture, step_mix] = [
        method.learn(dataset=continuous_dataset, setting=setting, context=context)
        .circuit.log_likelihood(events=rows)
        .mean()
        for method in methods
    ]
    assert gaussian_mixture == pytest.approx(step_mix, abs=0.05)


def test_step_mix_does_not_depend_on_the_symbolic_value_the_rows_begin_with(
    dataset, context
):
    """
    Learned from the same rows in two orders, StepMix gives the test rows the same mean
    likelihood up to where its iterations stop.
    """
    setting = ComputationSetting.host()
    rows = dataset.encoded(frame=dataset.test)
    method = dataclasses.replace(
        BenchmarkMethods().find(name=LearningMethod.STEP_MIX), number_of_components=2
    )

    ascending, descending = [
        method.learn(
            dataset=dataclasses.replace(
                dataset, train=dataset.train.sort_values("c", ascending=is_ascending)
            ),
            setting=setting,
            context=context,
        )
        .circuit.log_likelihood(events=rows)
        .mean()
        for is_ascending in (True, False)
    ]

    assert descending == pytest.approx(ascending, abs=0.05)
