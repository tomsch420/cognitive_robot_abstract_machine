"""
Tests of the learning method of the circuit learning benchmark that runs the sum product
network learning of :cite:`gens2013learning` with the hyperparameters of the best
validation score.
"""

from __future__ import annotations

# %% imports
import numpy as np
import pytest

from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    LearnSumProductNetworkByValidation,
    LearningMethod,
    TrainingContext,
    ValidationScore,
)
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)


@pytest.fixture
def small_grid() -> LearnSumProductNetworkByValidation:
    """
    Two cluster penalties far apart and one significance level.
    """
    return LearnSumProductNetworkByValidation(
        cluster_penalties=(0.2, 50.0), significance_levels=(0.0015,)
    )


# %% registration


def test_the_grid_has_one_learner_per_penalty_and_significance_level(
    dataset, small_grid
):
    """
    Every combination of a penalty and a significance level is a candidate.
    """
    learners = small_grid.candidates(dataset=dataset)

    assert [
        (learner.clustering.cluster_penalty, learner.dependence_test.significance_level)
        for learner in learners
    ] == [
        (penalty, level)
        for penalty in small_grid.cluster_penalties
        for level in small_grid.significance_levels
    ]


def test_the_benchmark_lists_learn_sum_product_network():
    """
    The benchmark finds the method by its name.
    """
    method = BenchmarkMethods().find(name=LearningMethod.LEARN_SUM_PRODUCT_NETWORK)

    assert isinstance(method, LearnSumProductNetworkByValidation)


# %% learning


def test_learning_keeps_the_circuit_of_the_best_validation_likelihood(
    dataset, small_grid
):
    """
    The learned circuit is the grid's circuit that gives the validation rows the highest
    mean log-likelihood.
    """
    setting = ComputationSetting.host()
    rows = dataset.encoded(frame=dataset.train)
    validation_rows = dataset.encoded(frame=dataset.validation)
    validation_logarithmic_likelihoods = [
        learner.build_circuit(data=rows).log_likelihood(events=validation_rows).mean()
        for learner in small_grid.candidates(dataset=dataset)
    ]

    learned = small_grid.learn(
        dataset=dataset,
        setting=setting,
        context=TrainingContext(
            convergence=Convergence(maximum_epochs=1, patience=1),
            memory_budget_bytes=2**30,
        ),
    )

    assert np.asarray(
        learned.circuit.log_likelihood(events=setting.asarray(rows=validation_rows))
    ).mean() == pytest.approx(max(validation_logarithmic_likelihoods))


# %% validation score


def test_more_possible_validation_rows_beat_a_higher_mean():
    """
    A circuit that rules out fewer validation rows scores higher, whatever its mean.
    """
    ruling_out_one = ValidationScore.from_log_likelihoods(
        log_likelihoods=np.array([-1.0, -np.inf, -1.0])
    )
    ruling_out_none = ValidationScore.from_log_likelihoods(
        log_likelihoods=np.array([-5.0, -5.0, -5.0])
    )

    assert ruling_out_none > ruling_out_one


def test_circuits_ruling_out_as_many_rows_are_compared_by_their_mean():
    """
    Among circuits that rule out as many rows, the higher mean of the others wins.
    """
    worse = ValidationScore.from_log_likelihoods(
        log_likelihoods=np.array([-3.0, -np.inf])
    )
    better = ValidationScore.from_log_likelihoods(
        log_likelihoods=np.array([-np.inf, -2.0])
    )

    assert better > worse
    assert worse == ValidationScore(
        possible_rows=1, evaluated_rows=2, mean_log_likelihood_of_possible_rows=-3.0
    )


@pytest.mark.parametrize(
    ("impossible_rows", "is_tolerated"), [(0, True), (1, True), (2, False)]
)
def test_few_impossible_validation_rows_do_not_outweigh_the_mean(
    impossible_rows, is_tolerated
):
    """
    A circuit is compared by its mean if it rules out at most a thousandth of the rows.
    """
    log_likelihoods = np.full(1000, -1.0)
    log_likelihoods[:impossible_rows] = -np.inf
    higher_mean = ValidationScore.from_log_likelihoods(log_likelihoods=log_likelihoods)
    ruling_out_none = ValidationScore.from_log_likelihoods(
        log_likelihoods=np.full(1000, -5.0)
    )

    assert (higher_mean > ruling_out_none) is is_tolerated
