"""
Tests of the learning method of the circuit learning benchmark that averages sum-product
networks drawn from their posterior :cite:`trapp2019bayesian`.
"""

from __future__ import annotations

# %% imports
from datetime import timedelta

import numpy as np
import pytest

from experiments.circuit_learning.methods import (
    BayesianSumProductNetworkByValidation,
    BenchmarkMethods,
    LearningMethod,
    TrainingContext,
)
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.bayesian_sum_product_network import (
    SamplingSchedule,
)


@pytest.fixture
def short_sampling() -> BayesianSumProductNetworkByValidation:
    """
    :return: Two depths, each sampled for a few sweeps.
    """
    return BayesianSumProductNetworkByValidation(
        depths=(1, 2),
        schedule=SamplingSchedule(
            burn_in_sweeps=10, sampling_sweeps=10, number_of_samples=2
        ),
    )


def test_the_grid_has_one_learner_per_depth(dataset, short_sampling):
    """
    Every depth is a candidate that samples by the method's schedule.
    """
    learners = short_sampling.candidates(dataset=dataset)

    assert sorted(learner.depth for learner in learners) == list(short_sampling.depths)
    assert all(learner.schedule == short_sampling.schedule for learner in learners)


@pytest.mark.parametrize(
    ("maximum_duration", "duration_per_depth"),
    [(timedelta(hours=1), timedelta(minutes=30)), (None, None)],
)
def test_the_depths_share_the_training_time_of_the_context(
    dataset, short_sampling, maximum_duration, duration_per_depth
):
    """
    The time the sweeps may take is the training time, divided among the depths.
    """
    context = TrainingContext(
        convergence=Convergence(maximum_duration=maximum_duration),
        memory_budget_bytes=2**30,
    )

    learners = short_sampling.limited_by(context=context).candidates(dataset=dataset)

    assert [learner.schedule.maximum_duration for learner in learners] == [
        duration_per_depth
    ] * len(short_sampling.depths)


def test_the_benchmark_lists_the_method():
    """
    The benchmark finds the method by its name.
    """
    method = BenchmarkMethods().find(name=LearningMethod.BAYESIAN_SUM_PRODUCT_NETWORK)

    assert isinstance(method, BayesianSumProductNetworkByValidation)


def test_learning_keeps_the_depth_of_the_best_validation_likelihood(
    dataset, short_sampling
):
    """
    The learned circuit is the candidate that gives the validation rows the highest mean
    log-likelihood.
    """
    setting = ComputationSetting.host()
    rows = dataset.encoded(frame=dataset.train)
    validation_rows = dataset.encoded(frame=dataset.validation)
    validation_log_likelihoods = [
        learner.build_circuit(data=rows).log_likelihood(events=validation_rows).mean()
        for learner in short_sampling.candidates(dataset=dataset)
    ]

    learned = short_sampling.learn(
        dataset=dataset,
        setting=setting,
        context=TrainingContext(
            convergence=Convergence(maximum_epochs=1, patience=1),
            memory_budget_bytes=2**30,
        ),
    )

    assert np.asarray(
        learned.circuit.log_likelihood(events=setting.asarray(rows=validation_rows))
    ).mean() == pytest.approx(max(validation_log_likelihoods))
