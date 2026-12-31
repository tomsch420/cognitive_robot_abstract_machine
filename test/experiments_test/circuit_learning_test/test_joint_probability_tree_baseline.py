"""
Tests of the joint probability tree baseline of the circuit learning benchmark.
"""

from __future__ import annotations

# %% imports
import dataclasses

import numpy as np

from experiments.circuit_learning.methods import (
    JointProbabilityTreeBaseline,
    TrainingContext,
)
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)

# %% order of the training rows


def test_the_order_of_the_training_rows_does_not_change_the_likelihood(dataset):
    """
    The tree gives the test rows the same likelihood whichever symbolic value the
    training rows begin with.
    """
    rows = dataset.encoded(frame=dataset.test)
    log_likelihoods = []
    for ascending in (True, False):
        ordered = dataclasses.replace(
            dataset, train=dataset.train.sort_values("c", ascending=ascending)
        )
        circuit = (
            JointProbabilityTreeBaseline(minimum_samples_per_leaf=0.2)
            .learn(
                dataset=ordered,
                setting=ComputationSetting.host(),
                context=TrainingContext(
                    convergence=Convergence(maximum_epochs=1),
                    memory_budget_bytes=2**30,
                ),
            )
            .circuit
        )
        log_likelihoods.append(circuit.log_likelihood(events=rows))

    ascending_log_likelihoods, descending_log_likelihoods = log_likelihoods
    np.testing.assert_allclose(descending_log_likelihoods, ascending_log_likelihoods)
