"""
Tests of the learning method of the circuit learning benchmark that trains hidden Chow-
Liu tree circuits by sharpness-aware expectation maximization.
"""

from __future__ import annotations

# %% imports
import jax
import numpy as np
import pytest

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    HiddenChowLiuTreeByExpectationMaximization,
    LearningMethod,
    SharpnessAwareHiddenChowLiuTree,
    TrainingContext,
)
from krrood.probabilistic_models.learning.parameters.tractable_regularization.sharpness_regularization import (
    SharpnessRegularization,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_storage import (
    ArrayLibrary,
)

from .test_hidden_chow_liu_tree_by_expectation_maximization import (
    central_processor_setting,
    short_training,
)

# %% registration


def test_the_benchmark_lists_the_sharpness_aware_hidden_chow_liu_tree():
    """
    The benchmark finds the method by its name.
    """
    method = BenchmarkMethods().find(
        name=LearningMethod.SHARPNESS_AWARE_HIDDEN_CHOW_LIU_TREE
    )

    assert isinstance(method, SharpnessAwareHiddenChowLiuTree)


def test_every_phase_regularizes_the_sharpness():
    """
    Every phase of the hidden Chow-Liu tree gets the regularization of the method.
    """
    method = SharpnessAwareHiddenChowLiuTree()

    assert [phase.sharpness_regularization for phase in method.phases] == [
        method.sharpness_regularization
    ] * len(HiddenChowLiuTreeByExpectationMaximization().phases)


# %% learning


@pytest.mark.parametrize(
    "array_library", [ArrayLibrary.JAX, ArrayLibrary.TORCH], ids=lambda library: library
)
def test_only_a_positive_strength_changes_what_is_learned(
    array_library: ArrayLibrary,
    dataset: BenchmarkDataset,
    short_training: TrainingContext,
):
    """
    Trained from the same tree for as long, the circuit learned with a strength of zero
    is the one plain expectation maximization learns, that of a positive strength is
    not.
    """
    setting = central_processor_setting(array_library=array_library)
    rows = dataset.encoded(frame=dataset.train)

    def log_likelihoods(
        method: HiddenChowLiuTreeByExpectationMaximization,
    ) -> np.ndarray:
        """
        :return: The log-likelihood of every training row under what the method learns.
        """
        learned = method.learn(dataset=dataset, setting=setting, context=short_training)
        return learned.circuit.to_namespace(namespace=np).log_likelihood(events=rows)

    with jax.enable_x64(True):
        plain = log_likelihoods(
            HiddenChowLiuTreeByExpectationMaximization(hidden_states=4)
        )
        without_strength, regularized = (
            log_likelihoods(
                SharpnessAwareHiddenChowLiuTree(
                    hidden_states=4,
                    sharpness_regularization=SharpnessRegularization(strength=strength),
                )
            )
            for strength in (0.0, 1.0)
        )

    np.testing.assert_allclose(without_strength, plain, rtol=1e-9)
    assert not np.allclose(regularized, plain, rtol=1e-6)
