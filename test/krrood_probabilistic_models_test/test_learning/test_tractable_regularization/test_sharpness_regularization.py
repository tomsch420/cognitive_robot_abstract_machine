"""
Tests of the sharpness regularization of :cite:`suresh2025sharpness`: the regularized
counts solve the paper's update equation, and expectation maximization learns flatter
optima with it.
"""

from __future__ import annotations

# %% imports
import numpy as np
import pytest

from krrood.probabilistic_models.learning.parameters.expectation_maximization.layer_maximization import (
    EdgeCounts,
    StateCounts,
)
from krrood.probabilistic_models.learning.parameters.tractable_regularization.exceptions import (
    NegativeSharpnessStrengthError,
)
from krrood.probabilistic_models.learning.parameters.tractable_regularization.sharpness_regularization import (
    SharpnessRegularization,
)
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
)

from ...test_tensorized.conftest import differentiable_backend
from .regularization_circuits import SharedProductsCase, expectation_maximization_of

# %% regularized counts


@pytest.fixture
def counts() -> np.ndarray:
    """
    :return: The expected counts of the edges of some mixtures, one without rows.
    """
    return np.array([4.0, 3.0, 0.5, 0.0, 120.0])


def test_the_regularized_counts_are_the_positive_roots_of_the_update_equation(counts):
    """
    Every regularized count is the larger root of ``w ** 2 - f * w - strength * f``.
    """
    regularization = SharpnessRegularization(strength=0.3)
    expected = [
        np.roots([1.0, -count, -regularization.strength * count]).max()
        for count in counts
    ]
    np.testing.assert_allclose(
        regularization.regularized_counts(counts=counts), expected, rtol=1e-12
    )


def test_without_strength_the_counts_stay(counts):
    """
    With a strength of zero the counts maximize the likelihood alone.
    """
    np.testing.assert_allclose(
        SharpnessRegularization(strength=0.0).regularized_counts(counts=counts),
        counts,
        rtol=1e-12,
    )


def test_only_the_statistics_of_sum_layers_are_regularized(counts):
    """
    The penalty is on the weights of mixtures, so the counts of a table stay.
    """
    table_statistics = StateCounts(counts=counts)
    regularization = SharpnessRegularization(strength=0.3)
    [edge_statistics, kept] = regularization.regularized_statistics(
        statistics=[EdgeCounts(counts=counts), table_statistics]
    )
    np.testing.assert_array_equal(
        edge_statistics.counts, regularization.regularized_counts(counts=counts)
    )
    assert kept is table_statistics


def test_a_negative_strength_is_refused():
    """
    A negative strength would reward sharp optima.
    """
    with pytest.raises(NegativeSharpnessStrengthError):
        SharpnessRegularization(strength=-0.1)


# %% learning with sharpness regularization


def test_sharpness_aware_expectation_maximization_learns_a_flatter_optimum(
    differentiable_backend,
):
    """
    Converged on the same rows, the circuit learned with the regularization has a
    smaller trace of the Hessian of the log-likelihood by its weights, the sum of the
    squared derivatives of every row, than the one learned without.
    """
    case = SharedProductsCase()
    rows = differentiable_backend.asarray(case.rows())

    def hessian_trace(regularization: SharpnessRegularization | None) -> float:
        """
        :return: The trace at the optimum learned with the regularization.
        """
        root = (
            expectation_maximization_of(
                namespace=differentiable_backend,
                root=case.circuit(namespace=differentiable_backend).root,
                sharpness_regularization=regularization,
            )
            .minimize_until_converged(rows, convergence=Convergence(maximum_epochs=20))
            .trained_root
        )
        return squared_weight_derivatives(root=root)

    def squared_weight_derivatives(*, root: Layer) -> float:
        """
        :return: The sum over rows and edges of the squared derivative of the
            log-likelihood of the row by the weight of the edge, its count over its
            weight.
        """
        learning = expectation_maximization_of(
            namespace=differentiable_backend, root=root
        )
        layers = learning.learned_layers(root=root)
        return sum(
            float(
                np.sum(
                    (
                        np.asarray(statistics.counts)
                        / np.asarray(layer.normalized_weights)
                    )
                    ** 2
                )
            )
            for row in range(rows.shape[0])
            for layer, statistics in zip(
                layers,
                learning.batch_statistics(
                    parameters=root.circuit_parameters, data=rows[row : row + 1]
                ).statistics,
            )
            if isinstance(statistics, EdgeCounts)
        )

    assert hessian_trace(SharpnessRegularization(strength=1.0)) < hessian_trace(None)
