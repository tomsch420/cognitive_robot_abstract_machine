"""
The sharpness-aware maximization step of :cite:`suresh2025sharpness`, as a change of the
edge counts that tensorized expectation maximization maximizes.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

from array_api_compat import array_namespace

from krrood.probabilistic_models.learning.parameters.expectation_maximization.layer_maximization import (
    EdgeCounts,
    SufficientStatistics,
)
from krrood.probabilistic_models.learning.parameters.tractable_regularization.exceptions import (
    NegativeSharpnessStrengthError,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    BackendArray,
)

# %% sharpness regularization


@dataclass(kw_only=True)
class SharpnessRegularization:
    """
    Penalizes the derivatives of the log-likelihood by the weights of every mixture,
    whose sum of squares is the trace of the Hessian of the log-likelihood, so that
    training converges to flatter optima.
    """

    strength: float
    """
    The weight of the penalty, called mu in the paper.

    The counts of the rows of an update are not averaged, so the same strength
    regularizes less the more rows an update counts.
    """

    def __post_init__(self) -> None:
        """
        :raises NegativeSharpnessStrengthError: If the strength is negative.
        """
        if self.strength < 0:
            raise NegativeSharpnessStrengthError(strength=self.strength)

    def regularized_statistics(
        self, *, statistics: list[SufficientStatistics]
    ) -> list[SufficientStatistics]:
        """
        :param statistics: The sufficient statistics of every learned layer.
        :return: The statistics with the edge counts of every sum layer replaced by
            counts whose proportions are its regularized weights.
        """
        return [
            (
                EdgeCounts(counts=self.regularized_counts(counts=each.counts))
                if isinstance(each, EdgeCounts)
                else each
            )
            for each in statistics
        ]

    def regularized_counts(self, *, counts: BackendArray) -> BackendArray:
        """
        :param counts: The expected number of rows that pass through every edge.
        :return: For every count ``f``, the positive root ``w`` of
            ``w ** 2 - f * w - strength * f``, theorem 2 of the paper with the
            multiplier of one that its algorithm 2 fixes.
        """
        namespace = array_namespace(counts)
        # rounding can leave the count of an edge no row passes slightly negative
        counts = namespace.clip(counts, min=0.0)
        return (counts + namespace.sqrt(counts * (counts + 4 * self.strength))) / 2
