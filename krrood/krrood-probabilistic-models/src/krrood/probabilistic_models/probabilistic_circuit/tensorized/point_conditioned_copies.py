"""
Copies of a layered circuit, each conditioned on one point, stacked into one layer graph.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from krrood.random_events.variable import Variable
from sortedcontainers import SortedSet
from typing_extensions import TYPE_CHECKING, Self

from krrood.probabilistic_models.probabilistic_circuit.tensorized.query_cache import (
    QueryCache,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.stacked_copies import (
    AlignedCopiesStacker,
    StackedLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.structural_query import (
    StructuralQuery,
)
from krrood.probabilistic_models.probabilistic_model import PartialPointType

if TYPE_CHECKING:
    from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
        LayeredProbabilisticCircuit,
    )

# %% conditioned copies


@dataclass(kw_only=True)
class PointConditionedCopies:
    """
    One copy of a circuit per point, conditioned on its point and restricted to some
    variables of the circuit.
    """

    stacked: StackedLayer
    """
    The copies, node ``0`` of copy ``i`` the root of the copy conditioned on the
    ``i``-th point.
    """

    log_likelihoods: np.ndarray
    """
    The log-likelihood the circuit gives every point.
    """

    @classmethod
    def from_points(
        cls,
        *,
        circuit: LayeredProbabilisticCircuit,
        variables: SortedSet[Variable],
        points: list[PartialPointType],
    ) -> Self:
        """
        :param circuit: The circuit to copy.
        :param variables: The variables of the circuit the copies keep.
        :param points: The point every copy is conditioned on; a point the circuit
            deems impossible leaves its copy unconditioned.
        :return: The copies.
        """
        kept = np.array([variable in variables for variable in circuit.variables])
        layers = []
        log_likelihoods = []
        for point in points:
            conditioned = circuit.root.log_conditional_of_point(
                point=circuit.encoded_point(point=point),
                query=StructuralQuery(variables=circuit.variables),
                cache=QueryCache(),
            )
            log_likelihood = conditioned.log_probabilities[0]
            source = circuit.root if log_likelihood == -np.inf else conditioned.layer
            layers.append(source.marginal(kept=kept))
            log_likelihoods.append(log_likelihood)
        stacked = AlignedCopiesStacker().stack(copies=layers)
        stacked.layer.normalize()
        return cls(stacked=stacked, log_likelihoods=np.array(log_likelihoods))
