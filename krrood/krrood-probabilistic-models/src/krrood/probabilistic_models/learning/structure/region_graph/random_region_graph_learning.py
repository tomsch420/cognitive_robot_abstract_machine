"""
Fitting randomized and tensorized sum-product networks (RAT-SPNs) on a dataframe, so a
model that is told how to fit its circuits, such as a relational circuit, can use them.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pandas as pd
from krrood.random_events.interval import closed
from krrood.random_events.product_algebra import Event, SimpleEvent
from krrood.random_events.variable import Continuous
from sortedcontainers import SortedSet
from typing_extensions import Iterable

from krrood.utils import get_default_value

from krrood.probabilistic_models.learning.learning_method import LearningMethod
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.exceptions import NoRowsToFitError
from krrood.probabilistic_models.learning.structure.jpt.variables import (
    AnnotatedVariable,
    encoded_rows,
    infer_variables_from_dataframe,
)
from krrood.probabilistic_models.learning.structure.region_graph.region_graph import (
    RegionGraph,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

# %% fitting a RAT-SPN


@dataclass(kw_only=True)
class RandomRegionGraphLearning(LearningMethod):
    """
    Fits a RAT-SPN :cite:`peharz2020random` over a random region graph by expectation
    maximization, its input distributions started from the training rows.

    The fitted circuit gives no probability outside the range of the training rows of
    every continuous variable whose rows vary.
    """

    depth: int = 2
    """
    The number of splits of every repetition of the region graph, fewer where a region
    runs out of variables.
    """

    repetitions: int = 4
    """
    The number of random partitions of the variables the circuit mixes.
    """

    input_units: int = 4
    """
    The number of input distributions of every leaf region.
    """

    sum_units: int = 4
    """
    The number of sum units of every inner region.
    """

    convergence: Convergence = field(default_factory=Convergence)
    """
    When expectation maximization stops.
    """

    seed_sequence: ComparableSeedSequence = field(
        default_factory=lambda: get_default_value(RegionGraph, "seed_sequence")
    )
    """
    The seed sequence of the region graph and of the initial parameters, by default that
    of :class:`RegionGraph`.
    """

    def fit(
        self,
        *,
        data: pd.DataFrame,
        variables: Iterable[AnnotatedVariable] | None = None,
    ) -> LayeredProbabilisticCircuit:
        """
        Like :meth:`LearningMethod.fit`; values missing from the rows are left out of
        the initial parameters and the training range.

        :raises NoRowsToFitError: If the dataframe has no rows.
        """
        if data.empty:
            raise NoRowsToFitError()
        # jax is an optional extra of this distribution, needed only to train
        import jax.numpy as jnp

        from krrood.probabilistic_models.learning.parameters.expectation_maximization.jax_expectation_maximization import (
            JaxExpectationMaximization,
        )

        if variables is None:
            variables = infer_variables_from_dataframe(data)
        circuit_variables = SortedSet(variable.variable for variable in variables)
        rows = encoded_rows(data=data, variables=circuit_variables)
        placed = (
            RegionGraph(
                variables=circuit_variables,
                depth=self.depth,
                repetitions=self.repetitions,
                seed_sequence=self.seed_sequence,
            )
            .create_random_region_graph()
            .to_probabilistic_circuit(
                input_units=self.input_units,
                sum_units=self.sum_units,
                training_rows=rows,
            )
            .to_namespace(jnp)
        )
        placed.root = (
            JaxExpectationMaximization(layer=placed.root)
            .minimize_until_converged(
                jnp.asarray(placed.encoded(rows)), convergence=self.convergence
            )
            .trained_root
        )
        trained = placed.to_namespace(np)
        training_range = self.training_range(circuit=trained, rows=rows)
        if training_range is None:
            return trained
        return trained.truncated(training_range).distribution

    @staticmethod
    def training_range(
        *, circuit: LayeredProbabilisticCircuit, rows: np.ndarray
    ) -> Event | None:
        """
        :param circuit: A circuit over the columns of the rows, in order.
        :param rows: The training rows.
        :return: The closed interval from the least to the greatest value of every
            continuous variable whose rows vary; ``None`` if there is none.
        """
        intervals = {
            variable: closed(float(lowest), float(highest))
            for variable, lowest, highest in zip(
                circuit.variables, np.nanmin(rows, axis=0), np.nanmax(rows, axis=0)
            )
            if isinstance(variable, Continuous) and lowest < highest
        }
        if not intervals:
            return None
        return SimpleEvent.from_data(intervals).as_composite_set()
