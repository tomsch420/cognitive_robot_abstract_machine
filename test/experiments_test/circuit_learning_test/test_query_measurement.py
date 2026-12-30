"""
Tests of which queries the benchmark measures in a setting.
"""

from __future__ import annotations

# %% imports
import gc
from collections.abc import Iterator
from datetime import timedelta

import jax
import pytest

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.measurements import QueryMeasurement
from experiments.circuit_learning.methods import LearningMethod, TrainingContext
from experiments.circuit_learning.rows import (
    BenchmarkConfiguration,
    ConditioningSpeedResult,
    ExactQueriesResult,
    LikelihoodSpeedResult,
    Query,
    SamplingSpeedResult,
    TruncationSpeedResult,
)
from experiments.circuit_learning.settings import (
    ComputationSetting,
)
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_storage import (
    ArrayLibrary,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence
from krrood.random_events.product_algebra import Event

# %% garbage collection after a test


@pytest.fixture(autouse=True)
def unfrozen_afterwards() -> Iterator[None]:
    """
    Garbage collection considers every object again after the test.
    """
    yield
    gc.unfreeze()


# %% settings off the host


@pytest.mark.parametrize("array_library", [ArrayLibrary.JAX, ArrayLibrary.TORCH])
def test_structural_queries_are_measured_off_the_host(
    dataset: BenchmarkDataset,
    tree_circuit: LayeredProbabilisticCircuit,
    array_library: ArrayLibrary,
) -> None:
    """
    In a setting of another array library than numpy, the speed of sampling,
    conditioning and truncation is measured as well as that of the likelihood.
    """
    if array_library is ArrayLibrary.TORCH:
        pytest.importorskip("torch")
    host = ComputationSetting.host()
    setting = ComputationSetting(
        array_library=array_library,
        device=host.device,
        floating_point_type=host.floating_point_type,
        edge_representation=host.edge_representation,
    )
    query_sizes = (1, 2)
    with jax.enable_x64(True):
        measurement = QueryMeasurement(
            dataset=dataset,
            configuration=BenchmarkConfiguration.from_setting(
                learning_method=LearningMethod.JOINT_PROBABILITY_TREE,
                dataset=dataset.name,
                setting=setting,
                seed_sequence=ComparableSeedSequence(entropy=(0,)),
            ),
            setting=setting,
            circuit=tree_circuit,
            context=TrainingContext(
                convergence=Convergence(), memory_budget_bytes=2**30
            ),
            minimum_timing=timedelta(0),
            query_sizes=query_sizes,
            repetitions=1,
        )
        rows = list(measurement.run())
    assert [type(row) for row in rows] == [
        LikelihoodSpeedResult,
        SamplingSpeedResult,
        *[ConditioningSpeedResult] * len(query_sizes),
        *[TruncationSpeedResult] * len(query_sizes),
    ]


# %% queries on the host


@pytest.fixture
def host_measurement(
    dataset: BenchmarkDataset, tree_circuit: LayeredProbabilisticCircuit
) -> QueryMeasurement:
    """
    :return: The measurement of the queries of the tree on the host, with one and with
        two conditioned variables and simple sets.
    """
    setting = ComputationSetting.host()
    return QueryMeasurement(
        dataset=dataset,
        configuration=BenchmarkConfiguration.from_setting(
            learning_method=LearningMethod.JOINT_PROBABILITY_TREE,
            dataset=dataset.name,
            setting=setting,
            seed_sequence=ComparableSeedSequence(entropy=(0,)),
        ),
        setting=setting,
        circuit=tree_circuit,
        context=TrainingContext(convergence=Convergence(), memory_budget_bytes=2**30),
        minimum_timing=timedelta(0),
        query_sizes=(1, 2),
        repetitions=1,
    )


def test_a_tree_with_leaves_over_single_variables_answers_exact_queries(
    host_measurement: QueryMeasurement,
) -> None:
    """
    A joint probability tree, some of whose sum layers hold units of different scopes,
    answers every query of a decomposable and deterministic circuit exactly.
    """
    exact_queries = host_measurement.exact_queries().exact_queries
    assert set(exact_queries) - {Query.CAUSAL} == {
        Query.MARGINAL,
        Query.CONDITIONAL,
        Query.TRUNCATION,
        Query.MOST_LIKELY_ASSIGNMENT,
    }


def test_a_failing_query_leaves_the_queries_measured_before_it(
    host_measurement: QueryMeasurement, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The speed of the likelihood is given before sampling fails for lack of memory.
    """

    def sampling_speed(measurement: QueryMeasurement, *, circuit) -> None:
        """
        :raises MemoryError: Always.
        """
        raise MemoryError()

    monkeypatch.setattr(QueryMeasurement, "sampling_speed", sampling_speed)
    rows = host_measurement.run()

    assert type(next(rows)) is LikelihoodSpeedResult
    with pytest.raises(MemoryError):
        next(rows)


def test_a_failing_truncation_leaves_the_smaller_truncations_and_the_exact_queries(
    host_measurement: QueryMeasurement, monkeypatch: pytest.MonkeyPatch
) -> None:
    """
    The exact queries and the truncation to one simple set are given before the
    truncation to two simple sets fails for lack of memory.
    """
    cells_of_test_rows = QueryMeasurement.cells_of_test_rows

    def cells_that_fit(
        measurement: QueryMeasurement, *, circuit, number_of_cells: int
    ) -> Event:
        """
        :raises MemoryError: For more than one simple set.
        """
        if number_of_cells > 1:
            raise MemoryError()
        return cells_of_test_rows(
            measurement, circuit=circuit, number_of_cells=number_of_cells
        )

    monkeypatch.setattr(QueryMeasurement, "cells_of_test_rows", cells_that_fit)
    rows = []
    with pytest.raises(MemoryError):
        for row in host_measurement.run():
            rows.append(type(row))

    assert rows == [
        LikelihoodSpeedResult,
        SamplingSpeedResult,
        *[ConditioningSpeedResult] * len(host_measurement.query_sizes),
        ExactQueriesResult,
        TruncationSpeedResult,
    ]


# %% garbage collection


def test_garbage_collection_ignores_the_objects_from_before_the_measurement(
    host_measurement: QueryMeasurement,
) -> None:
    """
    A collection while a query is timed does not go through an object that existed
    before the measurement started.
    """
    existing = [host_measurement]
    assert any(tracked is existing for tracked in gc.get_objects())

    next(host_measurement.run())

    assert not any(tracked is existing for tracked in gc.get_objects())
