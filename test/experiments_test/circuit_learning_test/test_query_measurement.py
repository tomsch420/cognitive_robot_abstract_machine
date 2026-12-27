"""
Tests of which queries the benchmark measures in a setting.
"""

from __future__ import annotations

# %% imports
from datetime import timedelta

import jax
import pytest

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.measurements import QueryMeasurement
from experiments.circuit_learning.methods import LearningMethod, TrainingContext
from experiments.circuit_learning.rows import (
    BenchmarkConfiguration,
    ConditioningSpeedResult,
    LikelihoodSpeedResult,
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


def test_a_failing_query_leaves_the_queries_measured_before_it(
    dataset: BenchmarkDataset,
    tree_circuit: LayeredProbabilisticCircuit,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """
    The speed of the likelihood is given before sampling fails for lack of memory.
    """
    setting = ComputationSetting.host()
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
        context=TrainingContext(convergence=Convergence(), memory_budget_bytes=2**30),
        minimum_timing=timedelta(0),
    )

    def sampling_speed(measurement: QueryMeasurement, *, circuit) -> None:
        """
        :raises MemoryError: Always.
        """
        raise MemoryError()

    monkeypatch.setattr(QueryMeasurement, "sampling_speed", sampling_speed)
    rows = measurement.run()

    assert type(next(rows)) is LikelihoodSpeedResult
    with pytest.raises(MemoryError):
        next(rows)
