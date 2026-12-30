"""
Tests of how the learning methods of the circuit learning benchmark that train in
several phases share the training time of their context.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass, field
from datetime import timedelta

import jax
import numpy as np
import numpy.typing as npt
import pytest
from krrood_compute_resources.devices import Device

from experiments.circuit_learning import methods
from experiments.circuit_learning.methods import (
    HiddenChowLiuTreeByExpectationMaximization,
    PruningAndGrowingFromHiddenChowLiuTree,
    TrainingContext,
)
from experiments.circuit_learning.settings import (
    ComputationSetting,
    EdgeRepresentation,
)
from krrood.probabilistic_models.learning.parameters.circuit_parameter_learning import (
    CircuitParameterLearning,
    TrainingRun,
)
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.pruning_and_growing.pruning_and_growing import (
    CircuitRelearning,
    PruningAndGrowing,
    PruningAndGrowingRun,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_storage import (
    ArrayLibrary,
    FloatingPointType,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence


# %% phases that use up their training time


@dataclass(kw_only=True)
class SimulatedClock:
    """
    A clock that only advances when it is told to.
    """

    seconds: float = 0.0
    """
    The current time.
    """

    def monotonic(self) -> float:
        """
        :return: The current time, as :func:`time.monotonic` returns it.
        """
        return self.seconds


@dataclass(kw_only=True)
class TrainingContextOfSlowPhases(TrainingContext):
    """
    Training limits under which every phase takes all the training time it is given.
    """

    clock: SimulatedClock
    """
    The clock every phase advances.
    """

    phase_durations: list[timedelta] = field(default_factory=list)
    """
    The duration of every phase so far, in order; shared by every copy.
    """

    def train_until_converged(
        self,
        *,
        learner: CircuitParameterLearning,
        circuit: LayeredProbabilisticCircuit,
        setting: ComputationSetting,
        rows: npt.NDArray[np.float64],
        most_rows_per_step: int,
        seed_sequence: ComparableSeedSequence,
    ) -> TrainingRun:
        """
        :meth:`TrainingContext.train_until_converged`, taking all its time.
        """
        maximum_duration = self.convergence.maximum_duration
        self.phase_durations.append(maximum_duration)
        self.clock.seconds += maximum_duration.total_seconds()
        return super().train_until_converged(
            learner=learner,
            circuit=circuit,
            setting=setting,
            rows=rows,
            most_rows_per_step=most_rows_per_step,
            seed_sequence=seed_sequence,
        )


@dataclass(kw_only=True)
class PruningAndGrowingThatRelearnsEveryIteration(PruningAndGrowing):
    """
    Pruning and growing whose iterations go on whatever the validation score.
    """

    def fit(
        self, *, circuit: LayeredProbabilisticCircuit, relearning: CircuitRelearning
    ) -> PruningAndGrowingRun:
        for _ in range(self.most_iterations):
            circuit = relearning.relearned_circuit(circuit=circuit)
        return PruningAndGrowingRun(circuit=circuit, validation_log_likelihoods=[])


@pytest.fixture
def setting() -> ComputationSetting:
    """
    Block-sparse jax circuits on the central processor.
    """
    return ComputationSetting(
        array_library=ArrayLibrary.JAX,
        device=Device.CENTRAL_PROCESSOR,
        floating_point_type=FloatingPointType.FLOAT64,
        edge_representation=EdgeRepresentation.BLOCK,
    )


# %% shared training time


@pytest.mark.parametrize(
    ("method", "learnings"),
    [
        (HiddenChowLiuTreeByExpectationMaximization(hidden_states=4), 1),
        (
            PruningAndGrowingFromHiddenChowLiuTree(
                hidden_states=4,
                pruning_and_growing=PruningAndGrowingThatRelearnsEveryIteration(
                    most_iterations=2
                ),
            ),
            3,
        ),
    ],
    ids=["hidden_chow_liu_tree", "pruning_and_growing"],
)
def test_slow_phases_together_take_the_training_time_of_the_context(
    method: HiddenChowLiuTreeByExpectationMaximization,
    learnings: int,
    dataset,
    setting,
    monkeypatch,
):
    """
    Phases that never converge share the training time equally within every learning,
    and every learning gets an equal part of the whole.
    """
    clock = SimulatedClock()
    monkeypatch.setattr(methods, "time", clock)
    training_time = timedelta(hours=1)
    context = TrainingContextOfSlowPhases(
        convergence=Convergence(
            maximum_epochs=2, patience=2, maximum_duration=training_time
        ),
        memory_budget_bytes=2**30,
        clock=clock,
    )

    with jax.enable_x64(True):
        method.learn(dataset=dataset, setting=setting, context=context)

    number_of_phases = learnings * len(method.phases)
    assert [
        duration.total_seconds() for duration in context.phase_durations
    ] == pytest.approx(
        [training_time.total_seconds() / number_of_phases] * number_of_phases
    )
