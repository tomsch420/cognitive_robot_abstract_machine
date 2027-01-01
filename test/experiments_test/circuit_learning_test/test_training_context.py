"""
Tests of the limits a method of the circuit learning benchmark trains within.
"""

from __future__ import annotations

# %% imports
import math
import time
from datetime import timedelta

import numpy as np
import pytest
from krrood_compute_resources.devices import Device
from krrood_compute_resources.memory import HostMemory

from experiments.circuit_learning import methods
from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.exceptions import ChunkTooLargeForMemoryError
from experiments.circuit_learning.measurements import TrainingMeasurement
from experiments.circuit_learning.methods import (
    BaggedEnsemble,
    ComponentTrainingTimes,
    ExpectationMaximizationPhase,
    GaussianMixtureOfScikitLearn,
    LearnSumProductNetworkByValidation,
    ParameterLearnerBuilder,
    RandomTensorizedSumProductNetworkByGradientDescent,
    StrudelByValidation,
    TrainingContext,
)
from experiments.circuit_learning.records import BenchmarkRun, RunKind
from experiments.circuit_learning.settings import (
    ComputationSetting,
    EdgeRepresentation,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_storage import (
    ArrayLibrary,
    FloatingPointType,
)
from krrood.probabilistic_models.learning.parameters.gradient_descent.jax_gradient_descent import (
    JaxGradientDescent,
)
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)

from .simulated_clock import SimulatedClock


@pytest.fixture
def circuit(dataset: BenchmarkDataset) -> LayeredProbabilisticCircuit:
    """
    The RAT-SPN of the gradient descent baseline over the dataset, with host parameters.
    """
    return RandomTensorizedSumProductNetworkByGradientDescent().random_circuit(
        dataset=dataset
    )


def central_processor_setting(
    *, edge_representation: EdgeRepresentation
) -> ComputationSetting:
    """
    :param edge_representation: How the edges are stored.
    :return: The jax setting on the central processor in single precision.
    """
    return ComputationSetting(
        array_library=ArrayLibrary.JAX,
        device=Device.CENTRAL_PROCESSOR,
        floating_point_type=FloatingPointType.FLOAT32,
        edge_representation=edge_representation,
    )


def context_fitting_rows(
    *,
    builder: ParameterLearnerBuilder,
    circuit: LayeredProbabilisticCircuit,
    setting: ComputationSetting,
    rows: np.ndarray,
    fitting_rows: int,
) -> TrainingContext:
    """
    :param builder: The builder of the learner whose step is measured.
    :param circuit: The circuit, with host parameters.
    :param setting: The setting that trains.
    :param rows: The encoded training rows.
    :param fitting_rows: The rows a step of the builder's learner should fit.
    :return: A training context whose memory budget fits exactly that many rows.
    """
    placed = setting.placed(circuit=circuit)
    step_memory = builder.learner(root=placed.root, setting=setting).step_memory(
        setting.asarray(rows=rows)
    )
    return TrainingContext(
        convergence=Convergence(),
        memory_budget_bytes=math.ceil(
            step_memory.fixed_bytes + (fitting_rows + 0.5) * step_memory.bytes_per_row
        ),
    )


# %% rows per step


def test_the_rows_of_a_step_are_measured_with_the_edges_of_the_setting(
    dataset, circuit
):
    """
    The rows that fit in a step are those of the step with the setting's own edge
    representation, not of one with dense edges.
    """
    setting = central_processor_setting(edge_representation=EdgeRepresentation.BLOCK)
    builder = RandomTensorizedSumProductNetworkByGradientDescent()
    rows = dataset.encoded(frame=dataset.train)
    expected_rows = len(rows) // 4
    context = context_fitting_rows(
        builder=builder,
        circuit=circuit,
        setting=setting,
        rows=rows,
        fitting_rows=expected_rows,
    )

    assert (
        context.rows_per_step(
            circuit=circuit, setting=setting, rows=rows, learner_builder=builder
        )
        == expected_rows
    )


def test_the_rows_of_a_step_are_measured_with_the_learner_that_trains(dataset, circuit):
    """
    The rows that fit in a step of expectation maximization are those of its own step,
    not of a step of gradient descent.
    """
    setting = central_processor_setting(edge_representation=EdgeRepresentation.BLOCK)
    builder = ExpectationMaximizationPhase()
    rows = dataset.encoded(frame=dataset.train)
    expected_rows = len(rows) // 4
    context = context_fitting_rows(
        builder=builder,
        circuit=circuit,
        setting=setting,
        rows=rows,
        fitting_rows=expected_rows,
    )

    assert (
        context.rows_per_step(
            circuit=circuit, setting=setting, rows=rows, learner_builder=builder
        )
        == expected_rows
    )


def test_a_batch_that_fits_is_measured_once(dataset, circuit, monkeypatch):
    """
    When a step on the wanted rows fits in memory, that step is the only one compiled to
    measure its memory.
    """
    measured_rows = []
    measure_step = JaxGradientDescent.measure_step

    def recorded_measure_step(self, *, arguments, rows):
        """
        :meth:`JaxGradientDescent.measure_step`, recording the rows.
        """
        measured_rows.append(rows)
        return measure_step(self, arguments=arguments, rows=rows)

    monkeypatch.setattr(
        JaxGradientDescent, measure_step.__name__, recorded_measure_step
    )
    context = TrainingContext(convergence=Convergence(), memory_budget_bytes=2**30)
    wanted_rows = 32

    assert (
        context.rows_per_step(
            circuit=circuit,
            setting=central_processor_setting(
                edge_representation=EdgeRepresentation.BLOCK
            ),
            rows=dataset.encoded(frame=dataset.train),
            learner_builder=RandomTensorizedSumProductNetworkByGradientDescent(),
            most_rows=wanted_rows,
        )
        == wanted_rows
    )
    assert measured_rows == [wanted_rows]


# %% memory of an evaluation


def test_a_circuit_on_the_host_is_evaluated_within_the_host_memory(
    dataset, circuit, monkeypatch
):
    """
    A circuit with numpy parameters is evaluated in the free memory of the host, also in
    a setting that trains on the GPU.
    """
    monkeypatch.setattr(HostMemory, HostMemory.free_bytes.__name__, lambda _: 0)
    context = TrainingContext(convergence=Convergence(), memory_budget_bytes=2**40)

    with pytest.raises(ChunkTooLargeForMemoryError):
        context.log_likelihood_evaluation(
            circuit=circuit,
            setting=ComputationSetting.reference(),
            rows=dataset.encoded(frame=dataset.train),
        )


# %% training time


@pytest.mark.parametrize(
    ("maximum_duration", "out_of_time"),
    [(None, False), (timedelta(), True), (timedelta(seconds=1), False)],
)
def test_a_context_is_out_of_time_once_no_training_time_is_left(
    maximum_duration, out_of_time
):
    """
    A context without a time limit always has time left; one with a limit has none once
    the limit is zero.
    """
    context = TrainingContext(
        convergence=Convergence(maximum_duration=maximum_duration),
        memory_budget_bytes=2**30,
    )

    assert context.is_out_of_time() is out_of_time


def test_the_training_time_left_shrinks_since_the_training_started():
    """
    Iterative training that starts late gets only the rest of the training time.
    """
    context = TrainingContext(
        convergence=Convergence(maximum_duration=timedelta(hours=1)),
        memory_budget_bytes=2**30,
        started=time.monotonic() - timedelta(minutes=40).total_seconds(),
    )

    left = context.remaining_convergence.maximum_duration

    assert left.total_seconds() == pytest.approx(
        timedelta(minutes=20).total_seconds(), abs=1.0
    )


@pytest.mark.parametrize(
    ("component_duration", "are_spent"),
    [(timedelta(minutes=25), False), (timedelta(minutes=40), True)],
)
def test_no_component_starts_that_would_overrun_the_training_time(
    component_duration, are_spent, monkeypatch
):
    """
    A further component starts only if one as slow as the slowest ends within the
    training time and the allowance of ten minutes.
    """
    clock = SimulatedClock()
    monkeypatch.setattr(methods, "time", clock)
    training_times = ComponentTrainingTimes(
        context=TrainingContext(
            convergence=Convergence(maximum_duration=timedelta(hours=1)),
            memory_budget_bytes=2**30,
        ),
        number_of_components=4,
    )
    training_times.next_context()

    clock.seconds += component_duration.total_seconds()

    assert training_times.are_spent is are_spent


@pytest.mark.parametrize(
    ("method", "longest_minutes"),
    [
        (LearnSumProductNetworkByValidation(), 60),
        (GaussianMixtureOfScikitLearn(), 60),
        (StrudelByValidation(), 70),
        (BaggedEnsemble(method=LearnSumProductNetworkByValidation()), 70),
    ],
    ids=["learn_spn", "gaussian_mixture", "strudel", "bagged_learn_spn"],
)
def test_only_methods_that_stop_by_themselves_may_overrun_the_training_time(
    method, longest_minutes, dataset
):
    """
    A method that cannot stop is ended exactly when its training time has passed.
    """
    measurement = TrainingMeasurement(
        measured_run=BenchmarkRun(
            kind=RunKind.TRAINING,
            dataset=dataset.name,
            method=method.name,
            setting=ComputationSetting.host(),
        ),
        dataset=dataset,
        method=method,
        context=TrainingContext(
            convergence=Convergence(maximum_duration=timedelta(hours=1)),
            memory_budget_bytes=2**30,
            overrun_allowance=timedelta(minutes=10),
        ),
    )

    assert measurement.longest_training_duration() == timedelta(minutes=longest_minutes)
