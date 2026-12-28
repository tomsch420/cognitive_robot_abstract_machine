"""
What the circuit learning benchmark measures: the cost of learning a circuit and how
well it fits, which queries it answers exactly, and how fast it answers likelihood,
sampling, conditioning and truncation queries.
"""

from __future__ import annotations

# %% imports
import dataclasses
import functools
import signal
import time
from dataclasses import dataclass, field
from datetime import timedelta
from types import FrameType, TracebackType

import jax
import numpy as np
import pandas as pd
import torch
from krrood.random_events.interval import closed_open
from krrood.random_events.product_algebra import Event, SimpleEvent
from krrood.random_events.variable import Symbolic
from sortedcontainers import SortedSet
from krrood_compute_resources.devices import Device
from krrood_compute_resources.memory import HostMemory
from typing_extensions import Any, Callable, Iterator

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.evaluation import ChunkedLogLikelihoodEvaluation
from experiments.circuit_learning.exceptions import TrainingTimeSpentError
from experiments.circuit_learning.methods import (
    BenchmarkMethod,
    BestCircuit,
    TrainingContext,
    ValidationScore,
)
from experiments.circuit_learning.records import BenchmarkRun
from experiments.circuit_learning.rows import (
    BenchmarkConfiguration,
    ConditioningSpeedResult,
    ExactQueriesResult,
    LikelihoodSpeedResult,
    Query,
    SamplingSpeedResult,
    TrainingResult,
    TruncationSpeedResult,
)
from experiments.circuit_learning.settings import ComputationSetting
from experiments.experiment_definitions import (
    ExperimentResult,
    MeanAndStandardDeviation,
    Unit,
)
from krrood.patterns.called_positionally import called_positionally
from krrood.probabilistic_models.seed_sequence import (
    ComparableSeedSequence,
    DependsOnSeedSequence,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    InnerLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.sum_layer import (
    SumLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)

# %% training


@dataclass(kw_only=True)
class MeasuredTraining:
    """
    The measurements of a training and the circuit it learned.
    """

    result: TrainingResult
    """
    The measurements.
    """

    circuit: LayeredProbabilisticCircuit
    """
    The learned circuit, its parameters stored as the setting it was learned in says.
    """


@dataclass(kw_only=True)
class TrainingAlarm:
    """
    Ends the body of a ``with`` statement that trains for too long: by an exception that
    the statement absorbs if a circuit is finished, else by ending the process with the
    signal ``SIGALRM``.
    """

    duration: timedelta | None
    """
    The longest the body may take, no limit if ``None``.
    """

    best_circuit: BestCircuit
    """
    The best circuit the training has finished so far.
    """

    keeps_finished_circuit: bool
    """
    Whether a training that is too long may still return its best circuit.
    """

    repetition: timedelta = timedelta(seconds=10)
    """
    How long after an alarm the next one follows, in case library code swallowed it.
    """

    def __enter__(self) -> None:
        """
        Set the alarm.
        """
        if self.duration is None:
            return
        if self.keeps_finished_circuit:
            signal.signal(signal.SIGALRM, self.interrupt)
        signal.setitimer(
            signal.ITIMER_REAL,
            self.duration.total_seconds(),
            self.repetition.total_seconds(),
        )

    def __exit__(
        self,
        exception_type: type[BaseException] | None,
        exception: BaseException | None,
        traceback: TracebackType | None,
    ) -> bool:
        """
        Turn the alarm off.

        :return: Whether the body ended by the alarm, whose exception is absorbed.
        """
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, signal.SIG_DFL)
        return exception_type is TrainingTimeSpentError

    @called_positionally
    def interrupt(self, signal_number: int, frame: FrameType | None) -> None:
        """
        End the training, as the handler of the alarm.

        :param signal_number: The signal of the alarm.
        :param frame: The interrupted frame.
        :raises TrainingTimeSpentError: If a circuit is finished.
        """
        if self.best_circuit.learned is not None:
            raise TrainingTimeSpentError()
        signal.signal(signal_number, signal.SIG_DFL)
        signal.raise_signal(signal_number)


@dataclass(kw_only=True)
class TrainingMeasurement:
    """
    Learns a circuit with a method on a dataset in the setting of a run and measures it.
    """

    measured_run: BenchmarkRun
    """
    The run that is measured.
    """

    dataset: BenchmarkDataset
    """
    The dataset.
    """

    method: BenchmarkMethod
    """
    The method.
    """

    context: TrainingContext
    """
    The limits of training.
    """

    evaluated_training_rows: int | None = None
    """
    The most training rows the average training log-likelihood is computed on, ``None``
    for all of them.
    """

    def run(self) -> MeasuredTraining:
        """
        :return: The measurements and the learned circuit.

        .. warning:: Ends the process if the training overruns the limits of
            :attr:`context` without a finished circuit.
        """
        host_memory = HostMemory()
        host_memory.reset_peak()
        maximum_duration = self.context.convergence.maximum_duration
        start = time.perf_counter()
        best_circuit = BestCircuit()
        with TrainingAlarm(
            duration=self.longest_training_duration(),
            best_circuit=best_circuit,
            keeps_finished_circuit=self.method.stops_at_time_limit,
        ):
            best_circuit.learned = self.method.learn(
                dataset=self.dataset,
                setting=self.measured_run.setting,
                context=dataclasses.replace(
                    self.context, started=time.monotonic(), best_circuit=best_circuit
                ),
            )
        learned = best_circuit.learned
        training_duration = timedelta(seconds=time.perf_counter() - start)
        peak_memory_bytes = (
            self.peak_device_memory_bytes()
            if self.measured_run.setting.uses_graphics_processor
            else host_memory.peak_bytes()
        )
        circuit = learned.circuit
        test_rows = self.dataset.encoded(frame=self.dataset.test)
        log_likelihoods = self.context.log_likelihood_evaluation(
            circuit=circuit, setting=self.measured_run.setting, rows=test_rows
        )
        test = log_likelihoods.compute_log_likelihoods(rows=test_rows)
        train = log_likelihoods.compute_log_likelihoods(
            rows=self.dataset.encoded(frame=self.training_rows_to_evaluate())
        )
        validation = log_likelihoods.compute_log_likelihoods(
            rows=self.dataset.encoded(frame=self.dataset.validation)
        )
        result = TrainingResult(
            run=self.measured_run,
            validation_score=ValidationScore.from_log_likelihoods(
                log_likelihoods=validation
            ),
            configuration=BenchmarkConfiguration.from_setting(
                learning_method=self.method.name,
                dataset=self.dataset.name,
                setting=self.measured_run.setting,
                seed_sequence=self.method.seed_sequence,
            ),
            configured_method=self.method,
            history=learned.history,
            training_duration=training_duration,
            reached_time_limit=(
                maximum_duration is not None and training_duration >= maximum_duration
            ),
            epochs_until_convergence=(
                None if learned.history is None else learned.history.epochs
            ),
            converged=None if learned.history is None else learned.history.converged,
            average_epoch_duration=(
                None
                if learned.history is None
                else learned.history.average_epoch_duration
            ),
            peak_memory_bytes=peak_memory_bytes,
            number_of_parameters=int(circuit.number_of_parameters),
            number_of_edges=int(
                sum(
                    layer.edges.number_of_edges
                    for layer in circuit.root.all_layers()
                    if isinstance(layer, InnerLayer)
                )
            ),
            average_train_log_likelihood=float(train.mean()),
            average_test_log_likelihood=float(test.mean()),
            fraction_of_test_rows_without_support=float(np.isneginf(test).mean()),
            average_test_log_likelihood_of_supported_rows=self.supported_mean(
                log_likelihoods=test
            ),
        )
        return MeasuredTraining(result=result, circuit=circuit)

    def training_rows_to_evaluate(self) -> pd.DataFrame:
        """
        :return: The training rows, or a sample of :attr:`evaluated_training_rows` of
            them if there are more, drawn without replacement with the seed of the run.
        """
        rows = self.dataset.train
        if (
            self.evaluated_training_rows is None
            or len(rows) <= self.evaluated_training_rows
        ):
            return rows
        return rows.sample(
            n=self.evaluated_training_rows, random_state=self.measured_run.seed
        )

    def longest_training_duration(self) -> timedelta | None:
        """
        :return: The time after which the training is stopped without a circuit, the
            overrun allowance included for a method that stops by itself, ``None``
            without a limit.
        """
        maximum_duration = self.context.convergence.maximum_duration
        if maximum_duration is None or not self.method.stops_at_time_limit:
            return maximum_duration
        return maximum_duration + self.context.overrun_allowance

    @staticmethod
    def supported_mean(*, log_likelihoods: np.ndarray) -> float:
        """
        :param log_likelihoods: The log-likelihood of every row.
        :return: The mean over the rows of positive likelihood, minus infinity if there
            are none.
        """
        supported = log_likelihoods[~np.isneginf(log_likelihoods)]
        return float(supported.mean()) if len(supported) else -np.inf

    def peak_device_memory_bytes(self) -> int:
        """
        :return: The most GPU memory jax and torch held at once since the process
            started, summed.
        """
        statistics = jax.devices(Device.GRAPHICS_PROCESSOR)[0].memory_stats() or {}
        return int(
            statistics.get("peak_bytes_in_use", 0) + torch.cuda.max_memory_allocated()
        )


# %% queries


@dataclass(kw_only=True)
class QueryTiming:
    """
    How long a query took the first time and on average after that.
    """

    first_call: timedelta
    """
    The time of the first call, which includes any compilation.
    """

    later_call: timedelta
    """
    The mean time of a call after the first.
    """


@dataclass(kw_only=True)
class QueryMeasurement(DependsOnSeedSequence):
    """
    Measures the queries of a stored circuit in one setting: the likelihood, sampling,
    conditioning and truncation in every setting, and exactness on the host.
    """

    dataset: BenchmarkDataset
    """
    The dataset the circuit was learned from.
    """

    configuration: BenchmarkConfiguration
    """
    The method and dataset of the circuit, in the setting the queries run in.
    """

    setting: ComputationSetting
    """
    The setting the queries run in.
    """

    circuit: LayeredProbabilisticCircuit
    """
    The circuit, with host parameters.
    """

    context: TrainingContext
    """
    The limits of the run, of which the queries keep to the memory.
    """

    likelihood_rows: int = 10000
    """
    The most test rows a likelihood call evaluates, fewer if they do not fit in memory.
    """

    sampled_rows: int = 1000
    """
    The number of samples a sampling call draws.
    """

    minimum_timing: timedelta = timedelta(seconds=1)
    """
    How long a query is repeated after its first call to measure its speed.
    """

    query_sizes: tuple[int, ...] = (5, 10, 25, 50, 100)
    """
    The numbers of conditioned variables and of simple sets of truncation events.
    """

    repetitions: int = 10
    """
    The number of conditionings and truncations per size.
    """

    seed_sequence: ComparableSeedSequence = field(
        default_factory=lambda: ComparableSeedSequence(entropy=(69,))
    )
    """
    The seed sequence of the observations and events.
    """

    @functools.cached_property
    def query_generator(self) -> np.random.Generator:
        """
        :return: The generator of the observations and events of this measurement.
        """
        return self.seed_sequence.random_number_generator()

    def run(self) -> Iterator[ExperimentResult]:
        """
        :return: The rows of every query measured in :attr:`setting`, each as soon as it
            is measured.
        """
        yield self.likelihood_speed()
        circuit = self.setting.placed(circuit=self.circuit)
        yield self.sampling_speed(circuit=circuit)
        yield from self.conditioning_speeds(circuit=circuit)
        if self.setting == ComputationSetting.host():
            yield self.exact_queries()
        yield from self.truncation_speeds(circuit=circuit)

    def timed_calls(self, *, query: Callable[[], Any]) -> QueryTiming:
        """
        :param query: A function without arguments that answers a query.
        :return: The time of its first call and the mean time of the calls after it,
            repeated for at least :attr:`minimum_timing`.
        """
        start = time.perf_counter()
        query()
        first_call = timedelta(seconds=time.perf_counter() - start)
        minimum_seconds = self.minimum_timing.total_seconds()
        calls = 0
        start = time.perf_counter()
        while calls < 3 or time.perf_counter() - start < minimum_seconds:
            query()
            calls += 1
        return QueryTiming(
            first_call=first_call,
            later_call=timedelta(seconds=(time.perf_counter() - start) / calls),
        )

    def likelihood_speed(self) -> LikelihoodSpeedResult:
        """
        :return: How fast the circuit computes the likelihood of test rows.
        """
        circuit = self.setting.placed(circuit=self.circuit)
        test_rows = self.dataset.encoded(frame=self.dataset.test)
        chunk_rows = min(
            self.likelihood_rows,
            len(test_rows),
            ChunkedLogLikelihoodEvaluation.rows_fitting_in_memory(
                circuit=circuit,
                memory=self.context.device_memory(setting=self.setting),
                rows=test_rows,
            ),
        )
        rows = test_rows[:chunk_rows]
        log_likelihoods = ChunkedLogLikelihoodEvaluation(
            circuit=circuit, chunk_rows=chunk_rows
        )
        timing = self.timed_calls(
            query=lambda: log_likelihoods.compute_chunk_log_likelihoods(chunk=rows)
        )
        return LikelihoodSpeedResult(
            configuration=self.configuration,
            first_call_duration=timing.first_call,
            rows_per_second=chunk_rows / timing.later_call.total_seconds(),
        )

    def sampling_speed(
        self, *, circuit: LayeredProbabilisticCircuit
    ) -> SamplingSpeedResult:
        """
        :param circuit: The circuit in :attr:`setting`.
        :return: How fast the circuit draws samples.
        """
        timing = self.timed_calls(
            query=lambda: circuit.sample(amount=self.sampled_rows)
        )
        return SamplingSpeedResult(
            configuration=self.configuration,
            first_call_duration=timing.first_call,
            samples_per_second=self.sampled_rows / timing.later_call.total_seconds(),
        )

    def conditioning_speeds(
        self, *, circuit: LayeredProbabilisticCircuit
    ) -> Iterator[ConditioningSpeedResult]:
        """
        :param circuit: The circuit in :attr:`setting`.
        :return: How long conditioning on the values of a test row takes, for every
            number of observed variables up to the number of variables.
        """
        variables = list(circuit.variables)
        test = self.dataset.test
        for size in self.query_sizes:
            if size > len(variables):
                break
            milliseconds = []
            for _ in range(self.repetitions):
                row = test.iloc[int(self.query_generator.integers(len(test)))]
                observed = self.query_generator.choice(
                    len(variables), size=size, replace=False
                )
                point = {
                    variables[index]: row[variables[index].name] for index in observed
                }
                start = time.perf_counter()
                circuit.log_conditional(point=point)
                milliseconds.append((time.perf_counter() - start) * 1000)
            yield ConditioningSpeedResult(
                configuration=self.configuration,
                number_of_conditioned_variables=size,
                conditioning_time=MeanAndStandardDeviation.from_measurements(
                    measurements=milliseconds, unit=Unit.MILLISECONDS
                ),
            )

    def truncation_speeds(
        self, *, circuit: LayeredProbabilisticCircuit
    ) -> Iterator[TruncationSpeedResult]:
        """
        :param circuit: The circuit in :attr:`setting`.
        :return: How long truncating to an event of disjoint simple sets takes, for
            every number of simple sets.
        """
        for size in self.query_sizes:
            milliseconds = []
            for _ in range(self.repetitions):
                event = self.cells_of_test_rows(circuit=circuit, number_of_cells=size)
                start = time.perf_counter()
                circuit.log_truncated(event=event)
                milliseconds.append((time.perf_counter() - start) * 1000)
            yield TruncationSpeedResult(
                configuration=self.configuration,
                number_of_simple_sets=size,
                truncation_time=MeanAndStandardDeviation.from_measurements(
                    measurements=milliseconds, unit=Unit.MILLISECONDS
                ),
            )

    def cells_of_test_rows(
        self,
        *,
        circuit: LayeredProbabilisticCircuit,
        number_of_cells: int,
        bins: int = 4,
    ) -> Event:
        """
        :param circuit: The circuit.
        :param number_of_cells: The number of simple sets of the event.
        :param bins: The number of quantile bins of a continuous variable.
        :return: The union of the cells of distinct test rows in a grid over randomly
            chosen variables, a symbolic variable split by its values and a continuous
            one by the quantiles of the training rows, with as few variables as give
            enough distinct cells.
        """
        test = self.dataset.test
        cells: dict[tuple, SimpleEvent] = {}
        chosen = []
        for index in self.query_generator.permutation(len(circuit.variables)):
            chosen.append(circuit.variables[int(index)])
            cells = self.distinct_cells(variables=chosen, bins=bins)
            if len(cells) >= number_of_cells:
                break
        keys = list(cells)
        picked = self.query_generator.choice(
            len(keys), size=min(number_of_cells, len(keys)), replace=False
        )
        return Event.from_simple_sets(*[cells[keys[int(index)]] for index in picked])

    def distinct_cells(self, *, variables: list, bins: int) -> dict[tuple, SimpleEvent]:
        """
        :param variables: The variables of the grid.
        :param bins: The number of quantile bins of a continuous variable.
        :return: The cell of every distinct test row in the grid, by its key.
        """
        assignments = []
        keys = []
        for variable in variables:
            values = self.dataset.test[variable.name].to_numpy()
            if isinstance(variable, Symbolic):
                keys.append(values)
                assignments.append({value: value for value in set(values)})
                continue
            edges = np.unique(
                np.quantile(
                    self.dataset.train[variable.name].to_numpy(),
                    np.linspace(0, 1, bins + 1)[1:-1],
                )
            )
            borders = np.concatenate([[-np.inf], edges, [np.inf]])
            positions = np.searchsorted(edges, values, side="right")
            keys.append(positions)
            assignments.append(
                {
                    position: closed_open(borders[position], borders[position + 1])
                    for position in set(positions)
                }
            )
        cells = {}
        for row in zip(*keys):
            if row in cells:
                continue
            cells[row] = SimpleEvent.from_data(
                {
                    variable: assignment[key]
                    for variable, assignment, key in zip(variables, assignments, row)
                }
            )
        return cells

    def exact_queries(self) -> ExactQueriesResult:
        """
        :return: The queries the circuit answers exactly.
        """
        circuit = self.circuit
        queries = []
        if circuit.root.is_decomposable():
            queries.extend([Query.MARGINAL, Query.CONDITIONAL, Query.TRUNCATION])
            if self.is_support_deterministic_over_first_variable(circuit=circuit):
                queries.append(Query.CAUSAL)
        if circuit.is_deterministic():
            queries.append(Query.MOST_LIKELY_ASSIGNMENT)
        return ExactQueriesResult(
            configuration=self.configuration, exact_queries=queries
        )

    @staticmethod
    def is_support_deterministic_over_first_variable(
        *, circuit: LayeredProbabilisticCircuit
    ) -> bool:
        """
        :param circuit: The circuit with host parameters.
        :return: Whether the children of every sum unit whose scope holds the first
            variable have disjoint supports over it, which a backdoor adjustment with
            that variable as the cause needs.
        """
        first_variable = circuit.variables[0]
        cause = SortedSet([first_variable])
        for layer in circuit.layers:
            if not isinstance(layer, SumLayer) or 0 not in layer.variables:
                continue
            for node in layer.component_supports(variables=circuit.variables):
                supports = [
                    support.marginal(variables=cause)
                    for support in node.supports
                    if first_variable in support.variables
                ]
                if len(supports) > 1 and not SumLayer.are_pairwise_disjoint(
                    events=supports
                ):
                    return False
        return True
