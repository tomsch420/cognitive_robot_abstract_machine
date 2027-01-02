"""
Tests of how the benchmark runner assigns runs to the shares of the machine.
"""

from __future__ import annotations

# %% imports
import signal
from datetime import timedelta
from pathlib import Path

import pandas as pd
import pytest
from krrood_compute_resources.devices import Device
from krrood_compute_resources.machine import MachineDivision, MachineShare

from experiments.circuit_learning.datasets import (
    DatasetName,
    DatasetSplit,
    PreparedDatasets,
)
from experiments.circuit_learning.exceptions import (
    NoShareForRunError,
    SearchExtendedError,
)
from experiments.circuit_learning.limits import RunLimits
from experiments.circuit_learning.methods import BenchmarkMethods, LearningMethod
from experiments.circuit_learning.rows import TrainedCircuit, TrainingResult
from experiments.circuit_learning.protocol import EvaluationProtocol
from experiments.circuit_learning.records import BenchmarkRun, RunKind, RunRecord
from experiments.circuit_learning.runner import (
    AllocatorVariable,
    BenchmarkRunner,
    RunInProgress,
)
from experiments.circuit_learning.settings import ComputationSetting
from experiments.experiment_definitions import RunStatus
from krrood.probabilistic_models.learning.parameters.jax_circuit_parameter_learning import (
    CompilerOption,
    CompilerVariable,
)

# %% fixtures


@pytest.fixture
def prepared_cache(tmp_path: Path) -> Path:
    """
    :return: A cache holding a prepared binary dataset, so that nothing is downloaded.
    """
    datasets = PreparedDatasets(cache_directory=tmp_path)
    for split in DatasetSplit:
        file = datasets.split_file(name=DatasetName.NLTCS, split=split)
        file.parent.mkdir(parents=True, exist_ok=True)
        pd.DataFrame({"x0000": ["0", "1"], "x0001": ["1", "0"]}).to_pickle(file)
    return tmp_path


def runner_without_graphics_processor(*, cache: Path) -> BenchmarkRunner:
    """
    :return: A runner on every method whose machine has no share of the GPU.
    """
    return BenchmarkRunner(
        datasets=[DatasetName.NLTCS],
        methods=list(LearningMethod),
        output=cache,
        cache_directory=cache,
        division=MachineDivision(graphics_processor_shares=0),
    )


# %% shares without a GPU


def test_runs_without_graphics_processor_stay_on_processor_cores(
    prepared_cache: Path,
):
    """
    Without a share of the GPU, every method that supports the dataset trains in a
    setting on the processor cores.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    dataset = PreparedDatasets(cache_directory=prepared_cache).load(
        name=DatasetName.NLTCS
    )

    runs = runner.runs()

    assert {run.method for run in runs if run.kind is RunKind.TRAINING} == {
        method.name
        for method in BenchmarkMethods().methods
        if method.supports(dataset=dataset)
    }
    assert not any(run.setting.uses_graphics_processor for run in runs)


def test_run_without_a_share_fails(prepared_cache: Path):
    """
    A run on the GPU fails at once when the machine has no share of the GPU.
    """
    run = BenchmarkRun(
        kind=RunKind.TRAINING,
        dataset=DatasetName.NLTCS,
        method=LearningMethod.RANDOM_TENSORIZED_SUM_PRODUCT_NETWORK_GRADIENT_DESCENT,
        setting=ComputationSetting.reference(),
    )
    with pytest.raises(NoShareForRunError):
        runner_without_graphics_processor(cache=prepared_cache).run_pending(runs=[run])


# %% the search comes first


def test_runs_of_the_chosen_configuration_wait_for_the_whole_search(
    prepared_cache: Path,
):
    """
    A training of the chosen configuration waits until every configuration ended, then
    starts if one of them finished, and is skipped if none did.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    method = LearningMethod.JOINT_PROBABILITY_TREE
    runs = [run for run in runner.runs() if run.method is method]
    [first, *others] = [run for run in runs if run.kind is RunKind.SEARCH]
    waiting = next(run for run in runs if run.kind is RunKind.TRAINING)

    assert runner.readiness(run=first) is None
    runner.finished[first.key] = RunStatus.FAILED
    assert runner.readiness(run=waiting) is RunStatus.FINISHED
    runner.finished.update({run.key: RunStatus.TIMED_OUT for run in others})
    assert runner.readiness(run=waiting) is RunStatus.SKIPPED
    runner.finished[others[0].key] = RunStatus.FINISHED
    assert runner.readiness(run=waiting) is None


def test_a_benchmark_is_not_resumed_with_a_larger_search(prepared_cache: Path):
    """
    Once a run of the chosen configuration finished, a search over more configurations
    than it was chosen from is refused.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    runs = [
        run
        for run in runner.runs()
        if run.method is LearningMethod.JOINT_PROBABILITY_TREE
    ]
    first_search = next(run for run in runs if run.kind is RunKind.SEARCH)
    chosen = next(run for run in runs if run.kind is RunKind.TRAINING)
    runner.database.store(
        records=[
            RunRecord(run=run, status=RunStatus.FINISHED, duration=timedelta())
            for run in (first_search, chosen)
        ]
    )

    with pytest.raises(SearchExtendedError):
        runner.run_pending(runs=runs)


# %% compiler options of a run


def compiler_options_of_share(*, cache: Path, device: Device) -> list[str]:
    """
    :param cache: The cache of the runner.
    :param device: The device of a share of 25 processor cores.
    :return: The options the runner gives the XLA compiler of a run on that share.
    """
    share = MachineShare(
        device=device,
        processor_cores=set(range(25)),
        memory_budget_bytes=2**30,
        host_memory_limit_bytes=2**30,
    )
    environment = runner_without_graphics_processor(cache=cache).run_environment(
        share=share
    )
    return environment[CompilerVariable.ACCELERATED_LINEAR_ALGEBRA_OPTIONS].split()


def test_a_run_keeps_freed_memory_up_to_the_limit_of_its_share(prepared_cache: Path):
    """
    The process of a run maps no allocation of its own and returns no memory below the
    host memory its share may use.
    """
    share = MachineShare(
        device=Device.CENTRAL_PROCESSOR,
        processor_cores={0},
        memory_budget_bytes=2**30,
        host_memory_limit_bytes=2**30,
    )

    environment = runner_without_graphics_processor(
        cache=prepared_cache
    ).run_environment(share=share)

    assert environment[AllocatorVariable.MEMORY_MAP_THRESHOLD] == str(2**30)
    assert environment[AllocatorVariable.TRIM_THRESHOLD] == str(2**30)


def test_a_run_on_processor_cores_gets_a_jax_device_per_power_of_two_cores(
    prepared_cache: Path,
):
    """
    A run on a share of 25 processor cores computes with jax on 16 CPU devices, the
    largest power of two of at most 25.
    """
    assert CompilerOption.HOST_PLATFORM_DEVICE_COUNT.to_flag(
        value=16
    ) in compiler_options_of_share(
        cache=prepared_cache, device=Device.CENTRAL_PROCESSOR
    )


def test_a_run_on_the_graphics_processor_keeps_one_jax_host_device(
    prepared_cache: Path,
):
    """
    A run on a share of the GPU leaves the number of CPU devices of jax alone.
    """
    options = compiler_options_of_share(
        cache=prepared_cache, device=Device.GRAPHICS_PROCESSOR
    )
    assert not any(
        option.startswith(CompilerOption.HOST_PLATFORM_DEVICE_COUNT)
        for option in options
    )


# %% how a run ends


@pytest.mark.parametrize(
    ("exit_code", "status"),
    [
        (0, RunStatus.FINISHED),
        (1, RunStatus.FAILED),
        (-signal.SIGALRM, RunStatus.TIMED_OUT),
        (-signal.SIGSEGV, RunStatus.FAILED),
    ],
)
def test_a_run_ended_by_the_alarm_of_its_training_timed_out(exit_code, status):
    """
    Only the alarm of an overrun training counts as a lack of time.
    """
    assert BenchmarkRunner.status_of_exit_code(exit_code=exit_code) is status


# %% memory of a step


@pytest.mark.parametrize(
    ("device", "fraction"),
    [
        (
            Device.GRAPHICS_PROCESSOR,
            RunLimits().graphics_processor_step_fraction,
        ),
        (Device.CENTRAL_PROCESSOR, 1.0),
    ],
)
def test_a_step_on_the_graphics_processor_leaves_memory_of_its_share(device, fraction):
    """
    Only a step on the GPU is held to a fraction of the memory of its share.
    """
    share = MachineShare(
        device=device,
        processor_cores={0},
        memory_budget_bytes=2**30,
        host_memory_limit_bytes=2**30,
    )

    limits = RunLimits().on_share(share=share)

    assert limits.memory_budget_bytes == int(fraction * share.memory_budget_bytes)


# %% what the database keeps


def test_the_database_keeps_every_model_a_method_was_tried_with(prepared_cache: Path):
    """
    Every run of the search and of the other seeds leaves its circuit, its configured
    method and the resources it had in the database.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    runner.methods = [LearningMethod.JOINT_PROBABILITY_TREE]
    runner.protocol = EvaluationProtocol(
        configurations_per_method=2, seeds=(1, 2), missing_fractions=()
    )
    runs = [run for run in runner.runs() if run.kind is not RunKind.QUERIES]

    runner.run_pending(runs=runs)

    database = runner.database
    keys = {run.key for run in runs}
    circuits = database.stored(record_type=TrainedCircuit)
    results = database.stored(record_type=TrainingResult)
    records = database.run_records()
    assert {circuit.run.key for circuit in circuits} == keys
    assert {record.run.key for record in records} == keys
    assert all(record.limits.memory_budget_bytes > 0 for record in records)
    assert all(record.share.processor_cores for record in records)
    methods = {result.run.key: result.configured_method for result in results}
    assert methods == {record.run.key: record.configured_method for record in records}


# %% pausing


def test_a_paused_benchmark_ends_its_running_runs_and_continues_later(
    prepared_cache: Path, monkeypatch: pytest.MonkeyPatch
):
    """
    Once a pause is requested, the running run still ends and is stored but no other run
    starts, and the next start carries out only the runs that are left.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    runner.division = MachineDivision(
        graphics_processor_shares=0, processor_core_shares=1
    )
    runner.methods = [LearningMethod.JOINT_PROBABILITY_TREE]
    runs = [run for run in runner.runs() if run.kind is RunKind.SEARCH][:2]
    started = []
    start = BenchmarkRunner.start

    def start_and_request_pause(
        runner: BenchmarkRunner, *, run: BenchmarkRun, share: MachineShare
    ) -> RunInProgress:
        """
        :return: The run, started just before a pause is requested.
        """
        started.append(run.key)
        in_progress = start(runner, run=run, share=share)
        runner.pause_request.touch()
        return in_progress

    monkeypatch.setattr(BenchmarkRunner, "start", start_and_request_pause)

    runner.run_pending(runs=runs)
    keys_before_the_pause = [record.run.key for record in runner.database.run_records()]
    runner.run_pending(runs=runs)

    assert keys_before_the_pause == [runs[0].key]
    assert started == [run.key for run in runs]
    assert {
        record.run.key: record.status for record in runner.database.run_records()
    } == {run.key: RunStatus.FINISHED for run in runs}


# %% decision cycle


def test_the_decision_cycle_runs_once_per_method_when_it_is_asked_for(
    prepared_cache: Path,
):
    """
    Measuring the decision cycle adds one run on the host for every method and leaves
    the other runs as they are.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    runs = runner.runs()
    runner.measures_decision_cycle = True

    runs_with_cycle = runner.runs()

    cycles = [run for run in runs_with_cycle if run.kind is RunKind.DECISION_CYCLE]
    assert [run for run in runs_with_cycle if run not in cycles] == runs
    assert sorted(run.method for run in cycles) == sorted({run.method for run in runs})
    assert {run.setting for run in cycles} == {ComputationSetting.host()}


def test_a_decision_cycle_waits_for_the_search(prepared_cache: Path):
    """
    The requests are answered by the chosen circuit, so they wait for every
    configuration.
    """
    runner = runner_without_graphics_processor(cache=prepared_cache)
    runner.measures_decision_cycle = True
    cycle = next(run for run in runner.runs() if run.kind is RunKind.DECISION_CYCLE)

    assert runner.readiness(run=cycle) is RunStatus.FINISHED
    for run in runner.search_runs(dataset=cycle.dataset, method=cycle.method):
        runner.finished[run.key] = RunStatus.FINISHED
    assert runner.readiness(run=cycle) is None
