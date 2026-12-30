"""
Tests of how the benchmark ends a training that overruns its time.
"""

from __future__ import annotations

# %% imports
import multiprocessing
import signal
import time
from dataclasses import dataclass
from datetime import timedelta

import numpy as np
import pytest

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.measurements import (
    TrainingAlarm,
    TrainingMeasurement,
)
from experiments.circuit_learning.methods import (
    BestCircuit,
    JointProbabilityTreeBaseline,
    LearnedCircuit,
    TrainingContext,
    ValidationScore,
)
from experiments.circuit_learning.records import BenchmarkRun, RunKind
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)

# %% trainings that never end


@dataclass(kw_only=True)
class EndlessSearchAfterOneTree(JointProbabilityTreeBaseline):
    """
    A search that finishes one circuit and then never ends.
    """

    @property
    def stops_at_time_limit(self) -> bool:
        return True

    def learn(
        self,
        *,
        dataset: BenchmarkDataset,
        setting: ComputationSetting,
        context: TrainingContext,
    ) -> LearnedCircuit:
        """
        :meth:`JointProbabilityTreeBaseline.learn`, without returning.
        """
        context.best_circuit.learned = super().learn(
            dataset=dataset, setting=setting, context=context
        )
        while True:
            time.sleep(0.01)


def train_for_too_long(keeps_finished_circuit: bool) -> None:
    """
    Stay within a first alarm and overrun a second one without a finished circuit.

    :param keeps_finished_circuit: Whether a finished circuit would be kept.
    """
    for body_seconds in (0.01, 20):
        with TrainingAlarm(
            duration=timedelta(seconds=0.2),
            best_circuit=BestCircuit(),
            keeps_finished_circuit=keeps_finished_circuit,
        ):
            time.sleep(body_seconds)
        time.sleep(0.4)


# %% the best circuit


def test_the_first_circuit_is_kept_until_a_scored_one_replaces_it(tree_circuit):
    """
    A circuit without a score counts as finished, and gives way to the first scored one,
    which only a better one replaces.
    """
    [unscored, good, worse] = [
        LearnedCircuit(circuit=tree_circuit, history=None) for _ in range(3)
    ]
    best = BestCircuit()

    best.keep_first(learned=unscored)
    assert best.learned is unscored
    for learned, log_likelihood in ((good, -1.0), (worse, -2.0)):
        best.offer(
            learned=learned,
            validation_score=ValidationScore.from_log_likelihoods(
                log_likelihoods=np.array([log_likelihood])
            ),
        )

    assert best.learned is good


# %% the alarm


def test_an_interrupted_training_returns_its_finished_circuit(dataset):
    """
    A search that overruns its time is measured with the circuit it finished, and counts
    as one that reached the limit.
    """
    method = EndlessSearchAfterOneTree(minimum_samples_per_leaf=0.2)
    setting = ComputationSetting.host()
    context = TrainingContext(
        convergence=Convergence(maximum_duration=timedelta(seconds=2)),
        memory_budget_bytes=2**30,
        overrun_allowance=timedelta(),
    )

    measured = TrainingMeasurement(
        measured_run=BenchmarkRun(
            kind=RunKind.TRAINING,
            dataset=dataset.name,
            method=method.name,
            setting=setting,
        ),
        dataset=dataset,
        method=method,
        context=context,
    ).run()

    tree = JointProbabilityTreeBaseline(minimum_samples_per_leaf=0.2).learn(
        dataset=dataset, setting=setting, context=context
    )
    assert measured.result.number_of_parameters == tree.circuit.number_of_parameters
    assert measured.result.reached_time_limit


@pytest.mark.parametrize("keeps_finished_circuit", [True, False])
def test_an_overrun_without_a_circuit_ends_the_process(keeps_finished_circuit):
    """
    Without a finished circuit the alarm ends the process, but not after a training that
    ends in time.
    """
    process = multiprocessing.get_context("fork").Process(
        target=train_for_too_long, args=(keeps_finished_circuit,)
    )

    process.start()
    process.join(timeout=30)

    assert process.exitcode == -signal.SIGALRM
