"""
The records of the circuit learning benchmark besides its measured rows: the runs it
consists of and how each run ended.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass
from datetime import timedelta
from enum import StrEnum

from krrood_compute_resources.machine import MachineShare

from experiments.circuit_learning.datasets import DatasetName
from experiments.circuit_learning.limits import RunLimits
from experiments.circuit_learning.methods import BenchmarkMethod, LearningMethod
from experiments.circuit_learning.settings import ComputationSetting
from experiments.experiment_definitions import RunStatus

# %% names


class RunKind(StrEnum):
    """
    What a run measures.
    """

    SEARCH = "search"
    """
    The training of one configuration of a method, to choose among them.
    """

    TRAINING = "training"
    """
    A training of the chosen configuration.
    """

    QUERIES = "queries"
    """
    The queries of the circuit the search learned with the chosen configuration.
    """

    DECISION_CYCLE = "decision_cycle"
    """
    The requests of an agent, answered with the circuit the search learned with the
    chosen configuration.
    """

    @property
    def trains_circuit(self) -> bool:
        """
        :return: Whether such a run learns a circuit instead of measuring a stored one.
        """
        return self in (RunKind.SEARCH, RunKind.TRAINING)


# %% runs


@dataclass(kw_only=True, frozen=True)
class BenchmarkRun:
    """
    One run of the benchmark.
    """

    kind: RunKind
    """
    What the run measures.
    """

    dataset: DatasetName
    """
    The dataset.
    """

    method: LearningMethod
    """
    The method that learns, or learned, the circuit.
    """

    setting: ComputationSetting
    """
    The setting the run computes in.
    """

    seed: int = 69
    """
    The entropy of the seed sequence of the method.
    """

    configuration: int | None = None
    """
    The position of the configuration among those of the method, ``None`` for the chosen
    one.
    """

    missing_fraction: float = 0.0
    """
    The fraction of the training values that are missing.
    """

    @property
    def key(self) -> str:
        """
        :return: A name of the run unique within a benchmark, usable as a file name.
        """
        configuration = "chosen" if self.configuration is None else self.configuration
        return (
            f"{self.kind}.{self.dataset}.{self.method.name.lower()}.{self.setting.key}"
            f".seed_{self.seed}.configuration_{configuration}"
            f".missing_{self.missing_fraction}"
        )


@dataclass(kw_only=True)
class RunRecord:
    """
    How a run of the benchmark ended.
    """

    run: BenchmarkRun
    """
    The run.
    """

    status: RunStatus
    """
    How it ended.
    """

    duration: timedelta
    """
    The wall-clock time from its start to its end.
    """

    log_tail: str | None = None
    """
    The end of the output of a run that did not finish, ``None`` for one that did.
    """

    configured_method: BenchmarkMethod | None = None
    """
    The method with the hyperparameters and the seed of the run, ``None`` for a run that
    never started.
    """

    share: MachineShare | None = None
    """
    The share of the machine the run had, ``None`` for a run that never started.
    """

    limits: RunLimits | None = None
    """
    The limits the run kept to, ``None`` for a run that never started.
    """
