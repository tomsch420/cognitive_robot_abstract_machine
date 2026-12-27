"""
The limits of time and memory the runs of the circuit learning benchmark keep to.
"""

from __future__ import annotations

# %% imports
import dataclasses
from dataclasses import dataclass
from datetime import timedelta

from krrood_compute_resources.devices import Device
from krrood_compute_resources.machine import MachineShare
from typing_extensions import Self

# %% limits


@dataclass(kw_only=True)
class RunLimits:
    """
    The limits every run of a benchmark keeps to.
    """

    training_duration: timedelta = timedelta(hours=1)
    """
    The time after which training that has not ended by its own criterion starts no
    further step.
    """

    query_duration: timedelta = timedelta(hours=1)
    """
    The time after which a run of queries is stopped.
    """

    overrun_allowance: timedelta = timedelta(minutes=10)
    """
    The time a method that stops by itself may take beyond :attr:`training_duration` to
    finish the step it is in; every other method is stopped without a circuit at once.
    """

    evaluation_allowance: timedelta = timedelta(hours=6)
    """
    The time a training run has beyond its training, for loading the dataset and
    evaluating the circuit.
    """

    graphics_processor_step_fraction: float = 0.45
    """
    The fraction of its share of the GPU memory that a single step of a run may
    allocate, the rest kept for its arrays and the gaps between them.
    """

    memory_budget_bytes: int = 0
    """
    The most memory of its device a training step may allocate.
    """

    def on_share(self, *, share: MachineShare) -> Self:
        """
        :param share: The share of the machine a run computes on.
        :return: The limits with the memory a step on that share may allocate.
        """
        fraction = (
            self.graphics_processor_step_fraction
            if share.device is Device.GRAPHICS_PROCESSOR
            else 1.0
        )
        return dataclasses.replace(
            self, memory_budget_bytes=int(fraction * share.memory_budget_bytes)
        )

    @property
    def training_timeout(self) -> timedelta:
        """
        :return: The time after which a training run is stopped.
        """
        return (
            self.training_duration + self.overrun_allowance + self.evaluation_allowance
        )
